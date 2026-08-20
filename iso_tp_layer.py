"""
UDS 诊断 TP (传输层) 处理类
实现 ISO-TP (ISO 15765-2) 协议, 用于在 CAN 总线上传输超过 8 字节的诊断数据。

功能:
  - 发送: 将诊断数据分段为 SF / FF + CF, 并处理对方流控 (FC)
  - 接收: 重组 SF / FF + CF, 发送流控帧
  - 定时: N_Ar/N_Br/N_Cr/N_As/N_Bs/N_Cs 超时管理
  - 支持 CAN (8B) 与 CAN FD (可变帧长)

依赖注入:
  - can_send: Callable[[int, bytes], None]  发送一帧 CAN (arbitration_id, data)
  - on_indication: Callable[[int, bytes], None]  接收完整报文后回调 (rx_id, data)
  - on_error / on_timeout: 错误/超时回调

典型用法:
    def can_send(arb_id, data):
        my_bus.send(can.Message(arbitration_id=arb_id, data=data))

    tp = IsoTpLayer(can_send=can_send, rx_id=0x7E0, tx_id=0x7E8)
    tp.on_indication = lambda rx_id, data: print(f"RECV: {data.hex()}")

    # 每收到一帧 CAN 消息后喂给 TP 层:
    def on_can_msg(msg):
        tp.on_can_frame(msg.arbitration_id, msg.data)

    tp.send(b'\x22\xF1\x90')        # 发送单帧
    tp.send(b'\x2E\xF1\x90' + ...)  # 发送多帧
"""

from __future__ import annotations

import threading
import time
from enum import IntEnum
from typing import Callable, Optional


# ---------------------------------------------------------------------------
# 常量与枚举
# ---------------------------------------------------------------------------

class NPciType(IntEnum):
    """N_PCI 类型 (ISO 15765-2 Table 3)"""
    SF = 0x0  # 单帧 Single Frame
    FF = 0x1  # 首帧 First Frame
    CF = 0x2  # 连续帧 Consecutive Frame
    FC = 0x3  # 流控帧 Flow Control


class FcFlag(IntEnum):
    """FlowControl 流控状态 (ISO 15765-2 Table 5)"""
    CONTINUE_TO_SEND = 0x0
    WAIT = 0x1
    OVERFLOW = 0x2


class FrameType(IntEnum):
    """CAN 帧格式 (用于计算每帧可用数据长度)"""
    CLASSIC = 8
    FD_64 = 64


class IsoTpState(IntEnum):
    IDLE = 0
    TX_FF = 1          # 已发首帧, 等待流控
    TX_CF = 2          # 连续发送 CF
    RX_FF = 3          # 已收首帧, 等待数据
    RX_CF = 4          # 正在接收 CF


class IsoTpError(Exception):
    """TP 层协议错误"""
    pass


class IsoTpTimeoutError(IsoTpError):
    """N_XX 超时错误"""
    pass


class IsoTpFlowControl:
    """FlowControl 帧参数 (BlockSize + STmin)"""

    def __init__(self,
                 fc_flag: FcFlag = FcFlag.CONTINUE_TO_SEND,
                 block_size: int = 0,
                 st_min_ms: float = 0.0):
        self.fc_flag = fc_flag
        self.block_size = block_size          # BS: 允许的连续帧块大小 (0=不限制)
        self.st_min_ms = st_min_ms            # STmin: 帧间隔 (ms)

    def to_bytes(self) -> bytes:
        if self.st_min_ms < 0:
            raise ValueError("STmin 不能为负")
        if self.st_min_ms <= 127:
            st_min_raw = max(0, int(round(self.st_min_ms)))
        elif self.st_min_ms > 127 and self.st_min_ms < 1000:
            raise ValueError("STmin 在 127~1000 之间为非法的物理时间间隔")
        elif self.st_min_ms < 127.0:
            st_min_raw = 0xF1  # 保留值, 不推荐使用
        else:
            # 100us 粒度编码: 0xF1~0xF9 => 100~900us
            us = int(round(self.st_min_ms * 1000))
            if 100 <= us <= 900:
                st_min_raw = 0xF0 + (us // 100)
            else:
                st_min_raw = 0xFA  # 0xF1-0xF9 之外兜底
        return bytes([0x30 | int(self.fc_flag), self.block_size & 0xFF, st_min_raw])

    @staticmethod
    def from_bytes(data: bytes) -> "IsoTpFlowControl":
        if len(data) < 3:
            raise IsoTpError("流控帧长度不足")
        fc_flag = FcFlag(data[0] & 0x0F)
        block_size = data[1]
        st_min_raw = data[2]
        if st_min_raw <= 0x7F:
            st_min_ms = float(st_min_raw)
        elif st_min_raw >= 0xF1 and st_min_raw <= 0xF9:
            st_min_ms = (st_min_raw - 0xF0) * 0.1
        else:
            st_min_ms = 0.0
        return IsoTpFlowControl(fc_flag, block_size, st_min_ms)


class IsoTpTiming:
    """N_XX 定时参数 (单位: 秒)"""

    def __init__(self,
                 n_as_ms: float = 1000.0,   # 发送方: 发出 SF/FF 到收到 FC 或完成的最大时间
                 n_ar_ms: float = 1000.0,   # 接收方: 收到 FF 后等待下一个 CF 的时间
                 n_bs_ms: float = 1000.0,   # 发送方: 等待流控帧的时间
                 n_cr_ms: float = 1000.0,   # 接收方: 等待下一连续帧的时间
                 n_cs_ms: float = 1000.0):  # 发送方: 等待发送连续帧的间隔
        self.n_as = n_as_ms / 1000.0
        self.n_ar = n_ar_ms / 1000.0
        self.n_bs = n_bs_ms / 1000.0
        self.n_cr = n_cr_ms / 1000.0
        self.n_cs = n_cs_ms / 1000.0


# ---------------------------------------------------------------------------
# TP 层主类
# ---------------------------------------------------------------------------

class IsoTpLayer:
    """
    ISO-TP (ISO 15765-2) 传输层处理类。

    :param can_send:       发送一帧 CAN 的回调 Callable[[arb_id:int, data:bytes], None]
    :param rx_id:          本节点接收诊断报文的 CAN ID (服务端一般为 0x7E0)
    :param tx_id:          对端发送诊断报文的 CAN ID (响应 ID, 如 0x7E8)
    :param frame_len:      每帧 CAN 有效长度, CLASSIC=8, FD_64=64
    :param padding:        对长度不足的帧是否补 0xCC (部分控制器要求填充)
    :param auto_fc:        True 时收到 FF 自动回 FC 流控帧
    :param timing:         超时参数 IsoTpTiming
    """

    def __init__(self,
                 can_send: Callable[[int, bytes], None],
                 rx_id: int = 0x7E0,
                 tx_id: int = 0x7E8,
                 frame_len: int = FrameType.CLASSIC,
                 padding: bool = False,
                 auto_fc: bool = True,
                 timing: Optional[IsoTpTiming] = None):
        self._can_send = can_send
        self.rx_id = rx_id          # 本端接收/发送使用的 CAN ID
        self.tx_id = tx_id          # 对端 CAN ID
        self.frame_len = frame_len
        self.padding = padding
        self.auto_fc = auto_fc
        self.timing = timing if timing else IsoTpTiming()

        # 发送能力按每次 send 的 frame_len 计算 (见 send()/_send_xx)
        self._tx_sf_len = frame_len - 1
        self._tx_ff_len = frame_len - 2
        self._tx_cf_len = frame_len - 1

        # 用户回调 (可覆盖)
        self.on_indication: Optional[Callable[[int, bytes], None]] = None
        self.on_error: Optional[Callable[[str], None]] = None
        self.on_timeout: Optional[Callable[[str], None]] = None

        # 发送侧状态
        self._tx_state = IsoTpState.IDLE
        self._tx_buf: bytearray = bytearray()
        self._tx_seq = 0          # SN
        self._tx_offset = 0       # 已发送字节数
        self._tx_bs_remain = 0    # 当前块剩余 CF 数
        self._tx_lock = threading.Lock()
        self._tx_timer: Optional[threading.Timer] = None
        self._tx_done_event = threading.Event()

        # 接收侧状态
        self._rx_state = IsoTpState.IDLE
        self._rx_buf: bytearray = bytearray()
        self._rx_expected_len = 0
        self._rx_seq = 0
        self._rx_timer: Optional[threading.Timer] = None

    # ------------------------------------------------------------------
    # 对外接口
    # ------------------------------------------------------------------

    def send(self, data: bytes, timeout_ms: float = 5000.0) -> None:
        """
        发送诊断数据。阻塞直到发送完成或超时。

        :param tx_len: 本帧使用的帧长, 覆盖构造时的 frame_len (8=经典CAN, 64=CAN FD)

        :raises IsoTpError: 协议错误 / 总线忙
        :raises IsoTpTimeoutError: 发送超时
        """
        if not data:
            raise ValueError("待发送数据不能为空")
        with self._tx_lock:
            if self._tx_state != IsoTpState.IDLE:
                raise IsoTpError("上一发送任务未完成")
            self._tx_buf = bytearray(data)
            self._tx_seq = 0
            self._tx_offset = 0
            self._tx_done_event.clear()

            # 按本次帧长计算每帧承载能力
            self._tx_sf_len = self.frame_len - 1
            self._tx_ff_len = self.frame_len - 2
            self._tx_cf_len = self.frame_len - 1

            if len(data) <= self._tx_sf_len:
                self._send_sf(bytes(data))
                self._tx_state = IsoTpState.IDLE
                return

            self._send_ff()
            self._tx_state = IsoTpState.TX_FF
            self._start_timer(self._tx_timeout_bs, "N_Bs", self.timing.n_bs)

        if not self._tx_done_event.wait(timeout_ms / 1000.0):
            self._abort_tx()
            raise IsoTpTimeoutError("发送超时")

    def on_can_frame(self, arb_id: int, data: bytes) -> None:
        """每收到一帧 CAN 消息后调用。"""
        if len(data) < 1:
            return
        pci = data[0] >> 4
        if pci == NPciType.SF:
            self._handle_sf(data)
        elif pci == NPciType.FF:
            self._handle_ff(data)
        elif pci == NPciType.CF:
            self._handle_cf(data)
        elif pci == NPciType.FC:
            self._handle_fc(data)
        else:
            self._error(f"非法 N_PCI 类型: 0x{pci:X}")

    # ------------------------------------------------------------------
    # 发送侧
    # ------------------------------------------------------------------

    def _send_sf(self, payload: bytes) -> None:
        n = len(payload)
        frame = bytearray([0x00 | n]) + payload
        frame = self._pad(frame)
        self._can_send(self.rx_id, bytes(frame))

    def _send_ff(self) -> None:
        n = len(self._tx_buf)
        # 12 位长度字段: 高 4 位在第一个字节
        len_field = n & 0x0FFF
        frame = bytearray([
            (0x10 | ((len_field >> 8) & 0x0F)),
            len_field & 0xFF,
        ])
        frame += self._tx_buf[:self._tx_ff_len]
        frame = self._pad(frame)
        self._tx_offset = self._tx_ff_len
        self._can_send(self.rx_id, bytes(frame))

    def _send_cf(self) -> None:
        chunk = self._tx_buf[self._tx_offset:self._tx_offset + self._tx_cf_len]
        frame = bytearray([0x20 | (self._tx_seq & 0x0F)]) + chunk
        frame = self._pad(frame)
        self._tx_seq = (self._tx_seq + 1) & 0x0F
        self._tx_offset += len(chunk)
        self._can_send(self.rx_id, bytes(frame))

    def _handle_fc(self, data: bytes) -> None:
        if self._tx_state != IsoTpState.TX_FF:
            # 非预期流控帧
            return
        try:
            fc = IsoTpFlowControl.from_bytes(data)
        except IsoTpError as e:
            self._error(str(e))
            return

        self._stop_timer(self._tx_timer)

        if fc.fc_flag == FcFlag.OVERFLOW:
            self._abort_tx()
            self._error("对端溢出 (FlowControl: Overflow)")
            return

        if fc.fc_flag == FcFlag.WAIT:
            # 对端要求等待, 重新启动 N_Bs 计时
            self._start_timer(self._tx_timeout_bs, "N_Bs", self.timing.n_bs)
            return

        # CONTINUE_TO_SEND
        self._tx_bs_remain = fc.block_size if fc.block_size > 0 else -1  # -1 表示不限
        self._tx_state = IsoTpState.TX_CF
        self._send_cf()
        self._start_timer(self._tx_timeout_cs, "N_Cs", self.timing.n_cs)

    def _tx_timeout_bs(self) -> None:
        with self._tx_lock:
            self._tx_timer = None
        self._timeout("N_Bs: 等待流控帧超时")

    def _tx_timeout_cs(self) -> None:
        with self._tx_lock:
            if self._tx_state != IsoTpState.TX_CF:
                return
            self._tx_timer = None
        # 下一个连续帧
        with self._tx_lock:
            if self._tx_offset >= len(self._tx_buf):
                self._tx_complete()
                return
            # BS 块控制
            if self._tx_bs_remain != -1:
                if self._tx_bs_remain == 0:
                    # 一个块发送完毕, 等待下一个 FC
                    self._tx_state = IsoTpState.TX_FF
                    self._start_timer(self._tx_timeout_bs, "N_Bs", self.timing.n_bs)
                    return
                self._tx_bs_remain -= 1
            self._send_cf()
            self._start_timer(self._tx_timeout_cs, "N_Cs", self.timing.n_cs)

    def _tx_complete(self) -> None:
        self._stop_timer(self._tx_timer)
        self._tx_state = IsoTpState.IDLE
        self._tx_done_event.set()

    def _abort_tx(self) -> None:
        self._stop_timer(self._tx_timer)
        self._tx_state = IsoTpState.IDLE
        self._tx_buf.clear()
        self._tx_done_event.set()

    # ------------------------------------------------------------------
    # 接收侧
    # ------------------------------------------------------------------

    def _handle_sf(self, data: bytes) -> None:
        # SF 长度字段为 4 位 (0~0x0F), 标准允许最大 7; 经典 CAN 与 CAN FD 一致
        n = data[0] & 0x0F
        if n == 0 or n > min(0x0F, len(data) - 1):
            self._error(f"非法单帧长度: {n}")
            return
        payload = bytes(data[1:1 + n])
        self._complete_rx(payload)

    @staticmethod
    def _frame_capacity(data: bytes, pci_bytes: int) -> int:
        """根据实际收到的帧长度(DLC)判定该帧可承载的数据字节数。
        8 字节 -> 经典 CAN; >8 字节 -> CAN FD (含短 DLC 情况)。"""
        return max(0, len(data) - pci_bytes)

    def _handle_ff(self, data: bytes) -> None:
        if self._rx_state != IsoTpState.IDLE:
            # 收到新首帧但上一个未完成 -> 清除旧数据
            self._error("重叠接收: 丢弃未完成的上一个报文")
        if len(data) < 3:
            self._error("首帧长度不足")
            return
        # 12 位长度
        length = ((data[0] & 0x0F) << 8) | data[1]
        if length == 0 or length > 0x0FFF:
            self._error(f"非法首帧长度: {length}")
            return
        self._rx_state = IsoTpState.RX_FF
        self._rx_expected_len = length
        self._rx_buf = bytearray()
        self._rx_seq = 1
        # CAN FD 首帧最多携带 62 字节(64B 帧), 按实际 DLC 自适应
        payload_cap = self._frame_capacity(data, 2)
        chunk = data[2:2 + payload_cap]
        self._rx_buf += chunk
        self._start_timer(self._rx_timeout_ar, "N_Ar", self.timing.n_ar)
        if self.auto_fc:
            self._send_fc(FcFlag.CONTINUE_TO_SEND)

    def _handle_cf(self, data: bytes) -> None:
        if self._rx_state not in (IsoTpState.RX_FF, IsoTpState.RX_CF):
            return
        sn = data[0] & 0x0F
        if sn != self._rx_seq:
            self._error(f"连续帧序列号错误: 期望{self._rx_seq}, 收到{sn}")
            return
        chunk = data[1:]
        self._rx_buf += chunk
        self._rx_seq = (self._rx_seq + 1) & 0x0F
        self._rx_state = IsoTpState.RX_CF
        self._restart_timer(self._rx_timer, self._rx_timeout_ar, "N_Ar", self.timing.n_ar)

        if len(self._rx_buf) >= self._rx_expected_len:
            self._rx_buf = self._rx_buf[:self._rx_expected_len]
            self._complete_rx(bytes(self._rx_buf))

    def _send_fc(self, fc_flag: FcFlag, block_size: int = 0, st_min_ms: float = 0.0) -> None:
        fc = IsoTpFlowControl(fc_flag, block_size, st_min_ms)
        frame = bytearray(fc.to_bytes())
        frame = self._pad(frame)
        self._can_send(self.rx_id, bytes(frame))

    def _complete_rx(self, payload: bytes) -> None:
        self._stop_timer(self._rx_timer)
        self._rx_state = IsoTpState.IDLE
        self._rx_buf.clear()
        if self.on_indication:
            self.on_indication(self.tx_id, payload)

    def _rx_timeout_ar(self) -> None:
        with self._tx_lock:
            self._rx_timer = None
        self._timeout("N_Ar: 接收首帧/连续帧超时")
        self._rx_state = IsoTpState.IDLE

    # ------------------------------------------------------------------
    # 工具方法
    # ------------------------------------------------------------------

    def _pad(self, frame: bytearray) -> bytearray:
        """按控制器要求填充 (默认不填充)"""
        if self.padding:
            while len(frame) < self.frame_len:
                frame.append(0xCC)
        return frame

    def _start_timer(self, handler, name: str, timeout_s: float) -> None:
        self._stop_timer(self._tx_timer if name.startswith("N_") else self._rx_timer)
        timer = threading.Timer(timeout_s, handler)
        timer.daemon = True
        if name.startswith("N_B") or name.startswith("N_C"):
            self._tx_timer = timer
        else:
            self._rx_timer = timer
        timer.start()

    def _restart_timer(self, timer, handler, name: str, timeout_s: float) -> None:
        if timer:
            timer.cancel()
        self._start_timer(handler, name, timeout_s)

    @staticmethod
    def _stop_timer(timer: Optional[threading.Timer]) -> None:
        if timer:
            timer.cancel()

    def _error(self, msg: str) -> None:
        if self.on_error:
            self.on_error(msg)

    def _timeout(self, msg: str) -> None:
        if self.on_timeout:
            self.on_timeout(msg)
        else:
            self._error(msg)

    # ------------------------------------------------------------------
    # 析构
    # ------------------------------------------------------------------

    def close(self) -> None:
        """停止所有定时器, 清理状态。"""
        self._stop_timer(self._tx_timer)
        self._stop_timer(self._rx_timer)
        self._tx_state = IsoTpState.IDLE
        self._rx_state = IsoTpState.IDLE
        self._tx_buf.clear()
        self._rx_buf.clear()


# ---------------------------------------------------------------------------
# 使用示例
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    import threading

    def send_can(arb_id: int, data: bytes, recv_tp=None):
        print(f"[TX] 0x{arb_id:03X}: {data.hex().upper()}")
        # 模拟对端: 收到首帧后回 FlowControl
        if recv_tp and (data[0] >> 4) == NPciType.FF:
            threading.Timer(0.05, lambda: recv_tp.on_can_frame(0x7E8, bytes.fromhex("30 00 00"))).start()

    tp = IsoTpLayer(
        can_send=send_can,
        rx_id=0x7E0,     # 本端请求 ID
        tx_id=0x7E8,     # 对端响应 ID
        frame_len=FrameType.CLASSIC,
        auto_fc=True,
    )

    def on_indication(rx_id: int, data: bytes):
        print(f"[RX] 0x{rx_id:03X}: {data.hex().upper()}")

    tp.on_indication = on_indication

    # 单帧示例: UDS ReadDataByIdentifier
    tp.send(bytes.fromhex("22 F1 90"))

    # 多帧示例: 31 01 02 03 ... (首帧+连续帧)
    send_can.__defaults__ = (tp,)  # 传入对端回 FC 的引用
    payload = bytes.fromhex("31 01 02 03 04") + bytes(range(0x10, 0x10 + 20))
    tp.send(payload)

    # 模拟对端回多个帧 (总长 4 + 7 + 7 = 18 = 0x12)
    print("\n--- [CAN] 模拟接收对端响应 (经典 CAN) ---")
    tp.on_can_frame(0x7E8, bytes.fromhex("10 12 62 F1 90 01"))
    for i in range(0, 14, 7):
        sn = (i // 7) + 1
        chunk = bytes([0x20 | (sn & 0x0F)]) + bytes.fromhex("AA BB CC DD EE FF 11")
        tp.on_can_frame(0x7E8, chunk)

    # ================= CAN FD 演示 =================
    tp_fd = IsoTpLayer(
        can_send=send_can,
        rx_id=0x7E0,
        tx_id=0x7E8,
        frame_len=FrameType.FD_64,
        auto_fc=True,
    )
    tp_fd.on_indication = on_indication
    send_can.__defaults__ = (tp_fd,)

    # CAN FD 多帧发送: 总长 100 字节, FF 携带 62 字节, 之后 CF 每帧 62 字节
    print("\n--- [CAN FD] 发送 100 字节 ---")
    payload = bytes(range(100))
    tp_fd.send(payload)

    # CAN FD 接收: FF(600字节) + CF 每帧 62 字节 (按实际长度发送, 不额外填充)
    print("\n--- [CAN FD] 模拟接收大响应 ---")
    big = bytes(i % 256 for i in range(600))          # 600 字节响应
    tp_fd.on_can_frame(0x7E8, bytes([0x10 | ((len(big) >> 8) & 0x0F), len(big) & 0xFF]) + big[:62])
    sn = 1
    off = 62
    while off < len(big):
        seg = big[off:off + 62]
        frame = bytes([0x20 | (sn & 0x0F)]) + seg     # 只发实际数据字节
        tp_fd.on_can_frame(0x7E8, frame)
        sn += 1
        off += 62

    tp.close()
    tp_fd.close()
