# iso-uds-tp

UDS (Unified Diagnostic Services) 诊断 TP 传输层处理类，实现 ISO-TP (ISO 15765-2) 协议。

## 特性

- **单帧 / 多帧收发**：支持 SF (Single Frame) 与 FF + CF (First/Consecutive Frame) 分段与重组
- **流控处理**：发送侧处理对端 FlowControl (BS/STmin)，接收侧自动发送流控帧
- **CAN & CAN FD**：发送侧可通过 `frame_len` 选择 8 字节经典 CAN 或 64 字节 CAN FD；接收侧根据实际帧长度 (DLC) 自动识别
- **超时管理**：N_As / N_Ar / N_Bs / N_Cr / N_Cs 定时参数可配置，线程安全的定时器
- **回调接口**：`on_indication` (收包完成)、`on_error`、`on_timeout`
- **无第三方依赖**：仅用标准库 `threading` / `time`，可与任何 CAN 驱动集成 (python-can 等)

## 快速开始

```python
from iso_tp_layer import IsoTpLayer, FrameType

def send_can(arb_id: int, data: bytes):
    # 将数据帧发送到 CAN 总线
    my_bus.send(can.Message(arbitration_id=arb_id, data=data))

tp = IsoTpLayer(
    can_send=send_can,
    rx_id=0x7E0,            # 本端发送诊断请求使用的 CAN ID
    tx_id=0x7E8,            # 对端响应使用的 CAN ID
    frame_len=FrameType.CLASSIC,   # 或 FrameType.FD_64 使用 CAN FD
    auto_fc=True,
)

def on_indication(rx_id: int, data: bytes):
    print(f"收到完整报文: {data.hex().upper()}")

tp.on_indication = on_indication

# 发送 UDS 请求 (ReadDataByIdentifier)
tp.send(bytes.fromhex("22 F1 90"))

# 每收到一帧 CAN 消息后喂给 TP 层
tp.on_can_frame(msg.arbitration_id, msg.data)
```

## 运行测试

```bash
python iso_tp_layer.py
```

自测脚本会模拟 CAN / CAN FD 的收发与流控，不依赖真实总线。

## API 概览

| 方法 / 属性 | 说明 |
| --- | --- |
| `IsoTpLayer(can_send, rx_id, tx_id, frame_len, padding, auto_fc, timing)` | 构造 TP 层实例 |
| `send(data, timeout_ms=5000)` | 发送诊断数据 (阻塞直到完成或超时) |
| `on_can_frame(arb_id, data)` | 将收到的 CAN 帧喂给 TP 层 |
| `on_indication(rx_id, data)` | 接收完成回调 |
| `on_error(msg)` / `on_timeout(msg)` | 错误 / 超时回调 |
| `IsoTpFlowControl` | 流控帧编解码 (fc_flag / BS / STmin) |
| `IsoTpTiming` | N_XX 超时参数 |
| `FrameType.CLASSIC` / `FrameType.FD_64` | 帧长选择 |

## 协议说明

- **Single Frame**：PCI 低 4 位为数据长度，最多 7 字节
- **First Frame**：PCI 12 位长度，CAN 携带 6 字节 / CAN FD 携带 62 字节
- **Consecutive Frame**：PCI 低 4 位为 SN (1~15 循环)，CAN 携带 7 字节 / CAN FD 携带 62 字节
- **Flow Control**：`FC Flag + BlockSize + STmin`，支持 CONTINUE / WAIT / OVERFLOW 三种状态

## 限制

- 单条报文最大长度 4095 字节 (FF 长度字段为 12 位)
- 发送侧每帧按实际数据长度发送，不做强制填充 (如有控制器要求，可设置 `padding=True`)

## License

[MIT](LICENSE)