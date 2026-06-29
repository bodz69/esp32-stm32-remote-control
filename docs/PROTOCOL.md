# Giao thức truyền thông

## ESP-NOW control packet — 22 byte

| Trường | Kích thước | Nội dung |
|---|---:|---|
| magic | 2 | `0xCAFE` |
| version | 1 | `1` |
| message_type | 1 | `0x01` |
| session_id | 2 | Phiên tay cầm |
| sequence | 2 | Số thứ tự lệnh |
| timestamp_ms | 4 | `millis()` của tay cầm |
| throttle | 2 | `-1000..1000` |
| steering | 2 | `-1000..1000` |
| buttons | 2 | Bit nút nhấn |
| flags | 1 | ARM/Deadman/E-stop/... |
| reserved | 1 | Dự phòng |
| CRC-16 | 2 | CRC-16/CCITT-FALSE |

## UART frame

```text
AA 55 | VERSION | TYPE | PAYLOAD_LEN | SEQ_LO SEQ_HI | PAYLOAD | CRC_LO CRC_HI
```

CRC được tính từ `VERSION` đến hết `PAYLOAD`; hai byte SOF không nằm trong CRC.

## UART control payload — 14 byte

| Trường | Kích thước |
|---|---:|
| session_id | 2 |
| wireless_sequence | 2 |
| command_age_ms | 2 |
| throttle | 2 |
| steering | 2 |
| buttons | 2 |
| flags | 1 |
| link_quality | 1 |

Gateway dùng sequence UART riêng để mọi frame timeout/STOP đều được STM32 tiếp nhận. `wireless_sequence` được giữ trong payload để telemetry xác nhận đúng lệnh tay cầm.

## Flags

| Bit | Tên | Ý nghĩa |
|---:|---|---|
| 0 | ARM_REQUEST | Người dùng đang giữ ARM |
| 1 | DEADMAN | Người dùng đang giữ Deadman |
| 2 | ESTOP | E-stop phần mềm đang hoạt động |
| 3 | SLOW_MODE | Giới hạn PWM còn 40% |
| 4 | HORN | Dự phòng còi |
| 7 | LINK_OK | Gateway xác nhận ESP-NOW còn mới |

## Quy tắc an toàn

STM32 chỉ xem lệnh hợp lệ khi đồng thời:

```text
CRC đúng
UART frame mới
command_age_ms <= 150 ms
LINK_OK = 1
throttle và steering trong -1000..1000
sequence mới hơn
```
