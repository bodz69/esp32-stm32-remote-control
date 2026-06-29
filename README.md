# ESP32–STM32 Remote Control

Hệ thống điều khiển động cơ và servo từ xa bằng hai ESP32 và một STM32.

Tay cầm đọc joystick, gửi lệnh qua ESP-NOW đến ESP32 đặt trên xe. ESP32 này đóng vai trò gateway, chuyển lệnh xuống STM32 bằng UART và gửi trạng thái của xe ngược lại tay cầm.

```mermaid
flowchart LR
    A[ESP32 tay cầm<br/>Joystick + nút nhấn]
    B[ESP32 gateway<br/>ESP-NOW ↔ UART]
    C[STM32<br/>Điều khiển an toàn]
    D[Driver động cơ]
    E[Servo lái]

    A <-->|ESP-NOW hai chiều| B
    B <-->|UART 115200 bps| C
    C --> D
    C --> E
```

## Mục tiêu

Dự án tập trung giải quyết ba vấn đề:

- Truyền lệnh điều khiển ổn định giữa tay cầm và xe.
- Không để xe tiếp tục chạy bằng một lệnh cũ khi mất kết nối.
- Buộc người vận hành phải ARM lại sau lỗi hoặc mất sóng.

Đây là nền tảng cho xe điều khiển từ xa. Encoder, PID tốc độ, đo dòng và điện áp pin có thể được bổ sung sau mà không phải thay đổi kiến trúc chính.

## Chức năng chính

- Điều khiển ga và góc lái ở tần số 50 Hz.
- ESP-NOW hai chiều giữa hai ESP32.
- UART hai chiều giữa gateway và STM32.
- CRC-16, sequence và session ID để kiểm tra dữ liệu.
- Telemetry từ STM32 về tay cầm.
- Trạng thái `DISARMED`, `ARMED`, `RUNNING`, `FAILSAFE` và `ESTOP`.
- Chỉ ARM khi joystick ở giữa, Deadman được giữ và nút ARM được giữ đủ thời gian.
- Mất ESP-NOW, mất UART hoặc nhả Deadman đều đưa hệ thống về trạng thái an toàn.
- E-stop phần mềm dừng PWM ngay và giữ trạng thái lỗi cho tới khi reset đúng quy trình.

## Cấu trúc repository

```text
firmware/
├── esp32_remote/             Tay cầm ESP32, mở bằng Arduino IDE
├── esp32_gateway/            Gateway ESP32 trên xe, mở bằng Arduino IDE
└── stm32_controller/
    ├── Core/Inc/             Header thêm vào STM32CubeIDE
    ├── Core/Src/             Giao thức và state machine
    └── integration/          main.c tham khảo đã tích hợp

docs/
├── PROTOCOL.md               Cấu trúc packet và frame UART
├── WIRING.md                 Sơ đồ đấu nối
└── TESTING.md                Các bước kiểm thử trên phần cứng

tests/                        Kiểm thử CRC, parser và logic an toàn
```

## Phần cứng sử dụng

- 2 × ESP32.
- 1 × STM32 có TIM1, TIM2 và USART1.
- 2 joystick analog hoặc hai trục joystick.
- Nút ARM, Deadman và E-stop.
- Driver động cơ DC.
- Servo lái.
- Nguồn phù hợp với động cơ và servo.

### Chân mặc định trên tay cầm

| Chức năng | GPIO |
|---|---:|
| Ga | 35 |
| Lái | 32 |
| ARM | 4 |
| Deadman | 5 |
| E-stop phần mềm | 18 |
| LED trạng thái | 2 |

### Chân mặc định trên gateway

| Chức năng | GPIO |
|---|---:|
| UART RX từ STM32 | 16 |
| UART TX tới STM32 | 17 |
| `COMM_ENABLE` | 25 |
| LED trạng thái | 2 |

## Cài đặt

### 1. Nạp ESP32 gateway

Mở thư mục:

```text
firmware/esp32_gateway/
```

Mở `esp32_gateway.ino` bằng Arduino IDE, chọn đúng board ESP32 và nạp chương trình.

Sau khi nạp, mở Serial Monitor ở 115200 bps và ghi lại địa chỉ:

```text
Gateway MAC: XX:XX:XX:XX:XX:XX
```

### 2. Cập nhật địa chỉ gateway trên tay cầm

Mở:

```text
firmware/esp32_remote/esp32_remote.ino
```

Thay địa chỉ trong `GATEWAY_MAC` bằng MAC vừa đọc được. Hai ESP32 phải dùng cùng giá trị `ESPNOW_CHANNEL`.

Sau đó nạp chương trình cho ESP32 tay cầm. Khi bật nguồn, giữ cả hai joystick ở vị trí giữa trong lúc hiệu chuẩn.

### 3. Tích hợp STM32

Chép các file trong:

```text
firmware/stm32_controller/Core/Inc/
firmware/stm32_controller/Core/Src/
```

vào đúng thư mục `Core/Inc` và `Core/Src` của dự án STM32CubeIDE.

File dưới đây là bản tham khảo đã tích hợp với cấu hình TIM1, TIM2 và USART1 của dự án gốc:

```text
firmware/stm32_controller/integration/main_reference.c
```

Không nên chép đè ngay nếu cấu hình chân hoặc timer của bo mạch đang dùng khác với dự án mẫu. Hãy đối chiếu trong CubeMX trước.

### 4. Đấu UART

```text
ESP32 GPIO17 TX  →  STM32 USART1 RX
ESP32 GPIO16 RX  ←  STM32 USART1 TX
ESP32 GND        ↔  STM32 GND
```

Chi tiết nguồn, driver và chân `COMM_ENABLE` nằm trong [docs/WIRING.md](docs/WIRING.md).

## Cách vận hành

1. Bật STM32 và gateway. Xe bắt đầu ở trạng thái `DISARMED`.
2. Bật tay cầm và để joystick ở giữa.
3. Giữ Deadman.
4. Giữ ARM ít nhất 500 ms.
5. Tiếp tục giữ Deadman trong khi điều khiển.
6. Khi nhả Deadman hoặc mất kết nối, xe dừng và phải ARM lại.

Để xóa trạng thái E-stop: nhả E-stop, đưa joystick về giữa, nhả Deadman rồi giữ ARM trong 2 giây.

## Kết quả hiện tại

Bộ kiểm thử trên máy tính đã kiểm tra:

- CRC-16 và parser UART.
- Sequence quay vòng.
- Điều kiện ARM.
- Mất ESP-NOW và timeout UART.
- Tay cầm khởi động lại giữa lúc xe đang chạy.
- E-stop và quy trình xóa latch.

Kết quả mong đợi:

```text
All protocol tests passed.
Sizes: WirelessControl=22 WirelessTelemetry=32 UartControl=14 UartTelemetry=18
All vehicle-control safety tests passed.
```

Chạy kiểm thử trên Linux, WSL hoặc Git Bash có GCC:

```bash
./tests/run_tests.sh
```

## Giới hạn hiện tại

- Chưa kiểm thử trực tiếp trên toàn bộ phần cứng của từng người dùng.
- Telemetry pin, dòng điện và tốc độ động cơ đang để giá trị mặc định nếu chưa gắn cảm biến.
- ESP-NOW chưa bật mã hóa PMK/LMK.
- Điều khiển động cơ hiện là vòng hở; chưa có encoder và PID tốc độ.
- E-stop GPIO18 chỉ là lớp bảo vệ phần mềm. Xe thật vẫn cần E-stop vật lý cắt chân enable hoặc nguồn điều khiển driver.

Lần chạy đầu nên nâng bánh xe khỏi mặt đất và giới hạn PWM ở mức thấp.

## Hướng phát triển

- Thêm encoder và PID tốc độ.
- Đọc điện áp pin, dòng động cơ và nhiệt độ driver.
- Lưu hiệu chuẩn joystick vào NVS.
- Bật mã hóa ESP-NOW và khóa MAC cố định.
- Bổ sung màn hình OLED hoặc buzzer trên tay cầm.

## License

Phát hành theo giấy phép [MIT](LICENSE).
