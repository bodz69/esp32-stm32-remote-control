# Sơ đồ đấu nối

## 1. ESP32 gateway với STM32

```text
ESP32 GPIO17 TX2  ---------->  STM32 USART1 RX
ESP32 GPIO16 RX2  <----------  STM32 USART1 TX
ESP32 GND         -----------  STM32 GND
ESP32 GPIO25      ---------->  STM32 GPIO input tùy chọn (COMM_ENABLE)
```

Không nối TX với TX hoặc RX với RX.

## 2. COMM_ENABLE tùy chọn

Gateway đặt GPIO25:

```text
HIGH: ESP-NOW đang nhận lệnh mới hợp lệ
LOW : chưa có lệnh, mất sóng hoặc timeout
```

Tại STM32:

1. Chọn một chân GPIO input còn trống trong CubeMX.
2. Gắn điện trở kéo xuống ngoài khoảng 10 kΩ để khi ESP32 mất nguồn, chân tự về LOW.
3. Trong vòng lặp gọi:

```c
VehicleControl_SetHardwareLinkState(
    HAL_GPIO_ReadPin(COMM_EN_GPIO_Port, COMM_EN_Pin) == GPIO_PIN_SET);
```

Không dùng PA10 trong dự án hiện tại vì PA10 đang được cấu hình output.

## 3. Nguồn

- Nối chung GND giữa ESP32, STM32 và driver.
- Không cấp servo công suất lớn trực tiếp từ chân 5 V yếu của board phát triển.
- Nguồn servo/driver cần đủ dòng và có tụ lọc gần tải.
- Không cho dòng động cơ đi qua đường GND tín hiệu mảnh; nên bố trí star ground hoặc đường hồi dòng riêng.

## 4. Driver động cơ

Mã STM32 giả định hai kênh TIM1 điều khiển hai đầu vào chiều:

```text
TIM1_CH1 > 0, TIM1_CH2 = 0  => tiến
TIM1_CH1 = 0, TIM1_CH2 > 0  => lùi
Cả hai = 0                   => coast/stop tùy driver
```

Cần đối chiếu datasheet driver. Một số driver dùng chân PWM + DIR thay vì hai PWM; khi đó phải sửa `motor_write_pwm()`.
