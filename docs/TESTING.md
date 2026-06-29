# Kế hoạch kiểm thử

Thực hiện lần đầu khi bánh xe không chạm đất.

## A. Kiểm thử giao tiếp

1. Bật gateway, kiểm tra MAC và kênh.
2. Bật tay cầm, kiểm tra gateway học đúng MAC.
3. Xác nhận telemetry xuất hiện trên Serial tay cầm.
4. Di chuyển joystick nhưng chưa ARM: PWM phải bằng 0.
5. Kiểm tra `ack_control_sequence` tăng liên tục.

## B. Kiểm thử ARM

1. Giữ ga khác 0 rồi giữ ARM: không được ARM.
2. Đưa ga về 0 nhưng không giữ Deadman: không được ARM.
3. Neutral + Deadman + ARM dưới 500 ms: không được ARM.
4. Neutral + Deadman + ARM trên 500 ms: chuyển `ARMED`.

## C. Kiểm thử mất liên kết

1. Khi xe chạy chậm, tắt tay cầm.
2. Gateway phải hạ GPIO25 sau khoảng 150 ms.
3. STM32 chuyển `FAILSAFE`, giảm PWM nhanh và về `DISARMED`.
4. Bật tay cầm lại trong khi đang giữ ga: xe không được tự chạy.
5. Phải neutral + Deadman + ARM lại.

## D. Kiểm thử UART

1. Khi đang chạy chậm, rút dây UART TX từ gateway.
2. STM32 phải failsafe sau tối đa khoảng 120 ms cộng thời gian giảm tốc.
3. Cắm lại UART: xe vẫn phải ở `DISARMED`.

## E. Kiểm thử E-stop

1. Khi đang chạy chậm, kéo GPIO18 xuống LOW.
2. PWM phải về 0 ngay.
3. Thả E-stop: xe vẫn không được chạy.
4. Neutral, nhả Deadman, giữ ARM 2 giây để xóa latch.
5. Sau đó phải ARM bình thường lại.

## F. Kiểm thử tải thật

Chỉ thực hiện sau khi A–E đạt yêu cầu:

- Giới hạn `VC_MAX_PWM` ở 150–250 trước.
- Đo khoảng cách dừng.
- Kiểm tra nhiệt driver, dòng động cơ và sụt áp pin.
- Tăng giới hạn PWM từng bước nhỏ.
- Không dùng E-stop phần mềm thay cho mạch E-stop vật lý.
