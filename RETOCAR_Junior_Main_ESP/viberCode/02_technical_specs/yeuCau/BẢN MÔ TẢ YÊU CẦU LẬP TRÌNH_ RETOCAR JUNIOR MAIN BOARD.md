# **BẢN MÔ TẢ YÊU CẦU LẬP TRÌNH: RETOCAR JUNIOR MAIN BOARD**

## 1\. KIẾN TRÚC PHẦN MỀM TỔNG QUÁT

Hệ thống hoạt động theo mô hình **Distributed Real-time Control**:

- **Master (ESP32-WROOM-32):** Là trung tâm điều hành (Brain), quản lý Máy trạng thái hệ thống, thuật toán PID/Odometry, truyền thông không dây và trực tiếp thực thi các tác vụ động lực/an toàn.
- **Slave (STM32F103C8T6):** Là trạm cảm biến thông minh (Smart Sensor Hub), thực hiện các tác vụ thu thập dữ liệu thô yêu cầu độ chính xác về thời gian thực từ phần cứng.
- **Giao thức kết nối:** UART2 với Baudrate 115200 hoặc cao hơn.

## 2\. NHIỆM VỤ CỦA SLAVE (STM32F103C8T6)

Sử dụng **Máy trạng thái (State Machine)** và hướng ngắt (Interrupt-driven) để xử lý dữ liệu.

### 2.1. Đọc Encoder độ phân giải cao

- Cấu hình đồng thời **4 bộ Timer phần cứng (TIM1, TIM2, TIM3, TIM4)** ở chế độ **Encoder Mode**.
- Đảm bảo việc đọc xung 2 pha A-B không bị mất xung ngay cả khi xe quay ở tốc độ tối đa (416rpm).

### 2.2. Thu thập dữ liệu cảm biến

- **Dò Line:** Đọc trạng thái Digital của 05 mắt hồng ngoại.
- **Giám sát Pin:** Đọc ADC và báo cáo điện áp pin về Master.

### 2.3. Thực thi báo hiệu

- Nhận lệnh từ Master để điều khiển **LED RGB** và hệ thống đèn xi-nhan theo mức logic 0/1.

### 2.4. Đẩy dữ liệu định kỳ (Data Pushing)

- Cứ mỗi 10ms - 20ms, Slave đóng gói dữ liệu (số xung 4 bánh, trạng thái 5 mắt Line, điện áp pin) thành một struct và đẩy lên Master qua **UART DMA** để giảm tải cho CPU.

## 3\. NHIỆM VỤ CỦA MASTER (ESP32-WROOM-32)

Sử dụng **FreeRTOS (Dual-core)** để tối ưu hóa hiệu năng tính toán.

### 3.1

Phân bổ Core xử lý

- **Core 1 (Control Task - 10ms):**
  - Trực tiếp xuất **Hardware PWM** điều khiển 4 động cơ
  - Đọc cảm biến **Siêu âm** và xử lý ngắt để dừng xe ngay lập tức khi gặp vật cản.
  - Đọc **IMU MPU6050** qua I2C để lấy góc hướng (Yaw).
  - Thực hiện thuật toán **PID & Odometry** dựa trên số xung nhận được từ Slave.
  - Điều khiển **RC Servo** và **Buzzer**.
- **Core 0 (Communication Task):**
  - Quản lý kết nối **ESP-NOW** với Joystick (Nhận lệnh vận tốc/PID, gửi Telemetry).
  - Xử lý nhận gói tin UART từ Slave và giải mã Checksum.

### 3.2

Quản lý trạng thái hệ thống (State Machine)

- **STATE_MANUAL:** Di chuyển theo lệnh Joystick.
- **STATE_AUTO_LINE:** Dò line dựa trên dữ liệu 5 mắt Line từ Slave.
- **STATE_AUTO_POINT:** Tự di chuyển đến tọa độ đích (x, y).
- **STATE_EMERGENCY:** Chế độ an toàn (Dừng xe, hú còi) khi phát hiện vật cản hoặc mất kết nối RF.

## 4\. GIAO THỨC TRUYỀN THÔNG UART (MASTER ↔ SLAVE)

Dữ liệu trao đổi theo cấu trúc gói tin (Struct) kèm **CRC8 Checksum**.

- **Slave → Master:** \[Header\]\[Length\]\[4x Encoder Data\]\[Line Status\]\[Battery Voltage\]\[CRC8\].
- **Master → Slave:** \[Header\]\[Length\]\[LED RGB State\]\[Buzzer/Indicator Command\]\[CRC8\].

## 5\. TIÊU CHÍ NGHIỆM THU PHẦN MỀM

- **Độ trễ:** Xe phản hồi lệnh từ Joystick với độ trễ **< 50ms**.
- **Phản xạ an toàn:** Phản ứng dừng khẩn cấp với vật cản thực hiện trong vòng **50ms**.
- **Độ chính xác:** Sai số định vị Odometry không quá **3cm** trên quãng đường **2m**.
- **Độ ổn định:** Hệ thống chạy liên tục không bị treo (Deadlock) giữa 2 MCU và không mất xung Encoder phần cứng.