# **BẢN MÔ TẢ YÊU CẦU TỔNG THỂ: HỆ THỐNG RETOCAR JUNIOR PRO**

## 1\. GIỚI THIỆU MỤC TIÊU

**RETOCAR Junior Pro** là nền tảng robot tự hành nâng cao, tập trung vào việc làm chủ các thuật toán **Định vị (Odometry)**, **Điều khiển phản hồi (PID)** và **Động học Mecanum**. Hệ thống được thiết kế theo kiến trúc điều khiển phân tán để tối ưu hóa hiệu suất và độ chính xác của cảm biến.

## 2\. KIẾN TRÚC PHẦN CỨNG XE (VEHICLE HARDWARE)

### 2.1. Master (Trung tâm điều hành): ESP32-WROOM-32 (30-pin)

- **Vai trò:** Là "não bộ" duy nhất đưa ra quyết định di chuyển và thực thi lệnh.
- **Điều khiển động cơ:** Trực tiếp xuất 4 kênh **Hardware PWM** (Tốc độ) và 4 chân **GPIO** (Hướng) cho 2 mạch DRV8833. Việc điều khiển trực tiếp giúp loại bỏ hoàn toàn độ trễ truyền thông.
- **Cảm biến an toàn:** Kết nối trực tiếp **Siêu âm (HC-SR04)** để xử lý ngắt và phản xạ né vật cản tức thì.
- **Định hướng:** Kết nối **IMU MPU6050** qua I2C để lấy dữ liệu góc hướng (Yaw) phục vụ bù trừ sai số cơ khí.
- **Mở rộng:** 01 RC Servo và 01 Buzzer.

### 2.2. Slave (Trạm cảm biến thông minh): STM32F103C8T6

- **Vai trò:** Là "giác quan" chuyên dụng, thu thập dữ liệu thô và báo cáo về Master.
- **Encoder:** Tận dụng tối đa **4 Timer phần cứng (TIM1-TIM4)** để đọc 4 bộ Encoder AB. Đảm bảo độ phân giải cao nhất và không mất xung ở mọi tốc độ.
- **Dò Line:** Đọc trạng thái 05 mắt cảm biến hồng ngoại.
- **Báo hiệu:** Nhận lệnh từ Master để điều khiển **LED RGB** (mức logic 0/1) nhằm hiển thị trạng thái hệ thống.

### 2.3. Hệ thống Nguồn

- **Nguồn:** Pin Li-ion 2S (7.4V - 8.4V).
- **Cấu trúc:** Loại bỏ mạch sạc nội vi. Sử dụng bộ sạc ngoài chuyên dụng.
- **An toàn:** Tích hợp Diode chống ngược cực và mạch phân áp đọc điện áp Pin (ADC).

## 3\. KIẾN TRÚC BOARD ĐIỀU KHIỂN (JOYSTICK CONTROLLER)

### 3.1. Phần cứng

- **MCU:** ESP32-WROOM-32.
- **Hiển thị:** Màn hình **TFT SPI 2.4 inch**, sử dụng thư viện **LovyanGFX** và **LVGL**.
- **Input:** 02 Cụm Joystick Analog (3-axis control) và 02 nút nhấn tùy biến.
- **Phản hồi:** 01 Buzzer phát tín hiệu cảnh báo mất kết nối hoặc va chạm.

### 3.2. Chức năng UI (LVGL Screens)

- **Dashboard:** Hiển thị tọa độ thực thời \$(x, y)\$, hướng xe, tốc độ 4 bánh và dung lượng Pin xe.
- **Tuning Mode:** Giao diện cho phép tinh chỉnh trực tiếp K_p, K_i, K_d và lưu vào Flash của ESP32 trên xe thông qua ESP-NOW.

## 4\. KIẾN TRÚC PHẦN MỀM (SOFTWARE ARCHITECTURE)

### 4.1. Master (Hệ điều hành chính)

- **Phương pháp:** **FreeRTOS (Dual-core)** kết hợp **System State Machine**.
- **Quản lý trạng thái (Brain):**
  - STATE_MANUAL: Nhận lệnh từ Joystick, tính toán động học nghịch (Inverse Kinematics) và xuất PWM.
  - STATE_AUTO_LINE: Lấy dữ liệu mắt Line từ Slave, chạy thuật toán PID bám vạch.
  - STATE_AUTO_POINT: Sử dụng dữ liệu Encoder từ Slave để chạy Odometry đi đến tọa độ đích.
  - STATE_EMERGENCY: Dừng khẩn cấp khi cảm biến Siêu âm báo vật cản hoặc mất kết nối RF.
- **Phân bổ Core:** Core 1 xử lý tính toán PID/PWM (10ms); Core 0 xử lý ESP-NOW và UART Communication.

### 4.2. Slave (Xử lý dữ liệu thô)

- **Phương pháp:** **Interrupt-Driven** (Hướng ngắt).
- **Cơ chế:** Cứ mỗi 10ms - 20ms, Slave đóng gói dữ liệu số xung 4 bánh và trạng thái 5 mắt Line thành một struct và đẩy lên Master qua **UART DMA**.

### 4.3. Joystick (Giao diện người dùng)

- **Xử lý:** Task UI chạy LVGL độc lập; Task Input đọc ADC và áp dụng bộ lọc **Exponential Mapping** để điều khiển xe mượt mà hơn ở dải tốc độ thấp.

## 5\. GIAO THỨC TRUYỀN THÔNG (PROTOCOLS)

- **ESP-NOW (Không dây):** Joystick gửi lệnh vận tốc và thông số PID; Master gửi lại dữ liệu Telemetry (tọa độ, pin, khoảng cách vật cản).
- **UART (Nội bộ):** Slave gửi dữ liệu Encoder/Line; Master gửi lệnh điều khiển LED RGB/Buzzer.

## 6\. TIÊU CHÍ NGHIỆM THU (ACCEPTANCE CRITERIA)

- **Chính xác:** Xe đi thẳng 2m, sai số lệch ngang không quá **3cm**.
- **Định vị:** Xe xoay tại chỗ 360 độ, sai số góc hướng sau khi xoay \$< 1^\\circ\$ (nhờ kết hợp IMU).
- **An toàn:** Phản ứng dừng khẩn cấp với vật cản thực hiện trong vòng **50ms**.
- **HMI:** Giao diện Joystick cập nhật thông tin xe ổn định ở mức **20-30 FPS**, không gây lag lệnh điều khiển.