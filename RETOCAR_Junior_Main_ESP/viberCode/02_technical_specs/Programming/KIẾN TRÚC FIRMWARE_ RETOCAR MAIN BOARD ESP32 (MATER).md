# **KIẾN TRÚC FIRMWARE: MAIN BOARD ESP32**

## 1\. PHÂN TẦNG ĐIỀU KHIỂN (CASCADED CONTROL ARCHITECTURE)

- **Tầng Cao (Navigation Layer):** \* **Input:** Tọa độ đích (Auto Pose) hoặc Vị trí vạch (Auto Line).
  - **Feedback:** Odometry (Encoder + IMU) hoặc Trạng thái 5 mắt Line.
  - **Output:** Vận tốc mục tiêu tổng quát của xe (V_x, V_y, omega).
- **Tầng Thấp (Velocity Layer):**
  - **Input:** Tốc độ mục tiêu cho từng bánh (tính từ Động học nghịch).
  - **Feedback:** Tốc độ thực tế từ Encoder (do STM32 gửi lên).
  - **Output:** Giá trị PWM trực tiếp cho Driver DRV8833.

## 2\. PHÂN BỔ TÁC VỤ TRÊN DUAL-CORE (FREERTOS STRATEGY)

Tận dụng tối đa 2 nhân của ESP32 để triệt tiêu độ trễ truyền thông ảnh hưởng đến điều khiển:

### 🟢 Core 1: The Control Heart (Ưu tiên 5 - Cao nhất)

- **Task_Control (10ms):**
  - Đọc cảm biến siêu âm (qua ngắt External Interrupt).
  - Tính toán Odometry & PID Tầng cao.
  - Tính toán Kinematics & PID Tầng thấp.
  - Xuất Hardware PWM (LEDC Driver).

### 🔵 Core 0: The Communication Hub (Ưu tiên 4 & 3)

- **Task_Comm_Slave (10ms):** Nhận và giải mã gói tin UART DMA từ STM32. Cập nhật vào vùng nhớ dùng chung.
- **Task_Radio (30ms):** Quản lý ESP-NOW. Nhận lệnh từ Joystick và gửi dữ liệu Telemetry (Vị trí, Pin, Cảm biến) về cho người dùng.
- **Task_System (100ms):** Quản lý máy trạng thái, kiểm tra điện áp Pin và thực hiện logic bảo vệ (Failsafe).

## 3\. MÁY TRẠNG THÁI HỆ THỐNG (SYSTEM STATE MACHINE)

Kiến trúc firmware cần quản lý các chuyển đổi trạng thái một cách chặt chẽ:

- **MODE_MANUAL:** Chạy theo lệnh trực tiếp từ Joystick. Áp dụng Exponential Mapping để xe xoay mượt mà.
- **MODE_AUTO_LINE:** Kích hoạt bộ PID Line-Follower. Lấy dữ liệu 5 mắt line từ vùng nhớ dùng chung làm Feedback.
- **MODE_AUTO_POSE:** Kích hoạt bộ PID Navigation. Xe tự di chuyển đến tọa độ \$(x, y)\$ mong muốn.
- **STATE_EMERGENCY:** Trạng thái dừng cưỡng bức. Kích hoạt ngay lập tức khi Siêu âm báo vật cản hoặc lệnh dừng từ Joystick.

## 4\. QUẢN LÝ DỮ LIỆU DÙNG CHUNG (SHARED DATA STRUCTURE)

Để 2 Core "nói chuyện" với nhau mà không bị xung đột, chúng ta sử dụng một cấu trúc dữ liệu trung tâm:

- **Struct RobotState:** Lưu trữ Tọa độ hiện tại, Góc hướng, Trạng thái 5 mắt line, Khoảng cách vật cản và Điện áp pin.
- **Struct RobotCommand:** Lưu trữ Vận tốc mục tiêu và Chế độ hoạt động (Mode).
- **Cơ chế:** Sử dụng **Mutex (Semaphore)** để bảo vệ các Struct này khi Task_Control và Task_Comm_Slave truy cập cùng lúc.

## 5\. CƠ CHẾ AN TOÀN (SAFETY LAYER)

- **Hardware Stop:** Siêu âm sử dụng ngắt chân Echo, tác động trực tiếp vào biến dừng trong Task_Control để dừng xe trong < 50ms.
- **Communication Watchdog:** Nếu Core 0 không nhận được dữ liệu từ Joystick hoặc Slave trong một khoảng thời gian (ví dụ 500ms), nó sẽ tự động ghi lệnh dừng vào RobotCommand.