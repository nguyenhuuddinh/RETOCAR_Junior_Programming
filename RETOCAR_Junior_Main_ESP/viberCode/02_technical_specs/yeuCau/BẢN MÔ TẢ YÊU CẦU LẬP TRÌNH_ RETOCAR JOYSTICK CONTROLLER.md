# **BẢN MÔ TẢ YÊU CẦU LẬP TRÌNH: RETOCAR JOYSTICK CONTROLLER**

## 1\. MÔI TRƯỜNG PHÁT TRIỂN & THƯ VIỆN

- **Vi điều khiển:** **ESP32-WROOM-32** (Dual-core để tách biệt tác vụ UI và Truyền thông).
- **Hệ điều hành:** **FreeRTOS**.
- **Thư viện đồ họa (UI):**
  - **LVGL (v8.3+):** Quản lý Widget, đồ thị và menu.
  - **LovyanGFX:** Thư viện Driver tốc độ cao cho màn hình **TFT SPI 2.4 inch**.
- **Giao thức không dây:** **ESP-NOW** (Chế độ Full-duplex: Gửi lệnh và nhận Telemetry).

## 2\. QUẢN LÝ NHẬP LIỆU (JOYSTICK & BUTTONS)

Yêu cầu xử lý dữ liệu thô từ **ADC1** (để tránh xung đột với WiFi/ESP-NOW):

- **Hiệu chuẩn (Calibration):** Tự động xác định điểm Zero khi khởi động.
- **Vùng chết (Dead-zone):** Thiết lập ngưỡng **5%** quanh điểm Zero để tránh xe bị trôi nhẹ.
- **Tính toán Vận tốc:**
  - **Vx, Vy:** Ánh xạ (Map) trực tiếp từ tọa độ Joystick sang dải **\[-100, 100\]**.
  - **Vận tốc xoay (\$\\omega\$):** Sử dụng **Hàm số mũ (Exponential Mapping)**. Khi gạt nhẹ xe xoay chậm để quan sát, khi gạt mạnh xe xoay nhanh.

## 3\. CẤU TRÚC ĐA TÁC VỤ (FREERTOS TASKS)

Hệ thống được chia thành 3 Task chính để đảm bảo hiệu suất:

- **Task UI (Core 0):** Chạy lv_timer_handler() để cập nhật giao diện và phản hồi cảm ứng/nút nhấn.
- **Task Input (Core 1):** Đọc ADC Joystick mỗi **20ms**, tính toán vận tốc tổng quát và đóng gói dữ liệu.
- **Task Comms (Core 0):** Quản lý truyền nhận **ESP-NOW**. Gửi lệnh điều khiển mỗi **30ms** và nhận Telemetry từ xe.

## 4\. GIAO DIỆN NGƯỜI DÙNG (LVGL GUI)

Thiết kế với 3 màn hình chính (Screens):

- **Màn hình Dashboard:** \* Hiển thị tọa độ thực thời (x, y), hướng xe và tốc độ 4 bánh.
  - Visualizer: Icon xe xoay và di chuyển tương ứng theo dữ liệu **Odometry** gửi về.
  - Thanh trạng thái Pin xe và cường độ tín hiệu.
- **Màn hình Diagnostic:** \* Trạng thái 5 mắt dò Line (Đen/Trắng).
  - Khoảng cách vật cản từ cảm biến siêu âm (Progress bar).
- **Màn hình Tuning:** \* Giao diện chỉnh sửa thông số **K_p, K_i, K_d**.
  - Cơ chế: Khi thay đổi, dữ liệu được gửi ngay sang xe và lưu vào **Flash/NVS**.

## 5\. GIAO THỨC TRUYỀN THÔNG (ESP-NOW)

Dữ liệu đóng gói dạng struct:

- **ControlPacket (Gửi đi):** vx, vy, omega, mode, buzzer.
- **TelemetryPacket (Nhận về):** posX, posY, heading, battery, sensors, distance.

## 6\. LOGIC AN TOÀN (FAIL-SAFE)

- **Mất kết nối:** Nếu không nhận được tín hiệu từ xe trong **500ms**, hiển thị cảnh báo **"LOST CONNECTION"** và phát tiếng Buzzer.
- **Hỗ trợ người dùng:** Buzzer phát tín hiệu khi xe báo va chạm hoặc pin yếu.