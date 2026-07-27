# **KIẾN TRÚC FIRMWARE: RETOCAR JOYSTICK CONTROLLER**

## 1\. PHÂN TẦNG PHẦN MỀM (MODULAR STACK)

Hệ thống được tổ chức thành 3 lớp riêng biệt để đảm bảo tính dễ bảo trì và khả năng mở rộng:

- **Lớp Ứng dụng (Application Layer):** Quản lý logic điều hướng xe, máy trạng thái giao diện (UI State Machine) và xử lý dữ liệu người dùng.
- **Lớp Dịch vụ (Service Layer):** Xử lý truyền thông **ESP-NOW**, quản lý bộ nhớ **NVS (Flash)** để lưu trữ các hệ số K_p, K_i, K_d.
- **Lớp Driver (HAL Layer):** Điều khiển trực tiếp phần cứng gồm **LovyanGFX** (TFT), **ADC1** (Joystick), và **GPIO** (Button/Buzzer).

## 2\. QUẢN LÝ ĐA TÁC VỤ TRÊN DUAL-CORE (FREERTOS)

Việc chuyển sang ESP32-WROOM cho phép chúng ta phân bổ công việc lên 2 nhân để triệt tiêu tình trạng giật lag màn hình khi đang truyền nhận dữ liệu:

| **Tác vụ (Task)** | **Nhân (Core)** | **Chu kỳ** | **Ưu tiên** | **Vai trò chính**                                          |
| ----------------- | --------------- | ---------- | ----------- | ---------------------------------------------------------- |
| **Task_Input**    | **Core 1**      | 20ms       | 5           | Đọc ADC Joystick, tính toán Dead-zone và hàm mũ Expo.      |
| ---               | ---             | ---        | ---         | ---                                                        |
| **Task_Radio**    | **Core 0**      | 30ms       | 4           | Quản lý ESP-NOW. Gửi lệnh điều khiển và kiểm tra Failsafe. |
| ---               | ---             | ---        | ---         | ---                                                        |
| **Task_LVGL**     | **Core 0**      | 5ms        | 3           | Thực thi lv_timer_handler(). Duy trì đồ họa mượt mà.       |
| ---               | ---             | ---        | ---         | ---                                                        |
| **Task_UI_Sync**  | **Core 0**      | 100ms      | 2           | Cập nhật Telemetry từ xe lên Dashboard (Pin, Tọa độ, IMU). |
| ---               | ---             | ---        | ---         | ---                                                        |

## 3\. XỬ LÝ NHẬP LIỆU & ĐIỀU KHIỂN CHUYÊN SÂU

Để hỗ trợ việc điều khiển xe Mecanum tinh tế, lớp Driver Input được lập trình các thuật toán bổ trợ:

- **ADC1 Priority:** Chỉ sử dụng bộ **ADC1** (VP, VN, D34, D35) để không bị ngắt quãng khi bật WiFi/ESP-NOW.
- **Dead-zone (5%):** Loại bỏ nhiễu tại điểm tâm của Joystick, ngăn xe tự trôi khi không chạm vào cần gạt.
- **Exponential Mapping:** Áp dụng hàm bậc 3 cho vận tốc xoay \$\\omega\$. Điều này giúp học viên có thể xoay xe cực chậm để căn chỉnh tọa độ hoặc xoay cực nhanh khi cần né vật cản.

## 4\. QUẢN LÝ DỮ LIỆU & ĐỒNG BỘ (DATA SYNC)

Do dữ liệu được ghi ở Core 1 nhưng lại được gửi đi và hiển thị ở Core 0, hệ thống sử dụng các cơ chế an toàn:

- **Mutex (Semaphore):** Bảo vệ biến currentControl. Khi Core 1 đang ghi dữ liệu vận tốc mới, Core 0 (Radio) phải đợi để tránh gửi đi các gói tin bị lỗi dữ liệu.
- **Queue:** Sử dụng hàng đợi để nhận dữ liệu Telemetry từ xe về, đảm bảo không mất thông tin cảm biến khi màn hình đang bận xử lý đồ họa.

## 5\. MÁY TRẠNG THÁI GIAO DIỆN (UI STATE MACHINE)

Sử dụng **LVGL** để quản lý 4 trạng thái màn hình chính:

- **BOOT:** Kiểm tra kết nối với xe. Nếu không thấy xe, hiển thị thông báo lỗi ngay lập tức.
- **DASHBOARD:** Màn hình hoạt động chính với la bàn số, đồ thị vận tốc và tọa độ \$(x, y)\$ thực tế.
- **TUNING:** Menu điều chỉnh hệ số PID. Dữ liệu thay đổi sẽ được gửi gói tin **Configuration** sang xe để lưu vào Flash.
- **WARNING:** Cửa sổ Pop-up ưu tiên cao nhất, tự động hiện đè lên khi khoảng cách siêu âm báo vật cản \$&lt; 10cm\$ hoặc mất kết nối \$&gt; 500ms\$.

## 6\. CÁC CƠ CHẾ AN TOÀN (LOGIC FAILSAFE)

- **Watchdog Telemetry:** Nếu sau 1 giây không nhận được gói tin phản hồi từ xe, toàn bộ UI sẽ chuyển sang màu đỏ và phát tín hiệu Buzzer liên tục.
- **DMA for SPI:** Cấu hình **LovyanGFX** sử dụng bộ đệm DMA để đẩy dữ liệu lên màn hình, giải phóng CPU cho các tác vụ tính toán vận tốc ở Core 1.