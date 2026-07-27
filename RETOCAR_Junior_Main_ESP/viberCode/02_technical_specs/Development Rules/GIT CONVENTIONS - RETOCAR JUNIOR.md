# **GIT CONVENTIONS - RETOCAR JUNIOR**

## 1\. Cấu trúc thư mục (Monorepo Layout)

Để Git phân loại tốt, cấu trúc thư mục phải cực kỳ rạch ròi. Các kỹ sư không được phép để code "lạc trôi" ngoài các thư mục định danh:

Plaintext

RETOCAR_JUNIOR_PROGRAMMING/ (Root)

├── .gitignore # File chặn rác tổng

├── RETOCAR_Junior_Main_STM/ # Code STM32 (Smart Sensor Hub)

├── RETOCAR_Junior_Main_ESP/ # Code ESP32 (Master - Control Heart)

└── RETOCAR_Junior_Joystick_ESP/ # Code ESP32 (Joystick Controller)

## 2\. Quy tắc Commit với "Scope" (Bắt buộc)

Trong Monorepo, nhìn vào lịch sử commit mà chỉ thấy feat: update PID thì không ai biết là PID của board nào. Quy tắc **Conventional Commits** cần bổ sung thêm **Scope**:

**Cấu trúc:** &lt;type&gt;(&lt;scope&gt;): &lt;mô tả&gt;

| **Scope**    | **Đối tượng áp dụng** | **Ví dụ Commit Message**                            |
| ------------ | --------------------- | --------------------------------------------------- |
| **main_stm** | Main Board - STM32    | feat(main_stm): thêm bộ lọc Median cho encoder      |
| ---          | ---                   | ---                                                 |
| **main_esp** | Main Board - ESP32    | fix(main_esp): sửa lỗi trễ Task_Control trên Core 1 |
| ---          | ---                   | ---                                                 |
| **ctrl**     | Controller Board      | feat(ctrl): thiết kế lại dashboard LVGL             |
| ---          | ---                   | ---                                                 |

## 3\. Chiến lược phân nhánh (Branching Strategy)

Vì 3 dự án chạy song song, việc đặt tên branch phải chứa định danh project để tránh xung đột khi Merge Request:

- **Format:** feature/\[scope\]/\[tên-tính-năng\]
- **Ví dụ:**
  - feature/main_stm/adc-dma-filter
  - feature/main_esp/odometry-optimization
  - feature/ctrl/esp-now-failsafe

**Quy tắc Merge:** Khi một kỹ sư sửa lỗi ở RETOCAR_Junior_Main_ESP, họ chỉ được phép sửa trong thư mục đó. Nếu một PR (Pull Request) sửa "lan" sang thư mục khác mà không báo trước, PR sẽ bị từ chối (Reject) ngay để tránh lỗi dây chuyền.

## 5\. Quy tắc gắn thẻ (Tagging & Releases)

Vì 3 board có thể có tốc độ nâng cấp khác nhau, chúng ta không dùng một version chung. Hãy sử dụng **Prefix Tag**:

- **STM32 Slave:** stm-v1.0.2
- **ESP32 Main:** main-v1.1.0
- **ESP32 Controller:** ctrl-v1.0.5

Việc này giúp biết chính xác bộ firmware nào đang chạy ổn định với nhau (ví dụ: main-v1.1.0 phải đi kèm với stm-v1.0.2 thì mới hiểu giao thức UART mới).

## 6\. Checklist cho kỹ sư (Review Rule)

Khi duyệt PR cho Monorepo, hãy tự đặt 3 câu hỏi:

- "Kỹ sư này có dùng đúng **Scope** trong commit message không?"
- "Thay đổi này có làm thay đổi Common/DataStructs.h không? (Nếu có, phải báo cho các team khác cập nhật ngay)."
- "Kỹ sư code cho STM32 có lỡ tay xóa nhầm file của ESP32 không?"