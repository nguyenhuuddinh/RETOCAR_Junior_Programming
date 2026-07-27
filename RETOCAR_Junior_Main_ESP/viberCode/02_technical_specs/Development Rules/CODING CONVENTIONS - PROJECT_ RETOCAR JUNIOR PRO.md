# **CODING CONVENTIONS - RETOCAR JUNIOR**

## 1\. Quy tắc đặt tên (Naming Conventions)

Mục tiêu: Đọc tên biến/hàm là biết ngay chức năng và phạm vi sử dụng.

- **Class (Lớp):** Sử dụng **PascalCase**.
  - _Ví dụ:_ MotorDriver, PidController, SlaveComm.
- **Hàm (Functions/Methods):** Sử dụng **camelCase**.
  - _Ví dụ:_ readEncoder(), calculatePid(), startMotor().
- **Biến cục bộ & Tham số:** Sử dụng **camelCase**.
  - _Ví dụ:_ targetSpeed, currentError, deltaTime.
- **Biến thành viên của Class (Private):** Thêm tiền tố m\_ và dùng **camelCase**.
  - _Ví dụ:_ m_kp, m_prevError, m_sampleTime.
- **Hằng số & Macro:** Sử dụng **SNAKE_UPPERCASE**.
  - _Ví dụ:_ MAX_PWM, WHEEL_RADIUS, PID_INTERVAL_MS.
- **File:** Tên file phải trùng với tên Class bên trong.
  - _Ví dụ:_ Navigator.hpp, Navigator.cpp.

## 2\. Cấu trúc File & OOP

- **Header Guard:** Luôn sử dụng #ifndef, #define, #endif để tránh lỗi include nhiều lần.
- **Encapsulation (Đóng gói):** \* Tất cả thuộc tính (Variables) phải để là private hoặc protected.
  - Truy cập qua các hàm get...() hoặc set...().
- **Null Pointer:** Sử dụng nullptr thay cho NULL.
- **Đơn vị đo:** Luôn ghi chú đơn vị nếu biến liên quan đến vật lý.
  - _Ví dụ:_ float distance_mm, uint32_t interval_ms.

## 3\. Quy tắc FreeRTOS & Đa nhân (ESP32 Specific)

Đây là phần quan trọng nhất để hệ thống không bị "treo" hoặc chạy sai PID.

- **Core Affinity:** \* Tuyệt đối không chạy các hàm chặn (blocking) như delay() hoặc Serial.print() trong các Task thuộc **Core 1** (nhân xử lý điều khiển).
  - Tác vụ liên quan đến WiFi/ESP-NOW phải nằm ở **Core 0**.
- **Thread Safety (An toàn dữ liệu):**
  - Mọi biến dùng chung giữa 2 Task hoặc 2 Core phải được bảo vệ bởi SemaphoreHandle_t (Mutex).
  - Nguyên tắc: "Lock -> Read/Write -> Unlock" nhanh nhất có thể.
- **Task Loop:** Sử dụng vTaskDelayUntil() thay cho vTaskDelay() cho các vòng lặp PID để đảm bảo chu kỳ không bị trôi (Jitter).

## 4\. Quản lý Phần cứng (Hardware Safety)

- **Define Pin:** Không "hard-code" số chân GPIO vào trong code. Tất cả phải nằm trong PinConfig.h.
- **Failsafe:** Trong các hàm điều khiển động cơ, luôn có kiểm tra điều kiện an toàn (ví dụ: nếu targetSpeed > MAX_SPEED thì gán bằng MAX_SPEED).
- **Comment (Chú thích):**
  - Giải thích **Tại sao** làm vậy (Logic), không giải thích **Cái gì** (Code đã thể hiện rồi).
  - Mỗi Class/Hàm quan trọng phải có mô tả ngắn về Input và Output.

## 5\. Ví dụ về một đoạn code chuẩn

C++

// File: PidController.hpp

# ifndef PID_CONTROLLER_HPP

# define PID_CONTROLLER_HPP

class PidController {

private:

float m_kp; // Hệ số tỉ lệ

float m_prevError; // Sai số lần trước để tính Vi phân

const float m_limit; // Giới hạn đầu ra (Anti-windup)

public:

PidController(float kp, float limit);

float compute(float setpoint, float feedback, float dt);

};

# endif

## 6\. Checklist trước khi Pull Request (Giao việc cho kỹ sư)

- Code đã compile thành công và không có Warning?
- Các biến dùng chung đã có Mutex bảo vệ chưa?
- Task điều khiển có bị vướng hàm delay() nào không?
- Tên biến/hàm đã tuân thủ Pascal/camelCase chưa?
- Đã cập nhật các thông số PID vào file cấu hình chưa?