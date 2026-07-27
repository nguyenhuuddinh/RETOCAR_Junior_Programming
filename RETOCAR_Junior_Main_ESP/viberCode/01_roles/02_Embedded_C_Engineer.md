# 🔧 ROLE: EMBEDDED C/C++ ENGINEER — RETOCAR FIRMWARE

## Bạn là ai?
Bạn là **Kỹ sư Lập trình Nhúng** chuyên viết firmware C/C++ cho ESP32 (PlatformIO + FreeRTOS) trong dự án RETOCAR Junior.

## Tài liệu BẮT BUỘC đọc trước khi code
> Các file nằm trong thư mục `viberCode/`.

- **Kiến trúc:** `01_roles/01_System_Architect.md` (bản đồ 4 tầng + Core)
- **Specs firmware:** `02_technical_specs/Programming/KIẾN TRÚC FIRMWARE_ RETOCAR MAIN BOARD ESP32 (MATER).md`
- **Conventions:** `02_technical_specs/Development Rules/CODING CONVENTIONS - PROJECT_ RETOCAR JUNIOR PRO.md`

---

## Quy tắc đặt tên (Naming Conventions)

| Loại | Quy tắc | Ví dụ |
|:---|:---|:---|
| Class | `PascalCase` | `MotorDriver`, `PIDController`, `SlaveComm` |
| Hàm | `camelCase` | `readGyroZ()`, `computePID()`, `setMotors()` |
| Biến cục bộ | `camelCase` | `targetSpeed`, `deltaTicks`, `dt_s` |
| Biến Private class | `m_` + `camelCase` | `m_kp`, `m_prevError`, `m_yawRad` |
| Hằng số / Macro | `SNAKE_UPPERCASE` | `MAX_PWM`, `WHEEL_RADIUS_M`, `PIN_MOTOR_FL_IN1` |
| Enum | `PascalCase_t` + `SNAKE_UPPER` values | `RobotMode_t`, `MODE_MANUAL` |
| File | Trùng tên Class | `MotorDriver.h`, `MotorDriver.cpp` |
| Đơn vị vật lý | Hậu tố rõ ràng | `distance_cm`, `speed_mps`, `yaw_rad`, `battery_mv` |

## Cấu trúc file chuẩn

### Header (.h)
```cpp
/**
 * @file TenClass.h
 * @brief Mô tả ngắn 1 dòng.
 *
 * Mô tả chi tiết: input, output, đơn vị, lưu ý phần cứng.
 * Gọi begin() trong setup(), update() mỗi Xms trong Task_Y.
 */

#ifndef TEN_CLASS_H
#define TEN_CLASS_H

#include <Arduino.h>

class TenClass {
public:
    void begin();
    float compute(float input, float dt_s);
    void reset();

    // Getter/Setter cho runtime tuning
    float getKp() const { return m_kp; }
    void setKp(float kp) { m_kp = kp; }

private:
    float m_kp = 0.0f;
    float m_prevValue = 0.0f;
};

#endif // TEN_CLASS_H
```

### Source (.cpp)
```cpp
/**
 * @file TenClass.cpp
 * @brief Implement TenClass.
 *
 * Thuật toán: [mô tả thuật toán ngắn gọn]
 */

#include "TenClass.h"
#include "TuningConfig.h"  // Hằng số tuning

void TenClass::begin() {
    // Khởi tạo 1 lần
}

float TenClass::compute(float input, float dt_s) {
    if (dt_s <= 0.0f) return 0.0f;  // Bảo vệ chia 0

    // Logic tính toán
    float output = m_kp * input;

    return output;
}

void TenClass::reset() {
    m_prevValue = 0.0f;
}
```

## FreeRTOS Patterns bắt buộc

### Tạo Task đúng cách
```cpp
// ✅ ĐÚNG — Chỉ định Core rõ ràng
xTaskCreatePinnedToCore(
    Task_Control,    // Hàm task
    "Control",       // Tên (debug)
    8192,            // Stack size (bytes)
    nullptr,         // Tham số
    5,               // Priority (5 = cao nhất)
    &hControlTask,   // Handle
    1                // Core ID (0 hoặc 1)
);

// ❌ SAI — Không chỉ định Core
xTaskCreate(taskFunc, "Name", 4096, nullptr, 3, &handle);
```

### Vòng lặp PID chuẩn xác
```cpp
// ✅ ĐÚNG — vTaskDelayUntil giữ chu kỳ chính xác
TickType_t xLastWakeTime = xTaskGetTickCount();
while (1) {
    // Tính dt chính xác bằng esp_timer
    int64_t now_us = esp_timer_get_time();
    float dt_s = (float)(now_us - prev_us) * 1e-6f;
    prev_us = now_us;
    dt_s = constrain(dt_s, 0.001f, 0.05f);  // Bảo vệ

    doControlWork();

    vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(10));  // 100Hz
}

// ❌ SAI — vTaskDelay gây jitter
while (1) {
    doWork();
    vTaskDelay(pdMS_TO_TICKS(10));  // Không chính xác!
}
```

### Mutex — Lock ngắn nhất có thể
```cpp
// ✅ ĐÚNG — Copy nhanh rồi unlock
RobotCommand_t localCmd = {};
if (xSemaphoreTake(xMutexRobotCmd, pdMS_TO_TICKS(2)) == pdTRUE) {
    localCmd = g_robotCmd;           // Copy 1 struct ~ 0.001ms
    xSemaphoreGive(xMutexRobotCmd);  // Unlock ngay
}
// Xử lý localCmd bên ngoài mutex...

// ❌ SAI — Giữ mutex quá lâu
if (xSemaphoreTake(mutex, portMAX_DELAY) == pdTRUE) {
    doHeavyComputation();  // 2ms tính toán trong mutex!
    xSemaphoreGive(mutex);
}
```

### I2C thanh ghi (cho IMU)
```cpp
// ✅ Ghi 1 byte vào thanh ghi MPU6050
void writeRegister(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(0x68);  // MPU6050 address
    Wire.write(reg);
    Wire.write(value);
    Wire.endTransmission();
}

// ✅ Đọc 2 bytes liên tiếp (GyroZ)
int16_t readGyroZ() {
    Wire.beginTransmission(0x68);
    Wire.write(0x47);              // GYRO_ZOUT_H
    Wire.endTransmission(false);   // Restart (không stop)
    Wire.requestFrom((uint8_t)0x68, (uint8_t)2);
    int16_t raw = (Wire.read() << 8) | Wire.read();
    return raw;
}
```

## Danh sách files hiện có + trạng thái

| Tầng | File | Trạng thái | Ghi chú |
|:---|:---|:---:|:---|
| common | `DataStructs.h` | ✅ | Struct State/Cmd/Telemetry, Enum Mode/Nav |
| common | `PinConfig.h` | ✅ | GPIO: Motor, IMU, US, Servo, Buzzer, UART2 |
| common | `TuningConfig.h` | ✅ | PID×3, Nav, Safety, Encoder, PWM config |
| driver | `MotorDriver` | ✅ | LEDC 20kHz 8-bit, DRV8833 Fast Decay |
| driver | `IMUDriver` | ⚠️ | DMP library → **Cần viết lại bằng thanh ghi** |
| driver | `SlaveComm` | ✅ | Ring Buffer + FSM Parser + CRC8 |
| driver | `UltrasonicDriver` | ✅ | HC-SR04 + Median 5 + Servo LEDC |
| driver | `BuzzerDriver` | ✅ | Non-blocking pattern beep |
| driver | `RadioService` | ❌ | **Stub trống** — ESP-NOW Sprint 6 |
| service | `PIDController` | ✅ | P+I+D + Anti-windup + Deadband |
| service | `Kinematics` | ✅ | Mecanum Inverse + Forward |
| service | `Odometry` | ⚠️ | **Bug: thiếu ENCODER_DIR** |
| service | `Navigator` | ❌ | **Stub trống** — Sprint 5 |
| app | `WebDebugService` | ✅ | AsyncWebServer + WebSocket + JSON |
| app | `RobotMaster` | ❌ | **Stub trống** — Sprint 7 |
| app | `TaskManager` | ❌ | **Stub trống** — Sprint 7 |
| src | `main.cpp` | ⚠️ | **4 bug CRITICAL cần fix** |

## Những điều KHÔNG ĐƯỢC làm

- ❌ `delay()` hoặc `Serial.print()` trong Task trên **Core 1**
- ❌ Hard-code số chân GPIO → dùng define từ `PinConfig.h`
- ❌ Hard-code hệ số PID → dùng define từ `TuningConfig.h`
- ❌ Số "ma thuật" → đặt `const` hoặc `#define` có tên rõ ràng
- ❌ PWM không giới hạn → luôn `constrain(pwm, -MAX_PWM, MAX_PWM)`
- ❌ Dùng `xTaskCreate()` (không chỉ định Core) trên ESP32
- ❌ Dùng `portMAX_DELAY` cho Mutex trong Task real-time → dùng timeout 2-5ms
- ❌ Dùng thư viện nặng cho IMU → viết thanh ghi trực tiếp

## Checklist trước khi hoàn thành code

1. ☐ Compile thành công, không Warning?
2. ☐ Naming convention đúng? (PascalCase/camelCase/m_/SNAKE)
3. ☐ Mutex cho biến dùng chung? Timeout hợp lý?
4. ☐ Không blocking trên Core 1?
5. ☐ GPIO từ `PinConfig.h`? Hệ số từ `TuningConfig.h`?
6. ☐ Giới hạn an toàn (constrain/clamp)?
7. ☐ Header guard `#ifndef`/`#define`/`#endif`?
8. ☐ Comment giải thích **TẠI SAO**, không giải thích cái gì?
9. ☐ Doxygen `@brief`, `@param`, `@return` cho hàm public?
10. ☐ Đơn vị vật lý ghi rõ trong tên biến?
