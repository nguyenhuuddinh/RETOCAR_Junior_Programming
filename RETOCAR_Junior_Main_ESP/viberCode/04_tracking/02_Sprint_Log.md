# 📝 SPRINT LOG — Nhật Ký Phát Triển

> Ghi lại mỗi session coding: đã xong gì, vướng gì, session tiếp làm gì.

---

## Sprint 1-3: Foundation + Sensors + Algorithms ✅

**Trạng thái:** Hoàn thành.

**Tóm tắt:**
- PlatformIO + FreeRTOS 4 Tasks Dual-Core
- 5 Drivers: Motor, IMU(DMP), Ultrasonic, Buzzer, SlaveComm
- 3 Services: PID, Kinematics, Odometry
- 1 App: WebDebugService (WiFi AP + WebSocket)

---

## Sprint 4: Fix Nền Tảng 🔄

### Session 01/07/2026 — Task 4.1 → 4.6

**Đã xong:**
- [x] 4.1 Fix Encoder Direction — nhân `ENCODER_DIR[4]` vào deltaTicks (Odometry.cpp)
- [x] 4.2 Viết lại IMUDriver bằng thanh ghi (IMUDriver.h/.cpp — bỏ hoàn toàn DMP library)
  - [x] 4.2.1 Config 5 thanh ghi MPU6050 (PWR, SMPLRT, DLPF, GYRO_CONFIG)
  - [x] 4.2.2 Calibrate GyroZ bias (200 mẫu / 2 giây)
  - [x] 4.2.3 Đọc GyroZ raw → tích phân Euler → yaw_rad
  - [x] 4.2.4 Complementary Filter (α=0.98 GyroZ + 0.02 Encoder omega)
  - [x] 4.2.5 ZUPT (gyro < 0.5°/s AND actualSpeed < 0.005 m/s → không tích phân)
- [x] 4.3 Fix IMU Timing — readYaw() gọi TRƯỚC odometry.update() (main.cpp)
- [x] 4.4 Xóa Serial.printf khỏi Core 1 — debug qua g_robotState.debug* fields
- [x] 4.5 Bật PID Velocity Loop — flag USE_PID_VELOCITY, deadband tách khỏi PID class
- [x] 4.6 Flag UART Safety — USE_UART_SAFETY (default OFF)
- [x] 4.7 Compile OK — 0 errors, 0 project warnings

**Files đã sửa (10 files):**
| File | Thay đổi |
|:---|:---|
| `lib/common/TuningConfig.h` | +32 dòng: IMU reg config, Comp Filter, ZUPT, Deadband, Sprint flags |
| `lib/common/DataStructs.h` | +6 dòng: debug fields (debugPwm, debugTargetSpeed, debugGyroZ_dps, debugControlCycle_us) |
| `lib/driver/IMUDriver.h` | **Viết lại**: Bỏ DMP, chỉ I2C register, +setEncoderOmega, +setZuptActive |
| `lib/driver/IMUDriver.cpp` | **Viết lại**: 5 thanh ghi, calibrate, Comp Filter, ZUPT, I2C helpers |
| `lib/service/Odometry.h` | +getOmegaBody() getter, +m_omegaBody member |
| `lib/service/Odometry.cpp` | +ENCODER_DIR[4] array, +m_omegaBody storage |
| `lib/service/PIDController.cpp` | Xóa deadband, fix integral anti-windup (Ki-scaled) |
| `src/main.cpp` | **Viết lại**: Fix timing, PID loop, debug D1-D5, ZUPT, Comp Filter |
| `platformio.ini` | Xóa `electroniccats/MPU6050@^1.3.0` |
| viberCode tracking | Cập nhật checklist + log |

**Build result:**
```
RAM:   13.7% (44,732 / 327,680 bytes)
Flash: 65.7% (861,513 / 1,310,720 bytes)
0 errors, 0 project warnings
```

**Vướng:**
- Chưa test thực tế trên board (cần flash + kết nối STM32 + Motor)
- PID Kp/Ki/Kd chưa tuning (đang dùng default Kp=40, Ki=0.5, Kd=0.01)

**Session tiếp:**
- Flash lên board → test debug log D1-D5
- Tuning PID velocity (Kp → Ki → Kd)
- Test IMU: xoay 360° kiểm tra yaw

---

## Sprint 5: Navigation + Auto Modes 🚀

### Session 09/07/2026 — Task 5.1 (Navigator GoTo XY)

**Đã xong:**
- [x] 5.1.1 Thiết kế `Navigator.h` FSM (IDLE, ROTATE, DRIVE, ARRIVED) chuẩn Service Layer.
- [x] 5.1.2 Code `Navigator.cpp` (Rotate-Then-Drive, Continuous Steering, Slew Rate).
- [x] 5.1.3 Thêm hằng số vào `TuningConfig.h` (`NAV_HEADING_LOCK_DIST_M`, `MAX_NAV_OMEGA`).
- [x] 5.1.4 Thêm debug fields vào `DataStructs.h` (State, Dist, HeadingErr, Vx).
- [x] 5.1.5 Tích hợp Navigator vào `main.cpp` (B5 Mode Decision).
- [x] 5.1.6 Fix lỗi macro collision `MAX_NAV_OMEGA`.
- [x] 5.1.7 Compile thành công 100% (PlatformIO).

**Files đã sửa (5 files):**
| File | Thay đổi |
|:---|:---|
| `lib/service/Navigator.h` | **Tạo mới**: Class Navigator, NavState_t |
| `lib/service/Navigator.cpp` | **Tạo mới**: FSM logic, Slew rate, atan2 protection |
| `lib/common/TuningConfig.h` | +`NAV_HEADING_LOCK_DIST_M`, +`MAX_NAV_OMEGA` |
| `lib/common/DataStructs.h` | +debugNavState, +debugNavDist_m, +debugNavHeadingErr_deg, +debugNavVx_mps |
| `src/main.cpp` | Gọi `navigator.compute()` trong `MODE_AUTO_POSE`, log `D6-NAV` |

**Build result:**
```
RAM:   13.7% (44,832 / 327,680 bytes)
Flash: 65.9% (864,405 / 1,310,720 bytes)
0 errors, 0 project warnings
```

**Phiên tiếp theo (Next Steps):**
- Thêm UI nhập tọa độ (Target X, Target Y) trên trang HTML của `WebDebugService`.
- Chạy thử xe với tọa độ mẫu.

### Session 15/07/2026 — Task 5.1.8 (Navigator & IMU Fixes)

**Đã xong:**
- [x] Fix lỗi "dựt dựt qua lại" khi về (0,0): Bỏ đoạn đảo dấu `targetOmega = -targetOmega` bị sai quy ước ở `main.cpp`.
- [x] Thêm phát hiện Overshoot (Distance Increasing) ở `Navigator.cpp` để xe dừng dứt khoát, không "hunting" khi lố vạch.
- [x] Tăng thông số chạy bốc hơn ở `TuningConfig.h`: `MAX_NAV_SPEED = 0.7f`, `MIN_NAV_SPEED = 0.25f`, `MAX_ACCEL_STEP = 0.05f`, `MOTOR_MIN_PWM = 180`.
- [x] Tăng `NAV_HEADING_LOCK_DIST_M` lên `0.15f` để tránh lỗi điểm kỳ dị atan2 khi gần đích.
- [x] Viết lại hàm `IMUDriver::calibrate()` (thêm pha Warmup 50 mẫu, lọc outlier ±2σ) để sửa triệt để lỗi Yaw drift khi vừa bật máy.
- [x] Thêm logic đếm và bỏ qua (suppress log) lỗi I2C ở `readGyroZRaw()` để tránh spam Serial.

**Files đã sửa:**
| File | Thay đổi |
|:---|:---|
| `src/main.cpp` | Xóa `targetOmega = -targetOmega;` |
| `lib/service/Navigator.h/.cpp` | Thêm biến theo dõi `m_prevDist_m`, `m_distIncCount`. Logic ép về `ARRIVED` khi khoảng cách tăng. |
| `lib/common/TuningConfig.h` | Điều chỉnh hàng loạt thông số vận hành (vận tốc, PWM tối thiểu, Heading Lock). |
| `lib/driver/IMUDriver.cpp` | Sửa `calibrate()` (3 pha) và `readGyroZRaw()` (chặn spam lỗi 100 lần mới log). |

---

## Sprint 6: ESP-NOW + Joystick ⬜

(Sẽ ghi khi bắt đầu Sprint 6)

---

## Sprint 7: Production Polish ⬜

(Sẽ ghi khi bắt đầu Sprint 7)
