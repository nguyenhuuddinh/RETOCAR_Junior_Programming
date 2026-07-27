# 📊 PROJECT ROADMAP — Checklist Tiến Độ

> Tick `[x]` khi hoàn thành. `[/]` đang làm dở. `[ ]` chưa bắt đầu.

---

## Sprint 1: Foundation ✅
- [x] 1.1 PlatformIO project setup
- [x] 1.2 DataStructs.h (State/Cmd/Telemetry structs)
- [x] 1.3 PinConfig.h (GPIO mapping)
- [x] 1.4 TuningConfig.h (PID/Nav/Safety constants)
- [x] 1.5 MotorDriver (LEDC 20kHz DRV8833)
- [x] 1.6 SlaveComm (UART2 CRC8 Ring Buffer FSM)
- [x] 1.7 FreeRTOS 4 Tasks Dual-Core

## Sprint 2: Sensors ✅
- [x] 2.1 IMUDriver (MPU6050 DMP Yaw)
- [x] 2.2 UltrasonicDriver (HC-SR04 Median Filter + Servo)
- [x] 2.3 BuzzerDriver (Non-blocking pattern)
- [x] 2.4 Test nhận Encoder từ STM32

## Sprint 3: Algorithms + WebDebug ✅
- [x] 3.1 PIDController (P+I+D Anti-windup Deadband)
- [x] 3.2 Kinematics (Mecanum Inverse + Forward)
- [x] 3.3 Odometry (Encoder + Yaw → X, Y, θ)
- [x] 3.4 WebDebugService (WiFi AP + WebSocket + JSON)

## Sprint 4: Fix Nền Tảng 🔄
- [x] 4.1 Fix Encoder Direction (Odometry.cpp × ENCODER_DIR)
- [x] 4.2 Viết lại IMUDriver bằng thanh ghi (bỏ DMP library)
  - [x] 4.2.1 Thanh ghi khởi tạo MPU6050
  - [x] 4.2.2 Calibrate GyroZ bias
  - [x] 4.2.3 Đọc GyroZ + tích phân Yaw
  - [x] 4.2.4 Complementary Filter (GyroZ + Encoder omega)
  - [x] 4.2.5 ZUPT (Zero-Velocity Update)
- [x] 4.3 Fix IMU Timing (readYaw TRƯỚC odometry.update)
- [x] 4.4 Xóa Serial.printf khỏi Core 1
- [x] 4.5 Bật PID Velocity Loop (thay Direct PWM)
  - [x] 4.5.1 Tách Deadband khỏi PID class
  - [x] 4.5.2 PID Tuning config sẵn sàng
- [x] 4.6 Flag UART Safety Watchdog (USE_UART_SAFETY)
- [x] 4.7 Compile + Debug test

## Sprint 5: Navigation + Auto Modes 🔄
- [x] 5.1 Navigator: GoTo XY (Rotate-Then-Go FSM)
- [ ] 5.2 Navigator: Crab Walk Mode (Tạm hoãn)
- [x] 5.3 LineFollower: PID dò line 5 mắt (Weighted Average)
- [ ] 5.4 Tích hợp Ultrasonic obstacle avoidance + Navigator (Tạm hoãn)

## Sprint 6: ESP-NOW + Joystick ✅
- [x] 6.1 RadioService: ESP-NOW init + callbacks
- [x] 6.2 Unified Data Format (ControlPacket / TelemetryPacket)
- [x] 6.3 Chuyển đổi USE_WEB_DEBUG flag
- [x] 6.4 RF Timeout + Failsafe

## Sprint 7: Production Polish ✅
- [x] 7.1 RobotMaster: State Machine (Manual/AutoLine/AutoPose/Emergency)
- [x] 7.2 TaskManager: Tách task creation từ main.cpp
- [x] 7.3 NVS: Lưu PID/Nav params vào Flash
- [x] 7.4 Battery Monitor + Low Voltage Warning
- [ ] 7.5 Full System Test (Acceptance Criteria)

---

## Acceptance Criteria (Cuối cùng)
- [ ] AC1: Joystick → Motor < 50ms
- [ ] AC2: Emergency phanh < 50ms
- [ ] AC3: Đi thẳng 2m, lệch < 3cm
- [ ] AC4: Xoay 360°, sai < 3°
- [ ] AC5: GoTo XY 1m, sai < 3cm
- [ ] AC6: Dò line hình 8 không mất line
- [ ] AC7: Mất RF → dừng trong 500ms
- [ ] AC8: Pin < 6.4V → cảnh báo
- [ ] AC9: Chạy liên tục > 30 phút không crash
