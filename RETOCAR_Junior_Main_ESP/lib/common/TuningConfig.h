/**
 * @file TuningConfig.h
 * @brief Tập trung mọi biến cần cân chỉnh cho xe RETOCAR Junior.
 *
 * Tất cả hệ số PID, tốc độ, ngưỡng an toàn, thông số cơ khí
 * đều nằm ở đây. Có thể chỉnh live từ Web Debug hoặc NVS.
 */

#ifndef TUNING_CONFIG_H
#define TUNING_CONFIG_H

#include <math.h>

// ═══════════════════════════════════════════════════════════════
//  THÔNG SỐ CƠ KHÍ XE (Vehicle Mechanical Parameters)
// ═══════════════════════════════════════════════════════════════

#define WHEEL_RADIUS_M      0.03f    // Bán kính bánh xe (mét)
#define L_X                 0.055f   // Tâm xe → trục dọc (mét)
#define L_Y                 0.055f   // Tâm xe → trục ngang (mét)
#define L_SUM               (L_X + L_Y)  // = 0.11m, cho Kinematics

// ═══════════════════════════════════════════════════════════════
//  ENCODER (Thông số bộ mã hóa xung)
// ═══════════════════════════════════════════════════════════════

#define ENCODER_PPR         11       // Xung / vòng motor (trước hộp số)
#define GEAR_RATIO          48.0f    // Tỉ số truyền (48:1)
#define ENCODER_MODE_X4     4        // STM32 x4 quadrature

// Hằng số compile-time — không tốn CPU runtime
#define TICKS_PER_REV       (ENCODER_PPR * ENCODER_MODE_X4 * (int)GEAR_RATIO)
                                     // = 2112 ticks/vòng bánh
#define WHEEL_CIRCUMFERENCE_M (2.0f * M_PI * WHEEL_RADIUS_M)
                                     // = 0.18850 m
#define METERS_PER_TICK     (WHEEL_CIRCUMFERENCE_M / (float)TICKS_PER_REV)
                                     // ≈ 0.0000893 m/tick

// ═══════════════════════════════════════════════════════════════
//  PWM & MOTOR (Điều khiển động cơ)
// ═══════════════════════════════════════════════════════════════
// Motor & Servo
#define PWM_FREQUENCY       20000    // Tần số PWM (Hz) — 20kHz tránh rè (Slow Decay mode)
#define PWM_RESOLUTION      8        // 8-bit → giá trị 0–255
#define MAX_PWM             255      // Giá trị PWM tối đa

// Hướng lắp motor — chỉnh {1,-1} nếu lắp sai chiều
// Thứ tự: FL, FR, RL, RR
#define MOTOR_DIR_FL       1
#define MOTOR_DIR_FR       1
#define MOTOR_DIR_RL       1
#define MOTOR_DIR_RR       1

// Hướng đọc Encoder — chỉnh {1,-1} nếu bánh quay tới nhưng xung bị âm
#define ENCODER_DIR_FL     1
#define ENCODER_DIR_FR    -1
#define ENCODER_DIR_RL    -1
#define ENCODER_DIR_RR     1

// Bộ lọc EMA cho vận tốc encoder — san phẳng nhiễu lượng tử hóa ở tốc độ thấp
// α = 0.4: phản ứng nhanh trong 2-3 cycle, giữ ổn định ở low speed
#define SPEED_EMA_ALPHA     0.4f

// ═══════════════════════════════════════════════════════════════
//  PID VELOCITY — 4 bánh (giữ tốc độ từng bánh)
// ═══════════════════════════════════════════════════════════════

#define VEL_PID_KP          30.0f    // 30×0.2=6.0 > deadband(5.0). Rate limiter ngăn oscillation thay vì hạ Kp
#define VEL_PID_KI          0.0f     // Tích phân (chỉnh sau khi ổn định P+D)
#define VEL_PID_KD          0.0f     // Derivative damping — dập dao động khi ACT overshoot
#define MOTOR_MIN_PWM       165  // PWM tối thiểu để motor quay (20kHz, đo thực tế=160 +15 margin cho xe chạy khỏe)
#define VEL_PID_OUT_MIN    -255.0f   
#define VEL_PID_OUT_MAX     255.0f   

// ═══════════════════════════════════════════════════════════════
//  PID HEADING — giữ/chỉnh hướng xe (Auto Pose)
// ═══════════════════════════════════════════════════════════════

#define HEADING_PID_KP       40.0f     // Độ nhạy xoay
#define HEADING_PID_KI      0.0f     // Thường = 0 (tránh tích lũy)
#define HEADING_PID_KD      0.0f     // Giảm oscillate khi xoay

// ═══════════════════════════════════════════════════════════════
//  PID LINE FOLLOWING — dò line (Auto Line)
// ═══════════════════════════════════════════════════════════════

#define LINE_PID_KP              30.0f   // Độ nhạy bẻ lái
#define LINE_PID_KI              0.0f    // Bù sai số tĩnh
#define LINE_PID_KD              0.0f   // Giảm giật khi cua
#define LINE_BASE_SPEED          0.15f   // Tốc độ tiến cơ sở khi dò line (m/s)
#define LINE_SPEED_REDUCE_RATIO  0.5f    // Giảm tối đa 50% khi cua gắt (0.0–1.0)
#define MAX_LINE_ERROR           2.0f    // Sai số tối đa từ Weighted Average

// Line Follower PWM Direct configs
#define LINE_TURN_PWM_MAX       150.0f   // PWM bù trừ tối đa khi bẻ lái
#define LINE_BASE_PWM           175.0f   // PWM tịnh tiến cơ sở
#define LINE_TURN_ASYMMETRY     25.0f    // Chênh lệch PWM khi lùi bánh để ôm cua gắt

// ═══════════════════════════════════════════════════════════════
//  NAVIGATION — Auto Pose (2 chế độ)
// ═══════════════════════════════════════════════════════════════

#define DECEL_ZONE_M        0.3f     // Bắt đầu giảm tốc cách đích (mét)
#define DEADBAND_M          0.06f    //rong phạm vi này = đã tới (mét)
#define MAX_NAV_SPEED       0.5f    // Tốc độ tối đa navigation (m/s)
#define MIN_NAV_SPEED       0.2f     // Tốc độ tối thiểu — đủ để bánh quay (m/s)
#define MAX_ACCEL_STEP      0.02f    // Bước tăng tốc mỗi 10ms (m/s) — Slew Rate
#define HEADING_TOLERANCE   10.0f  //Sai số heading chấp nhận (độ °)
#define NAV_HEADING_LOCK_DIST_M  0.15f   //Khóa heading khi cách đích < 8cm (chống lắc đầu do atan2 singularity)
#define MAX_NAV_OMEGA       2.0f     // Omega tối đa khi xoay/bẻ lái navigation (rad/s ≈ 115°/s)

// ═══════════════════════════════════════════════════════════════
//  EXPONENTIAL MAPPING — Joystick Manual Mode
// ═══════════════════════════════════════════════════════════════

#define EXPO_FACTOR         3.0f     // Bậc hàm mũ — gạt nhẹ chậm, gạt mạnh nhanh
#define JOYSTICK_DEADZONE   0.05f    // Vùng chết 5% quanh tâm (0.0–1.0)

// ═══════════════════════════════════════════════════════════════
//  AN TOÀN (Safety Thresholds)
// ═══════════════════════════════════════════════════════════════

#define US_EMERGENCY_CM     10.0f    // < 10cm → Phanh gấp tức thì (cm)
#define US_STOP_CM          15.0f    // < 15cm → Dừng, quét servo (cm)
#define US_SLOW_CM          25.0f    // < 25cm → Giảm tốc tỉ lệ (cm)
#define UART_TIMEOUT_MS     100      // Mất UART > 100ms → tắt motor (ms)
#define RF_TIMEOUT_MS       500      // Mất RF > 500ms → tắt motor (ms)
#define UART_RECONNECT_CNT  3        // 3 gói CRC OK liên tiếp → resume
#define LOW_BAT_MV          6400     // Pin < 6.4V → cảnh báo (mV, pin 2S)
#define WDT_TIMEOUT_MS      100      // Task_Control watchdog timeout (ms)

// ═══════════════════════════════════════════════════════════════
//  SERVO (Quay Ultrasonic)
// ═══════════════════════════════════════════════════════════════

#define SERVO_CENTER_DEG    90       // Chính giữa (độ)
#define SERVO_LEFT_DEG      0        // Quét hết trái (độ)
#define SERVO_RIGHT_DEG     180      // Quét hết phải (độ)
#define SERVO_SCAN_DELAY_MS 200      // Chờ servo xoay xong (ms)

// ═══════════════════════════════════════════════════════════════
//  CONTROL LOOP & DEBUG
// ═══════════════════════════════════════════════════════════════

#define CONTROL_PERIOD_MS   10       // Chu kỳ Task_Control (ms)

#define USE_WEB_DEBUG       0        // 1 = Web Debug, 0 = ESP-NOW
#define ESP_NOW_CHANNEL     1        // Kênh WiFi cho ESP-NOW

// ═══════════════════════════════════════════════════════════════
//  IMU — MPU6050 Register-Level Config (Sprint 4)
// ═══════════════════════════════════════════════════════════════

#define IMU_SAMPLE_RATE_DIV     9        // Sample Rate = 1000/(1+9) = 100Hz
#define IMU_DLPF_MODE           3        // DLPF BW=44Hz (lọc nhiễu motor 20kHz)
#define IMU_GYRO_FS             1        // FS_SEL=1 → ±500°/s
#define IMU_GYRO_SENSITIVITY    65.5f    // LSB/(°/s) tại ±500°/s
#define IMU_CALIBRATION_SAMPLES 200      // Số mẫu calibrate bias (~2 giây)

// Complementary Filter (GyroZ + Encoder Omega)
#define COMP_FILTER_ALPHA       0.98f    // Tin GyroZ 98%, Encoder 2%

// ZUPT (Zero-Velocity Update) — Chống drift khi đứng yên
#define ZUPT_GYRO_THRESHOLD     0.5f     // °/s — dưới ngưỡng này coi là đứng yên
#define ZUPT_SPEED_THRESHOLD    0.005f   // m/s — actual speed < ngưỡng = đứng yên

// ═══════════════════════════════════════════════════════════════
//  DEADBAND — Tách khỏi PID class (Sprint 4)
// ═══════════════════════════════════════════════════════════════

#define PID_DEADBAND_THRESHOLD  1.0f     // PID output < 1 → motor đứng yên (hạ từ 5→1, tránh limit-cycle stuttering)
#define MAX_PWM_DELTA_PER_CYCLE 30       // Giới hạn thay đổi PWM tối đa mỗi 10ms (chống giật)

// ═══════════════════════════════════════════════════════════════
//  SPRINT 4 FLAGS — Bật/tắt tính năng mới
// ═══════════════════════════════════════════════════════════════

#define USE_PID_VELOCITY        1        // 1 = PID loop, 0 = Direct PWM (cũ)
#define USE_UART_SAFETY         0        // 1 = Emergency khi mất UART, 0 = Tắt
#define DEBUG_SPRINT4           1        // 1 = In debug chi tiết, 0 = Tắt

#endif // TUNING_CONFIG_H
