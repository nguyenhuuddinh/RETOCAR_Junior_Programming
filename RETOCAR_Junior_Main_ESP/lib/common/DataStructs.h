/**
 * @file DataStructs.h
 * @brief Cấu trúc dữ liệu dùng chung giữa các Task trên ESP32.
 *
 * Struct này được bảo vệ bởi Mutex khi truy cập từ nhiều Task.
 * Đơn vị: mét (m), mét/giây (m/s), radian (rad), độ (deg), cm, mV.
 */

#ifndef DATA_STRUCTS_H
#define DATA_STRUCTS_H

#include <stdint.h>
#include "TuningConfig.h"

// ═══════════════════════════════════════════════════════════════
//  CHẾ ĐỘ HOẠT ĐỘNG (System Mode)
// ═══════════════════════════════════════════════════════════════

typedef enum {
    MODE_MANUAL = 0,     // Điều khiển tay (Joystick/Web)
    MODE_AUTO_POSE,      // Tự đi tới tọa độ (x, y)
    MODE_AUTO_LINE,      // Dò line tự động
    MODE_EMERGENCY       // Dừng khẩn cấp
} RobotMode_t;

// ═══════════════════════════════════════════════════════════════
//  CHẾ ĐỘ NAVIGATION (chọn runtime)
// ═══════════════════════════════════════════════════════════════

typedef enum {
    NAV_CRAB_WALK = 0,   // Trượt chéo — nhanh, không né vật cản
    NAV_ROTATE_GO = 1    // Xoay → thẳng — an toàn, có né vật cản
} NavMode_t;

// ═══════════════════════════════════════════════════════════════
//  TRẠNG THÁI XE (RobotState)
//  Ghi bởi: Task_Comm_Slave (encoder, line, battery)
//           Task_Control    (odometry, actualSpeed, distance)
//  Đọc bởi: Task_Control, Task_Radio, Task_System
//  Mutex:   xMutexRobotState
// ═══════════════════════════════════════════════════════════════

typedef struct {
    // Encoder tích lũy từ STM32 (tiến +, lùi −) — int32_t khớp STM32 gốc
    int32_t encoder_fl;
    int32_t encoder_fr;
    int32_t encoder_rl;
    int32_t encoder_rr;

    // Cảm biến line — số thập phân từ STM32 (vd: 19 = 0b10011)
    uint8_t lineData;

    // Điện áp pin từ STM32 (đơn vị: mV)
    uint16_t battery_mv;

    // Odometry — tính bởi Task_Control (đơn vị: mét, radian)
    float posX_m;            // Tọa độ X hiện tại (mét)
    float posY_m;            // Tọa độ Y hiện tại (mét)
    float yaw_rad;           // Góc hướng (radian) — từ DMP
    float yaw_deg;           // Góc hướng (độ) — hiển thị

    // Siêu âm — đã lọc Median (đơn vị: cm)
    float distance_cm;

    // Tốc độ thật 4 bánh (đơn vị: m/s) — {FL, FR, RL, RR}
    float actualSpeed_mps[4];

    // ─── Debug fields (Sprint 4) — Ghi bởi Task_Control, Đọc bởi Task_System ───
    int16_t  debugPwm[4];              // PWM output {FL, FR, RL, RR}
    float    debugTargetSpeed[4];      // Target speed (m/s) {FL, FR, RL, RR}
    float    debugGyroZ_dps;           // GyroZ raw (°/s) — debug IMU
    uint32_t debugControlCycle_us;     // Cycle time Task_Control (µs)

    // ─── Debug fields (Sprint 5) — Navigator FSM ───
    uint8_t  debugNavState;            // NavState_t: 0=IDLE, 1=ROTATE, 2=DRIVE, 3=ARRIVED
    float    debugNavDist_m;           // Khoảng cách tới đích (mét)
    float    debugNavHeadingErr_deg;   // Sai số heading (độ °)
    float    debugNavVx_mps;           // Vận tốc tiến Navigator xuất ra (m/s)
} RobotState_t;

// ═══════════════════════════════════════════════════════════════
//  LỆNH ĐIỀU KHIỂN (RobotCommand)
//  Ghi bởi: Task_Radio / Web Debug
//  Đọc bởi: Task_Control, Task_System
//  Mutex:   xMutexRobotCmd
// ═══════════════════════════════════════════════════════════════

typedef struct {
    float vx;                // Vận tốc tiến/lùi (m/s)
    float vy;                // Vận tốc trái/phải (m/s) — Mecanum
    float omega;             // Vận tốc xoay (rad/s)
    RobotMode_t mode;        // Chế độ hoạt động hiện tại
    float targetX_m;         // Tọa độ đích X (mét) — Auto Pose
    float targetY_m;         // Tọa độ đích Y (mét) — Auto Pose
    NavMode_t navMode;       // Crab Walk hay Rotate-Then-Go
} RobotCommand_t;

// ═══════════════════════════════════════════════════════════════
//  LỆNH GỬI XUỐNG STM32 (SlaveCommand)
//  Ghi bởi: Task_System / Task_Control (khi battery thấp)
//  Đọc bởi: Task_Comm_Slave
//  Mutex:   xMutexSlaveCmd
// ═══════════════════════════════════════════════════════════════

typedef struct {
    uint8_t ledStatus;       // Trạng thái dàn đèn LED RGB / Còi báo (1 byte)
    uint8_t systemConfig;    // Lệnh cấu hình hệ thống / Mode (1 byte)
} SlaveCommand_t;

// ═══════════════════════════════════════════════════════════════
//  GIAO THỨC TRUYỀN THÔNG (ESP-NOW) - SPRINT 6
// ═══════════════════════════════════════════════════════════════

#pragma pack(push, 1)

typedef struct {
    float vx;
    float vy;
    float omega;
    uint8_t mode;
    uint8_t buzzer;
} ControlPacket_t;

typedef struct {
    float posX;
    float posY;
    float heading;
    uint16_t battery;
    uint8_t sensors;
    float distance;
} TelemetryPacket_t;

#pragma pack(pop)

// ═══════════════════════════════════════════════════════════════
//  CẤU HÌNH HỆ THỐNG (NVS STORAGE) - SPRINT 7
// ═══════════════════════════════════════════════════════════════

typedef struct {
    // PID Vận tốc
    float velKp;
    float velKi;
    float velKd;
    
    // PID AutoLine
    float lineKp;
    float lineKi;
    float lineKd;
    float lineBaseSpeed;
    
    // PID Heading
    float headKp;
    float headKi;
    float headKd;
} SystemConfig_t;

#endif // DATA_STRUCTS_H
