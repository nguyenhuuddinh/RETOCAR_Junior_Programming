/**
 * @file Navigator.h
 * @brief Navigator Service — GoTo XY với FSM Rotate-Then-Drive + Continuous Steering.
 *
 * Thuật toán:
 * 1. ROTATE: Xe đứng yên, xoay đầu hướng về tọa độ đích.
 * 2. DRIVE:  Xe tiến thẳng tới đích, PID Heading liên tục nắn hướng
 *            (KHÔNG BAO GIỜ dừng lại giữa chừng để chỉnh góc).
 * 3. ARRIVED: Xe dừng êm khi chạm đích (khoảng cách ≤ DEADBAND_M).
 *
 * Input:  Vị trí hiện tại (posX, posY, yawRad) từ Odometry.
 *         Tọa độ đích (targetX, targetY) từ RobotCommand.
 * Output: Vận tốc ảo (vx, vy, omega) cho Kinematics bước tiếp theo.
 *
 * Tầng:   Service Layer (lib/service/)
 * Core:   Core 1 — Task_Control (10ms). Hoàn toàn non-blocking.
 * Mutex:  KHÔNG mở/đóng Mutex. Caller (main.cpp) truyền dữ liệu đã copy.
 * Đơn vị: mét (m), radian (rad), m/s, rad/s.
 *
 * Gọi begin() trong setup().
 * Gọi compute() mỗi 10ms trong Task_Control (bước B5 Mode Decision).
 */

#ifndef NAVIGATOR_H
#define NAVIGATOR_H

#include <stdint.h>
#include "TuningConfig.h"

// ═══════════════════════════════════════════════════════════════
//  TRẠNG THÁI FSM NAVIGATION
// ═══════════════════════════════════════════════════════════════

typedef enum {
    NAV_STATE_IDLE = 0,          // Chờ lệnh — không xuất gì
    NAV_STATE_ROTATE_TO_TARGET,  // Xoay tại chỗ hướng đầu về đích
    NAV_STATE_DRIVE_TO_TARGET,   // Tiến thẳng + PID bẻ lái liên tục
    NAV_STATE_ARRIVED            // Đã tới đích — dừng xe
} NavState_t;

class Navigator {
public:
    /** @brief Khởi tạo Navigator. Gọi 1 lần trong setup(). */
    void begin();

    /** @brief Set PID constants cho Heading */
    void setPID(float kp, float ki, float kd);

    /**
     * @brief Tính toán vận tốc ảo (vx, vy, omega) dựa trên FSM GoTo XY.
     *
     * Gọi mỗi 10ms trong Task_Control bước B5 (Mode Decision).
     * Chỉ hoạt động khi mode = MODE_AUTO_POSE và navMode = NAV_ROTATE_GO.
     *
     * @param posX_m      Vị trí X hiện tại (mét) — từ Odometry.
     * @param posY_m      Vị trí Y hiện tại (mét) — từ Odometry.
     * @param yawRad      Góc heading hiện tại (radian) — từ IMU.
     * @param targetX_m   Tọa độ đích X (mét) — từ RobotCommand.
     * @param targetY_m   Tọa độ đích Y (mét) — từ RobotCommand.
     * @param dt_s        Khoảng thời gian (giây) — cho PID Heading derivative.
     * @param outVx       [OUT] Vận tốc tiến (m/s) — dương = tiến.
     * @param outVy       [OUT] Vận tốc ngang (m/s) — luôn = 0 ở Rotate-Go.
     * @param outOmega    [OUT] Vận tốc xoay (rad/s) — dương = CCW (trái).
     */
    void compute(float posX_m, float posY_m, float yawRad,
                 float targetX_m, float targetY_m,
                 float dt_s,
                 float &outVx, float &outVy, float &outOmega);

    /**
     * @brief Reset FSM về IDLE, xóa các biến tích lũy.
     *
     * Gọi khi chuyển mode (Manual/Emergency) hoặc nhận tọa độ đích mới.
     */
    void reset();

    // ─── Getter (debug / telemetry) ───

    /** @brief Trạng thái FSM hiện tại. */
    NavState_t getState() const { return m_state; }

    /** @brief Khoảng cách tới đích (mét). */
    float getDistToTarget_m() const { return m_distToTarget_m; }

    /** @brief Sai số heading hiện tại (độ °). */
    float getHeadingError_deg() const { return m_headingError_deg; }

    /** @brief Vận tốc tiến hiện tại sau Slew Rate (m/s). */
    float getCurrentVx() const { return m_currentVx_mps; }

private:
    NavState_t m_state = NAV_STATE_IDLE;

    // ─── Biến config PID Heading ───
    float m_kp = HEADING_PID_KP;
    float m_ki = HEADING_PID_KI;
    float m_kd = HEADING_PID_KD;

    // ─── Biến tích lũy ───
    float m_currentVx_mps      = 0.0f;   // Vx sau slew rate (m/s)
    float m_prevHeadingErr_rad = 0.0f;   // Heading error cycle trước (cho PID D)
    float m_prevDist_m         = 999.0f; // Khoảng cách cycle trước (cho phát hiện đi xa đích)
    uint8_t m_distIncCount     = 0;      // Đếm số cycle liên tiếp dist tăng (debounce)

    // ─── Biến cache (debug) ───
    float m_distToTarget_m     = 0.0f;   // Khoảng cách tới đích
    float m_headingError_deg   = 0.0f;   // Sai số heading (độ °)

    // ─── Tọa độ đích đang theo ───
    float m_activeTargetX_m    = 0.0f;
    float m_activeTargetY_m    = 0.0f;

    // ─── Helper ───

    /**
     * @brief Chuẩn hóa góc về [-π, +π].
     * @param angle_rad Góc bất kỳ (radian).
     * @return Góc đã chuẩn hóa (radian).
     */
    static float normalizeAngle(float angle_rad);

    /**
     * @brief Tính vận tốc tiến theo Speed Profile (gia tốc + giảm tốc).
     * @param dist_m     Khoảng cách tới đích (mét).
     * @param currentVx  Vận tốc tiến hiện tại (m/s).
     * @param dt_s       Khoảng thời gian (giây).
     * @return Vận tốc tiến mong muốn sau Slew Rate (m/s).
     */
    float computeSpeedProfile(float dist_m, float currentVx, float dt_s) const;

    /**
     * @brief Tính omega xoay từ PID Heading.
     * @param headingErr_rad Sai số heading (radian).
     * @param dt_s           Khoảng thời gian (giây).
     * @return omega (rad/s) — dương = CCW (trái).
     */
    float computeHeadingPID(float headingErr_rad, float dt_s);
};

#endif // NAVIGATOR_H
