/**
 * @file Navigator.cpp
 * @brief Navigator FSM — GoTo XY (Rotate-Then-Drive with Continuous Steering).
 *
 * Thuật toán:
 * - ROTATE: Xoay tại chỗ cho đầu xe hướng về tọa độ đích.
 *           Dùng PID Heading (Kp + Kd) để điều khiển omega.
 *           Chuyển sang DRIVE khi |heading_error| ≤ HEADING_TOLERANCE.
 *
 * - DRIVE:  Tiến thẳng với Speed Profile (Slew Rate + Decel Zone).
 *           PID Heading chạy song song để liên tục nắn hướng.
 *           KHÔNG BAO GIỜ dừng lại giữa chừng.
 *           Khi D ≤ NAV_HEADING_LOCK_DIST_M, khóa hướng (omega→0)
 *           để xe trôi thẳng vào đích không lắc đầu.
 *           Chuyển sang ARRIVED khi D ≤ DEADBAND_M.
 *
 * - ARRIVED: Dừng xe, reset slew rate, giữ trạng thái cho caller kiểm tra.
 *
 * QA Notes:
 * - [C6] Division-by-zero: Kiểm tra D > DEADBAND_M trước khi gọi atan2.
 * - [C6] Angle normalization: normalizeAngle() đưa về [-π, +π].
 * - [W1] Slew Rate: Giới hạn gia tốc 0.02 m/s mỗi 10ms.
 * - [W2] atan2 singularity: Khóa omega khi D < 0.08m.
 * - [W3] PID reset: prevHeadingErr reset khi chuyển state.
 */

#include "Navigator.h"
#include <math.h>

// ═══════════════════════════════════════════════════════════════
//  begin() — Khởi tạo 1 lần
// ═══════════════════════════════════════════════════════════════

void Navigator::begin() {
    reset();
}

// ═══════════════════════════════════════════════════════════════
//  setPID() — Cập nhật hệ số PID Heading
// ═══════════════════════════════════════════════════════════════

void Navigator::setPID(float kp, float ki, float kd) {
    m_kp = kp;
    m_ki = ki;
    m_kd = kd;
}

// ═══════════════════════════════════════════════════════════════
//  reset() — Về trạng thái IDLE, xóa biến tích lũy
// ═══════════════════════════════════════════════════════════════

void Navigator::reset() {
    m_state              = NAV_STATE_IDLE;
    m_currentVx_mps      = 0.0f;
    m_prevHeadingErr_rad = 0.0f;
    m_prevDist_m         = 999.0f;
    m_distIncCount       = 0;
    m_distToTarget_m     = 0.0f;
    m_headingError_deg   = 0.0f;
    m_activeTargetX_m    = 0.0f;
    m_activeTargetY_m    = 0.0f;
}

// ═══════════════════════════════════════════════════════════════
//  normalizeAngle() — Chuẩn hóa góc về [-π, +π]
//
//  QA [C6]: Đảm bảo sai số heading luôn chọn đường ngắn nhất.
//  Ví dụ: đang +179°, đích -179° → sai số = +2° (xoay trái nhẹ).
// ═══════════════════════════════════════════════════════════════

float Navigator::normalizeAngle(float angle_rad) {
    while (angle_rad > M_PI)  angle_rad -= 2.0f * M_PI;
    while (angle_rad < -M_PI) angle_rad += 2.0f * M_PI;
    return angle_rad;
}

// ═══════════════════════════════════════════════════════════════
//  computeSpeedProfile() — Slew Rate + Decel Zone
//
//  Tạo đường cong vận tốc tiến: tăng tốc êm → cruising → giảm tốc.
//  QA [W1]: MAX_ACCEL_STEP = 0.02 m/s mỗi 10ms ngăn trượt bánh.
// ═══════════════════════════════════════════════════════════════

float Navigator::computeSpeedProfile(float dist_m, float currentVx, float dt_s) const {
    // Vận tốc mong muốn dựa trên khoảng cách
    float desiredVx;
    if (dist_m > DECEL_ZONE_M) {
        // Xa đích: cruising ở MAX_NAV_SPEED
        desiredVx = MAX_NAV_SPEED;
    } else {
        // Vùng giảm tốc: tuyến tính từ MAX_NAV_SPEED → MIN_NAV_SPEED
        float ratio = dist_m / DECEL_ZONE_M;  // 0.0 → 1.0
        desiredVx = MIN_NAV_SPEED + ratio * (MAX_NAV_SPEED - MIN_NAV_SPEED);
    }

    // Slew Rate Limiter — giới hạn gia tốc mỗi cycle
    float maxStep = MAX_ACCEL_STEP;  // 0.02 m/s mỗi 10ms
    if (desiredVx > currentVx + maxStep) {
        desiredVx = currentVx + maxStep;
    } else if (desiredVx < currentVx - maxStep) {
        desiredVx = currentVx - maxStep;
    }

    // Clamp: không vượt giới hạn
    if (desiredVx > MAX_NAV_SPEED) desiredVx = MAX_NAV_SPEED;
    if (desiredVx < 0.0f) desiredVx = 0.0f;  // Không lùi

    return desiredVx;
}

// ═══════════════════════════════════════════════════════════════
//  computeHeadingPID() — PID (P+D) cho heading
//
//  Output omega (rad/s): dương = CCW (trái).
//  Dùng HEADING_PID_KP và HEADING_PID_KD từ TuningConfig.h.
// ═══════════════════════════════════════════════════════════════

float Navigator::computeHeadingPID(float headingErr_rad, float dt_s) {
    // P term
    float pTerm = m_kp * headingErr_rad;

    // D term — dập dao động khi xoay
    float dTerm = 0.0f;
    if (dt_s > 0.001f) {
        float dError = (headingErr_rad - m_prevHeadingErr_rad) / dt_s;
        dTerm = m_kd * dError;
    }
    m_prevHeadingErr_rad = headingErr_rad;

    // Tổng hợp + giới hạn omega tối đa (tránh xoay quá nhanh)
    float omega = pTerm + dTerm;
    // MAX_NAV_OMEGA từ TuningConfig.h (2.0 rad/s ≈ 115°/s)
    if (omega > MAX_NAV_OMEGA)  omega = MAX_NAV_OMEGA;
    if (omega < -MAX_NAV_OMEGA) omega = -MAX_NAV_OMEGA;

    return omega;
}

// ═══════════════════════════════════════════════════════════════
//  compute() — FSM chính: IDLE → ROTATE → DRIVE → ARRIVED
// ═══════════════════════════════════════════════════════════════

void Navigator::compute(float posX_m, float posY_m, float yawRad,
                         float targetX_m, float targetY_m,
                         float dt_s,
                         float &outVx, float &outVy, float &outOmega) {
    // Mặc định output = dừng
    outVx    = 0.0f;
    outVy    = 0.0f;
    outOmega = 0.0f;

    // ─── Phát hiện tọa độ đích thay đổi (bấm GO! lần nữa) ───
    // Nếu đích mới khác đích cũ > 1cm → reset FSM, bắt đầu lại từ IDLE
    // QA [C4 Safety]: Cho phép điều hướng liên tục mà không cần chuyển mode
    bool targetChanged = (fabsf(targetX_m - m_activeTargetX_m) > 0.01f) ||
                         (fabsf(targetY_m - m_activeTargetY_m) > 0.01f);
    if (targetChanged && m_state != NAV_STATE_IDLE) {
        m_state              = NAV_STATE_IDLE;
        m_currentVx_mps      = 0.0f;
        m_prevHeadingErr_rad = 0.0f;
        // Không return — rơi xuống IDLE case ngay cycle này
    }

    // ─── Tính toán vector tới đích ───
    float deltaX = targetX_m - posX_m;
    float deltaY = targetY_m - posY_m;
    float dist   = sqrtf(deltaX * deltaX + deltaY * deltaY);

    // Cache cho debug
    m_distToTarget_m = dist;

    // Góc hướng tới đích (world frame)
    float targetHeading_rad = atan2f(deltaY, deltaX);
    
    // Tính góc lệch để xem đích nằm trước hay sau xe
    float headingToTarget = normalizeAngle(targetHeading_rad - yawRad);

    // ─── Bảo vệ atan2 singularity + Lỗi trượt mục tiêu ───
    // 1. dist <= DEADBAND_M: Vào đúng vòng tròn đích
    // 2. isOvershot: Trượt ngang (lateral drift) quá lớn khiến xe đi ngang qua đích
    //    mà không chạm vòng tròn (dist > DEADBAND_M). 
    //    Nếu góc > 90° (đích ở sau lưng) VÀ đang ở gần đích (< 20cm) → Đã tới!
    bool isOvershot = (dist <= 0.20f) && (fabsf(headingToTarget) > (M_PI / 2.0f));

    if (dist <= DEADBAND_M || isOvershot) {
        if (m_state == NAV_STATE_DRIVE_TO_TARGET || m_state == NAV_STATE_ROTATE_TO_TARGET) {
            m_state = NAV_STATE_ARRIVED;
            m_currentVx_mps = 0.0f;
            m_prevHeadingErr_rad = 0.0f;
        }
        m_headingError_deg = 0.0f;
        // outVx/outVy/outOmega đã = 0
        return;
    }

    // ─── FSM ───

    switch (m_state) {

    // ─────────────────────────────────────────────────────────
    //  IDLE: Chờ lệnh. Caller (main.cpp) phải set state = ROTATE
    //        khi nhận lệnh MODE_AUTO_POSE mới.
    // ─────────────────────────────────────────────────────────
    case NAV_STATE_IDLE: {
        // Khi được gọi compute() lần đầu với đích mới → bắt đầu ROTATE
        m_activeTargetX_m = targetX_m;
        m_activeTargetY_m = targetY_m;
        m_currentVx_mps = 0.0f;
        m_prevHeadingErr_rad = 0.0f;
        m_prevDist_m = dist;          // Khởi tạo khoảng cách ban đầu
        m_distIncCount = 0;
        m_state = NAV_STATE_ROTATE_TO_TARGET;
        // Rơi xuống case ROTATE ngay cycle này
    }
    // [[fallthrough]] — C++17 intentional fallthrough
    // GCC/Clang attribute: __attribute__((fallthrough))

    // ─────────────────────────────────────────────────────────
    //  ROTATE: Xoay tại chỗ cho đầu xe hướng về đích.
    //  vx = 0, vy = 0, omega = PID_Heading(θ_err).
    // ─────────────────────────────────────────────────────────
    case NAV_STATE_ROTATE_TO_TARGET: {
        float headingErr = normalizeAngle(targetHeading_rad - yawRad);
        m_headingError_deg = headingErr * (180.0f / M_PI);

        // Chuyển sang DRIVE khi heading đã đủ chính xác
        float toleranceRad = HEADING_TOLERANCE * (M_PI / 180.0f);
        if (fabsf(headingErr) <= toleranceRad) {
            m_state = NAV_STATE_DRIVE_TO_TARGET;
            m_prevHeadingErr_rad = 0.0f;  // Reset PID D (tránh derivative kick)
            m_currentVx_mps = 0.0f;       // Bắt đầu tăng tốc từ 0
            // Rơi xuống DRIVE ngay cycle này
        } else {
            // Xoay tại chỗ
            outOmega = computeHeadingPID(headingErr, dt_s);
            return;
        }
    }
    // [[fallthrough]] — intentional: chuyển DRIVE ngay khi heading OK

    // ─────────────────────────────────────────────────────────
    //  DRIVE: Tiến thẳng + PID bẻ lái liên tục.
    //  KHÔNG BAO GIỜ dừng lại giữa chừng.
    //  QA [W2]: Khóa omega khi gần đích (D < 0.08m).
    // ─────────────────────────────────────────────────────────
    case NAV_STATE_DRIVE_TO_TARGET: {
        // Tính heading error liên tục
        float headingErr = normalizeAngle(targetHeading_rad - yawRad);
        m_headingError_deg = headingErr * (180.0f / M_PI);

        // ─── Phát hiện đi xa đích (Distance Increasing = Overshoot) ───
        // Khi xe đã vào vùng gần đích (< DECEL_ZONE) mà khoảng cách
        // bắt đầu TĂNG liên tiếp 5 cycle (50ms) → xe đã đi quá đích.
        // Debounce 5 cycle để tránh nhiễu Odometry gây false positive.
        if (dist <= DECEL_ZONE_M) {
            if (dist > m_prevDist_m + 0.002f) {  // Tăng > 2mm
                m_distIncCount++;
                if (m_distIncCount >= 5) {
                    // Xe đã đi quá đích → ARRIVED
                    m_state = NAV_STATE_ARRIVED;
                    m_currentVx_mps = 0.0f;
                    m_prevHeadingErr_rad = 0.0f;
                    m_headingError_deg = 0.0f;
                    return;
                }
            } else {
                m_distIncCount = 0;  // Reset đếm nếu dist không tăng
            }
        }
        m_prevDist_m = dist;

        // Speed Profile: gia tốc + giảm tốc
        m_currentVx_mps = computeSpeedProfile(dist, m_currentVx_mps, dt_s);
        outVx = m_currentVx_mps;
        outVy = 0.0f;  // Rotate-Go: không trượt ngang

        // Heading correction: liên tục bẻ lái
        if (dist > NAV_HEADING_LOCK_DIST_M) {
            // Xa đích: PID Heading bẻ lái bám theo θ_target
            outOmega = computeHeadingPID(headingErr, dt_s);
        } else {
            // Gần đích (< 8cm) [QA W2]: Khóa hướng hiện tại
            // Không bẻ lái nữa → xe trôi thẳng vào đích mà không lắc đầu
            outOmega = 0.0f;
            m_prevHeadingErr_rad = 0.0f;  // Reset PID D
        }

        return;
    }

    // ─────────────────────────────────────────────────────────
    //  ARRIVED: Đã tới đích. Dừng xe.
    // ─────────────────────────────────────────────────────────
    case NAV_STATE_ARRIVED: {
        m_currentVx_mps = 0.0f;
        m_headingError_deg = 0.0f;
        // outVx/outVy/outOmega đã = 0
        return;
    }

    default:
        // Trạng thái không hợp lệ → dừng an toàn
        m_state = NAV_STATE_IDLE;
        return;
    }
}
