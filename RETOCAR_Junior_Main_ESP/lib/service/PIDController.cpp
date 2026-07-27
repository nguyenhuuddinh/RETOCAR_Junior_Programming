/**
 * @file PIDController.cpp
 * @brief Implement bộ điều khiển PID tổng quát.
 *
 * Thuật toán:
 *   error    = setpoint - measurement
 *   integral += error * dt           (clamp: [outMin, outMax])
 *   derivative = (error - prevError) / dt
 *   output   = Kp*error + Ki*integral + Kd*derivative
 *   output   = clamp(output, outMin, outMax)
 *
 * Anti-windup: integral bị giới hạn bởi output limits.
 * Lần chạy đầu tiên: derivative = 0 (tránh spike).
 */

#include "PIDController.h"
#include <math.h>

// ─── Helpers ───────────────────────────────────────────────────

static inline float clampf(float val, float minVal, float maxVal) {
    if (val < minVal) return minVal;
    if (val > maxVal) return maxVal;
    return val;
}

// ─── Constructor ───────────────────────────────────────────────

PIDController::PIDController(float kp, float ki, float kd, float outMin, float outMax)
    : m_kp(kp)
    , m_ki(ki)
    , m_kd(kd)
    , m_outMin(outMin)
    , m_outMax(outMax)
    , m_integral(0.0f)
    , m_prevError(0.0f)
    , m_firstRun(true)
{
}

// ─── compute() — Lõi PID ──────────────────────────────────────

float PIDController::compute(float setpoint, float measurement, float dt) {
    // Bảo vệ: dt phải > 0, tránh chia 0
    if (dt <= 0.0f) {
        return 0.0f;
    }

    // Anti-windup: Khi mục tiêu ≈ 0 → reset integral ngay lập tức
    // Tránh tình trạng integral tích lũy khi xe đứng yên
    if (fabsf(setpoint) < 0.001f) {
        m_integral = 0.0f;
    }

    float error = setpoint - measurement;

    // --- Proportional ---
    float pTerm = m_kp * error;

    // --- Integral (Anti-windup: clamp sao cho Ki×integral ≤ outMax) ---
    m_integral += error * dt;
    float integralMax = (fabsf(m_ki) > 0.001f)
                      ? (m_outMax / fabsf(m_ki))
                      : 1000.0f;
    m_integral = clampf(m_integral, -integralMax, integralMax);
    float iTerm = m_ki * m_integral;

    // --- Derivative (skip lần đầu để tránh spike) ---
    float dTerm = 0.0f;
    if (!m_firstRun) {
        dTerm = m_kd * (error - m_prevError) / dt;
    }
    m_firstRun = false;
    m_prevError = error;

    // --- Output: Raw P+I+D ---
    // Sprint 4: Deadband compensation được áp dụng BÊN NGOÀI PID class
    // (trong main.cpp) để giữ PID class generic và reusable.
    float rawOutput = pTerm + iTerm + dTerm;
    return clampf(rawOutput, m_outMin, m_outMax);
}

// ─── reset() ──────────────────────────────────────────────────

void PIDController::reset() {
    m_integral  = 0.0f;
    m_prevError = 0.0f;
    m_firstRun  = true;
}

// ─── setOutputLimits() ────────────────────────────────────────

void PIDController::setOutputLimits(float outMin, float outMax) {
    m_outMin = outMin;
    m_outMax = outMax;
    // Re-clamp integral theo Ki ratio
    float integralMax = (fabsf(m_ki) > 0.001f)
                      ? (m_outMax / fabsf(m_ki))
                      : 1000.0f;
    m_integral = clampf(m_integral, -integralMax, integralMax);
}
