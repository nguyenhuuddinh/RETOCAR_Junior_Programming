/**
 * @file Odometry.cpp
 * @brief Implement tính toán Odometry Mecanum.
 *
 * Bước tính:
 * 1. deltaTicks[i] = encoder[i] - prevEncoder[i]
 *    (int32 subtraction — an toàn wrap-around)
 *    ENCODER_DIR đã áp dụng tại SlaveComm::decodePayload() — KHÔNG nhân lại.
 * 2. wheelSpeed_mps[i] = deltaTicks[i] * METERS_PER_TICK / dt
 * 3. EMA filter: filteredSpeed = α × raw + (1−α) × filteredSpeed
 * 4. wheelSpeed_rad[i] = filteredSpeed[i] / WHEEL_RADIUS_M
 * 5. Forward Kinematics → vx_body, vy_body (body frame)
 * 6. Body → World Frame (rotate by yaw IMU):
 *    vx_world = vx_body * cos(θ) - vy_body * sin(θ)
 *    vy_world = vx_body * sin(θ) + vy_body * cos(θ)
 * 7. posX += vx_world * dt; posY += vy_world * dt;
 *    θ = yawRad (trực tiếp từ IMU, không tích phân omega)
 */

#include "Odometry.h"
#include "Kinematics.h"
#include <math.h>

// ─── update() ─────────────────────────────────────────────────

void Odometry::update(const int32_t encoder[4], float yawRad, float dt_s, float speedOut[4]) {
    // Bảo vệ: dt phải > 0
    if (dt_s <= 0.0f) {
        return;
    }

    // Lần đầu: chỉ lưu encoder, chưa tính odometry
    if (m_firstUpdate) {
        for (int i = 0; i < 4; i++) {
            m_prevEncoder[i] = encoder[i];
        }
        m_firstUpdate = false;
        return;
    }

    // --- B2: Tính vận tốc thật 4 bánh ---
    // ENCODER_DIR đã nhân tại SlaveComm::decodePayload() — không nhân lại
    // để tránh double inversion cho FR (-1×-1=+1) và RL (-1×-1=+1).

    float wheelSpeed_mps[4];  // m/s (raw, chưa lọc)
    float wheelSpeed_rad[4];  // rad/s (sau EMA)

    for (int i = 0; i < 4; i++) {
        // Delta ticks: int32 subtraction — an toàn wrap-around
        int32_t deltaTicks = encoder[i] - m_prevEncoder[i];

        // Tốc độ tuyến tính raw (m/s)
        wheelSpeed_mps[i] = (float)deltaTicks * METERS_PER_TICK / dt_s;

        // EMA filter — san phẳng nhiễu lượng tử hóa ở tốc độ thấp
        m_filteredSpeed[i] = SPEED_EMA_ALPHA * wheelSpeed_mps[i]
                           + (1.0f - SPEED_EMA_ALPHA) * m_filteredSpeed[i];

        // Tốc độ góc (rad/s) — cho Forward Kinematics (dùng speed đã lọc)
        wheelSpeed_rad[i] = m_filteredSpeed[i] / WHEEL_RADIUS_M;

        // Lưu encoder hiện tại cho lần sau
        m_prevEncoder[i] = encoder[i];
    }

    // Trả tốc độ thật (đã lọc EMA) nếu caller cần
    if (speedOut != nullptr) {
        for (int i = 0; i < 4; i++) {
            speedOut[i] = m_filteredSpeed[i];
        }
    }

    // --- B3: Forward Kinematics → Vận tốc body frame ---
    float vx_body, vy_body, omega_body;
    Kinematics::forward(wheelSpeed_rad, vx_body, vy_body, omega_body);

    // Lưu omega cho Complementary Filter (Sprint 4)
    m_omegaBody = omega_body;

    // --- Body → World Frame (rotate bằng Yaw) ---
    float cosYaw = cosf(yawRad);
    float sinYaw = sinf(yawRad);

    float vx_world = vx_body * cosYaw - vy_body * sinYaw;
    float vy_world = vx_body * sinYaw + vy_body * cosYaw;

    // --- Tích phân vị trí ---
    m_posX += vx_world * dt_s;
    m_posY += vy_world * dt_s;

    // Dùng trực tiếp yaw IMU (đã có Complementary Filter) — không tích phân omega
    m_theta = yawRad;
}

// ─── reset() ──────────────────────────────────────────────────

void Odometry::reset() {
    m_posX  = 0.0f;
    m_posY  = 0.0f;
    m_theta = 0.0f;
    m_omegaBody = 0.0f;
    for (int i = 0; i < 4; i++) {
        m_prevEncoder[i]  = 0;
        m_filteredSpeed[i] = 0.0f;
    }
    m_firstUpdate = true;
}
