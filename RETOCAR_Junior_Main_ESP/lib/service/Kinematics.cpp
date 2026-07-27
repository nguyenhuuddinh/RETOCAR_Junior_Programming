/**
 * @file Kinematics.cpp
 * @brief Implement Mecanum Inverse & Forward Kinematics.
 *
 * Inverse: (Vx, Vy, ω) → wheelSpeed[4] (rad/s)
 *   ω_FL = (1/R) × (Vx - Vy - L×ω)
 *   ω_FR = (1/R) × (Vx + Vy + L×ω)
 *   ω_RL = (1/R) × (Vx + Vy - L×ω)
 *   ω_RR = (1/R) × (Vx - Vy + L×ω)
 *
 * Forward (cho Odometry):
 *   Vx    = R/4 × (ω_FL + ω_FR + ω_RL + ω_RR)
 *   Vy    = R/4 × (-ω_FL + ω_FR + ω_RL - ω_RR)
 *   omega = R/(4×L) × (-ω_FL + ω_FR - ω_RL + ω_RR)
 *
 * Normalize: Scale tất cả 4 bánh nếu bất kỳ bánh nào vượt max.
 */

#include "Kinematics.h"
#include <math.h>

// ─── Inverse Kinematics ───────────────────────────────────────

void Kinematics::inverse(float vx, float vy, float omega,
                          float wheelSpeed_out[4],
                          float maxWheelSpeed)
{
    const float invR = 1.0f / WHEEL_RADIUS_M;  // 1/R = 33.33 rad/m
    const float L    = L_SUM;                   // Lx + Ly = 0.11m

    // Mecanum Inverse Kinematics
    wheelSpeed_out[0] = invR * (vx - vy - L * omega);  // FL
    wheelSpeed_out[1] = invR * (vx + vy + L * omega);  // FR
    wheelSpeed_out[2] = invR * (vx + vy - L * omega);  // RL
    wheelSpeed_out[3] = invR * (vx - vy + L * omega);  // RR

    // Normalize: Nếu bất kỳ bánh nào vượt maxWheelSpeed → scale tất cả xuống
    if (maxWheelSpeed > 0.0f) {
        float maxAbs = 0.0f;
        for (int i = 0; i < 4; i++) {
            float absVal = fabsf(wheelSpeed_out[i]);
            if (absVal > maxAbs) {
                maxAbs = absVal;
            }
        }
        if (maxAbs > maxWheelSpeed) {
            float scale = maxWheelSpeed / maxAbs;
            for (int i = 0; i < 4; i++) {
                wheelSpeed_out[i] *= scale;
            }
        }
    }
}

// ─── Forward Kinematics ──────────────────────────────────────

void Kinematics::forward(const float wheelSpeed[4],
                          float &vx_out, float &vy_out, float &omega_out)
{
    const float R = WHEEL_RADIUS_M;   // 0.03m
    const float L = L_SUM;            // 0.11m

    // Mecanum Forward Kinematics
    // wheelSpeed: {FL, FR, RL, RR} — tốc độ góc (rad/s)
    vx_out    = (R / 4.0f) * ( wheelSpeed[0] + wheelSpeed[1] + wheelSpeed[2] + wheelSpeed[3]);
    vy_out    = (R / 4.0f) * (-wheelSpeed[0] + wheelSpeed[1] + wheelSpeed[2] - wheelSpeed[3]);
    omega_out = (R / (4.0f * L)) * (-wheelSpeed[0] + wheelSpeed[1] - wheelSpeed[2] + wheelSpeed[3]);
}
