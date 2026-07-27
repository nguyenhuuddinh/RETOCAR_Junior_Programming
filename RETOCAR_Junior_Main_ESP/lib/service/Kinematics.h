/**
 * @file Kinematics.h
 * @brief Động học Mecanum — Inverse & Forward.
 *
 * Inverse: (Vx, Vy, ω) → wheelSpeed[4] (rad/s)
 * Forward: wheelSpeed[4] (rad/s) → (Vx, Vy, ω)
 *
 * Tham số cơ khí lấy từ TuningConfig.h:
 * - WHEEL_RADIUS_M = 0.03m
 * - L_SUM = L_X + L_Y = 0.11m
 *
 * Normalize: Nếu bất kỳ bánh nào vượt maxWheelSpeed → scale tất cả 4 bánh
 * xuống theo tỉ lệ, giữ nguyên hướng di chuyển.
 */

#ifndef KINEMATICS_H
#define KINEMATICS_H

#include "TuningConfig.h"

class Kinematics {
public:
    /**
     * @brief Động học nghịch — Lệnh xe → Tốc độ từng bánh.
     *
     * Công thức Mecanum:
     *   ω_FL = (1/R) × (Vx - Vy - (Lx+Ly)×ω)
     *   ω_FR = (1/R) × (Vx + Vy + (Lx+Ly)×ω)
     *   ω_RL = (1/R) × (Vx + Vy - (Lx+Ly)×ω)
     *   ω_RR = (1/R) × (Vx - Vy + (Lx+Ly)×ω)
     *
     * @param vx    Vận tốc tiến/lùi (m/s). Dương = tiến.
     * @param vy    Vận tốc trái/phải (m/s). Dương = phải.
     * @param omega Vận tốc xoay (rad/s). Dương = ngược chiều kim đồng hồ.
     * @param wheelSpeed_out Mảng 4 phần tử nhận kết quả (rad/s): {FL, FR, RL, RR}.
     * @param maxWheelSpeed Tốc độ góc tối đa cho phép (rad/s). Nếu vượt → normalize.
     */
    static void inverse(float vx, float vy, float omega,
                        float wheelSpeed_out[4],
                        float maxWheelSpeed = 0.0f);

    /**
     * @brief Động học thuận — Tốc độ bánh → Vận tốc xe.
     *
     * Dùng cho Odometry.
     *
     * @param wheelSpeed Mảng tốc độ 4 bánh (rad/s): {FL, FR, RL, RR}.
     * @param vx_out     Vận tốc tiến/lùi body frame (m/s).
     * @param vy_out     Vận tốc trái/phải body frame (m/s).
     * @param omega_out  Vận tốc xoay body frame (rad/s).
     */
    static void forward(const float wheelSpeed[4],
                        float &vx_out, float &vy_out, float &omega_out);

    /**
     * @brief Chuyển tốc độ bánh (rad/s) → tốc độ tuyến tính (m/s).
     * @param wheelRadPerSec Tốc độ góc (rad/s).
     * @return Tốc độ tuyến tính (m/s).
     */
    static inline float wheelRadToMs(float wheelRadPerSec) {
        return wheelRadPerSec * WHEEL_RADIUS_M;
    }

    /**
     * @brief Chuyển tốc độ tuyến tính (m/s) → tốc độ bánh (rad/s).
     * @param wheelMs Tốc độ tuyến tính (m/s).
     * @return Tốc độ góc (rad/s).
     */
    static inline float wheelMsToRad(float wheelMs) {
        return wheelMs / WHEEL_RADIUS_M;
    }
};

#endif // KINEMATICS_H
