/**
 * @file Odometry.h
 * @brief Tính toán vị trí xe (X, Y, θ) từ Encoder + IMU Yaw.
 *
 * Luồng xử lý:
 * 1. Nhận encoder tích lũy (int32_t) 4 bánh + yaw IMU (rad).
 *    CHỈ GỌI KHI CÓ DỮ LIỆU ENCODER MỚI (cờ g_encoderUpdated).
 * 2. Tính delta ticks → vận tốc thật từng bánh (m/s).
 * 3. Lọc EMA (alpha = SPEED_EMA_ALPHA) san phẳng nhiễu lượng tử hóa.
 * 4. Forward Kinematics → Vx_body, Vy_body (body frame).
 * 5. Xoay sang World Frame bằng yaw IMU.
 * 6. Tích phân → posX, posY, theta.
 *
 * ENCODER_DIR đã được áp dụng tại SlaveComm::decodePayload().
 * Odometry KHÔNG nhân lại — tránh double inversion.
 *
 * Đơn vị: mét, rad, m/s.
 * Không chứa blocking, Serial, hay Mutex (caller đảm bảo).
 */

#ifndef ODOMETRY_H
#define ODOMETRY_H

#include <stdint.h>
#include "TuningConfig.h"

class Odometry {
public:
    /**
     * @brief Cập nhật vị trí xe từ encoder và yaw.
     *
     * Gọi mỗi 10ms trong Task_Control (B2+B3).
     *
     * @param encoder     Mảng 4 encoder tích lũy [FL, FR, RL, RR] (int32_t).
     * @param yawRad      Góc heading hiện tại từ IMU DMP (rad).
     * @param dt_s        Khoảng thời gian kể từ lần gọi trước (giây). Phải > 0.
     * @param speedOut    Mảng 4 nhận tốc độ thật từng bánh (m/s). Có thể = nullptr.
     */
    void update(const int32_t encoder[4], float yawRad, float dt_s, float speedOut[4] = nullptr);

    /** @brief Reset vị trí về gốc (0, 0, 0). */
    void reset();

    // --- Getter ---
    float getPosX()  const { return m_posX; }
    float getPosY()  const { return m_posY; }
    float getTheta() const { return m_theta; }

    /** @brief Omega body từ Forward Kinematics (rad/s) — dùng cho Complementary Filter. */
    float getOmegaBody() const { return m_omegaBody; }

private:
    // Vị trí thế giới (World Frame)
    float m_posX  = 0.0f;   // mét
    float m_posY  = 0.0f;   // mét
    float m_theta = 0.0f;   // rad (dùng yaw IMU thay vì tích phân omega)
    float m_omegaBody = 0.0f; // omega từ Forward Kinematics (rad/s)

    // EMA filter — san phẳng nhiễu lượng tử hóa encoder ở tốc độ thấp
    float m_filteredSpeed[4] = {0.0f, 0.0f, 0.0f, 0.0f};

    // Encoder lần trước
    int32_t m_prevEncoder[4] = {0, 0, 0, 0};
    bool    m_firstUpdate    = true;
};

#endif // ODOMETRY_H
