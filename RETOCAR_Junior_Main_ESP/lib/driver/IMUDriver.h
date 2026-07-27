/**
 * @file IMUDriver.h
 * @brief Đọc góc Yaw từ MPU6050 bằng THANH GHI trực tiếp (không DMP).
 *
 * Sprint 4: Viết lại hoàn toàn — bỏ thư viện DMP, chỉ đọc GyroZ.
 *
 * Ưu điểm so với DMP:
 * - Nhanh hơn: đọc 2 bytes thay vì 42 bytes FIFO
 * - Nhẹ hơn: ~20 bytes RAM thay vì ~3KB
 * - Ổn định hơn: không FIFO overflow, không warmup
 * - Chỉ đọc GyroZ (Yaw) — không waste CPU cho Pitch/Roll
 *
 * Thuật toán:
 * 1. Đọc GyroZ raw (2 bytes I2C, REG 0x47-0x48)
 * 2. Trừ bias (calibrate khi boot)
 * 3. Complementary Filter: yaw += (α×gyroZ + (1-α)×encOmega) × dt
 * 4. ZUPT: Nếu xe đứng yên → không tích phân (chống drift)
 *
 * Gọi begin() trong setup(), readYaw() mỗi 10ms trong Task_Control.
 */

#ifndef IMU_DRIVER_H
#define IMU_DRIVER_H

#include <Arduino.h>
#include <Wire.h>

class IMUDriver {
public:
    /**
     * @brief Khởi tạo MPU6050 qua thanh ghi I2C + calibrate GyroZ.
     * @return true nếu WHO_AM_I = 0x68, false nếu chip không phản hồi.
     *
     * Gọi 1 lần trong setup(). Block ~2s để calibrate gyro bias.
     * Xe PHẢI đứng yên trên mặt phẳng khi calibrate.
     */
    bool begin();

    /**
     * @brief Đọc GyroZ + tích phân thành Yaw (non-blocking).
     * @param[out] yawRad  Góc hướng (radian, -π → +π).
     * @param[out] yawDeg  Góc hướng (độ, -180 → +180).
     * @param[in]  dt_s    Thời gian kể từ lần gọi trước (giây).
     * @return true nếu đọc thành công, false nếu IMU chưa ready.
     *
     * Gọi mỗi 10ms trong Task_Control (Core 1).
     * Thời gian thực thi: ~0.1ms (chỉ 2 bytes I2C + phép tính đơn giản).
     */
    bool readYaw(float &yawRad, float &yawDeg, float dt_s);

    /** @brief IMU đã init thành công? */
    bool isReady() const { return m_ready; }

    /**
     * @brief Calibrate GyroZ bias (xe phải đứng yên).
     * @param samples Số mẫu đọc (default 200, ~2 giây).
     */
    void calibrate(uint16_t samples = 200);

    /** @brief Reset Yaw về 0. */
    void resetYaw();

    // ─── Getter cho debug ───
    float getGyroZ_dps()  const { return m_gyroZ_dps; }
    float getGyroZ_rads() const { return m_gyroZ_rads; }

    /**
     * @brief Cung cấp omega từ Encoder (Forward Kinematics) cho Complementary Filter.
     * Gọi MỖI CYCLE TRƯỚC readYaw() — dùng giá trị cycle trước.
     */
    void setEncoderOmega(float omega_rads) { m_encoderOmega = omega_rads; }

    /**
     * @brief Báo cho IMU biết xe đang đứng yên (ZUPT).
     * Khi active + gyroZ < threshold → không tích phân yaw.
     */
    void setZuptActive(bool active) { m_zupt = active; }

private:
    bool    m_ready     = false;
    int16_t m_biasRaw   = 0;       // Bias GyroZ raw (từ calibrate)

    float m_yawRad      = 0.0f;    // Yaw tích lũy (radian)
    float m_yawDeg      = 0.0f;    // Yaw tích lũy (độ)
    float m_gyroZ_rads  = 0.0f;    // GyroZ hiện tại (rad/s)
    float m_gyroZ_dps   = 0.0f;    // GyroZ hiện tại (°/s)

    float m_encoderOmega = 0.0f;   // Omega từ Encoder (cho Comp Filter)
    bool  m_zupt         = false;  // ZUPT active flag

    // ─── I2C Helpers ───
    void    writeReg(uint8_t reg, uint8_t val);
    uint8_t readReg(uint8_t reg);
    int16_t readGyroZRaw();

    // ─── I2C Safety (chống EMI từ motor 20kHz) ───
    int16_t m_lastValidRaw      = 0;     // Giá trị GyroZ hợp lệ gần nhất (fallback)
    uint8_t m_consecutiveErrors = 0;     // Đếm lỗi I2C liên tiếp
    void    recoverI2CBus();             // Phục hồi bus I2C khi bị stuck
};

#endif // IMU_DRIVER_H
