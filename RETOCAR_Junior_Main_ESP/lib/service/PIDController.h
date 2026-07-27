/**
 * @file PIDController.h
 * @brief Bộ điều khiển PID tổng quát — dùng cho Velocity, Heading, Line.
 *
 * Tính năng:
 * - Anti-windup: Integral bị clamp trong [outMin, outMax].
 * - Output clamp: Đầu ra không vượt [outMin, outMax].
 * - Kp/Ki/Kd có thể chỉnh runtime (qua Web Debug / NVS).
 * - reset() xóa trạng thái nội bộ khi đổi mode.
 *
 * Không chứa bất kỳ hàm blocking nào (delay, Serial).
 * Thời gian compute() < 0.02ms.
 */

#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

class PIDController {
public:
    /**
     * @brief Khởi tạo PID với các hệ số và giới hạn đầu ra.
     * @param kp Hệ số tỉ lệ (Proportional).
     * @param ki Hệ số tích phân (Integral).
     * @param kd Hệ số vi phân (Derivative).
     * @param outMin Giới hạn đầu ra nhỏ nhất (VD: -255 cho PWM).
     * @param outMax Giới hạn đầu ra lớn nhất (VD: +255 cho PWM).
     */
    PIDController(float kp, float ki, float kd, float outMin, float outMax);

    /**
     * @brief Tính toán PID output.
     * @param setpoint  Giá trị mục tiêu.
     * @param measurement Giá trị đo được (feedback).
     * @param dt Thời gian giữa 2 lần gọi (giây). Phải > 0.
     * @return Giá trị điều khiển đã clamp trong [outMin, outMax].
     */
    float compute(float setpoint, float measurement, float dt);

    /**
     * @brief Xóa trạng thái nội bộ (integral, prevError).
     * Gọi khi đổi mode hoặc khởi động lại vòng lặp PID.
     */
    void reset();

    // --- Getter/Setter cho runtime tuning ---
    void setKp(float kp) { m_kp = kp; }
    void setKi(float ki) { m_ki = ki; }
    void setKd(float kd) { m_kd = kd; }
    void setOutputLimits(float outMin, float outMax);

    float getKp() const { return m_kp; }
    float getKi() const { return m_ki; }
    float getKd() const { return m_kd; }

private:
    float m_kp;          // Hệ số Proportional
    float m_ki;          // Hệ số Integral
    float m_kd;          // Hệ số Derivative

    float m_outMin;      // Output clamp min
    float m_outMax;      // Output clamp max

    float m_integral;    // Tích lũy Integral (anti-windup clamp)
    float m_prevError;   // Sai số lần trước (cho Derivative)
    bool  m_firstRun;    // Lần chạy đầu tiên (skip Derivative)
};

#endif // PID_CONTROLLER_H
