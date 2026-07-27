/**
 * @file LineFollower.h
 * @brief Thuật toán tính toán sai số dò line (Weighted Average) + PID + Động học Mecanum
 * (Direct PWM output - ported from LineRetocar)
 */

#ifndef LINE_FOLLOWER_H
#define LINE_FOLLOWER_H

#include <Arduino.h>
#include "TuningConfig.h"
#include "DataStructs.h"

// Define struct for old LineFollower compatibility
typedef struct {
    float lineError;
    bool lineLost;
    float targetOmega; 
    float targetSpeed; 
    int16_t wheelSpeeds[4]; // PWM for FL, FR, RL, RR
} LineTestResult_t;

class LineFollower {
public:
    LineFollower();

    /**
     * @brief Khởi tạo thông số PID ban đầu
     */
    void begin(float kp = LINE_PID_KP, float ki = LINE_PID_KI, float kd = LINE_PID_KD);

    /**
     * @brief Cập nhật tính toán dò line
     * @param lineData Byte 5 bit cảm biến line từ STM32 [Bit 4..Bit 0]
     * @param dt Thời gian chu kỳ (giây)
     * @return LineTestResult_t chứa kết quả tính toán chi tiết
     */
    LineTestResult_t update(uint8_t lineData, float dt);

    /**
     * @brief Reset tích phân và sai số (gọi khi bắt đầu bật chế độ dò line)
     */
    void reset();

    /**
     * @brief Cân chỉnh hệ số PID runtime
     */
    void setPID(float kp, float ki, float kd);
    float getKp() const { return m_kp; }
    float getKi() const { return m_ki; }
    float getKd() const { return m_kd; }

    /**
     * @brief Chuyển đổi byte line 5 bit thành chuỗi hiển thị đồ họa (ví dụ: "[○ ● ● ○ ○]")
     */
    static String formatLineBits(uint8_t lineData);

private:
    float m_kp, m_ki, m_kd;
    float m_integral;
    float m_prevError;
    float m_lastValidError; // Lưu sai số hợp lệ cuối cùng để phục hồi khi mất line (0b00000)
    bool  m_firstRun;

    float computeError(uint8_t lineData, bool &lineLost);
    void computeKinematics(float vx, float omega, float wheelSpeeds[4]);
};

#endif // LINE_FOLLOWER_H
