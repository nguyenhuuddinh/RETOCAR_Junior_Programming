/**
 * @file LineFollower.cpp
 * @brief Implement thuật toán Dò Line trực tiếp bằng xung PWM với bộ ôm cua đối xứng lùi gắt
 */

#include "LineFollower.h"
#include <math.h>

LineFollower::LineFollower()
    : m_kp(LINE_PID_KP), m_ki(LINE_PID_KI), m_kd(LINE_PID_KD),
      m_integral(0.0f), m_prevError(0.0f), m_lastValidError(0.0f), m_firstRun(true) {
}

void LineFollower::begin(float kp, float ki, float kd) {
    m_kp = kp;
    m_ki = ki;
    m_kd = kd;
    reset();
}

void LineFollower::reset() {
    m_integral = 0.0f;
    m_prevError = 0.0f;
    m_lastValidError = 0.0f;
    m_firstRun = true;
}

void LineFollower::setPID(float kp, float ki, float kd) {
    m_kp = kp;
    m_ki = ki;
    m_kd = kd;
}

float LineFollower::computeError(uint8_t lineData, bool &lineLost) {
    const float weights[5] = { -2.0f, -1.0f, 0.0f, +1.0f, +2.0f };
    
    float sumWeights = 0.0f;
    int activeCount = 0;

    for (int i = 0; i < 5; i++) {
        if (lineData & (1 << i)) {
            sumWeights += weights[i];
            activeCount++;
        }
    }

    if (activeCount == 0) {
        lineLost = true;
        if (m_lastValidError > 0.1f) {
            return MAX_LINE_ERROR;
        } else if (m_lastValidError < -0.1f) {
            return -MAX_LINE_ERROR;
        } else {
            return 0.0f;
        }
    }

    lineLost = false;
    float error = sumWeights / (float)activeCount;
    m_lastValidError = error;
    return error;
}

void LineFollower::computeKinematics(float vx, float omega, float wheelSpeeds[4]) {
    wheelSpeeds[0] = vx - omega;
    wheelSpeeds[1] = vx + omega;
    wheelSpeeds[2] = vx - omega;
    wheelSpeeds[3] = vx + omega;
}

LineTestResult_t LineFollower::update(uint8_t lineData, float dt) {
    LineTestResult_t result = {};

    if (dt <= 0.0f) dt = 0.01f;

    // 1. Tính sai số line
    bool lineLost = false;
    float error = computeError(lineData, lineLost);
    result.lineError = error;
    result.lineLost = lineLost;

    // 2. PID tính toán độ bù PWM bẻ lái (turnPwm)
    float pTerm = m_kp * error;

    m_integral += error * dt;
    float maxInt = (fabsf(m_ki) > 0.001f) ? (50.0f / fabsf(m_ki)) : 500.0f;
    if (m_integral > maxInt) m_integral = maxInt;
    if (m_integral < -maxInt) m_integral = -maxInt;
    float iTerm = m_ki * m_integral;

    float dTerm = 0.0f;
    if (!m_firstRun) {
        dTerm = m_kd * (error - m_prevError) / dt;
    }
    m_firstRun = false;
    m_prevError = error;

    float turnPwm = pTerm + iTerm + dTerm;
    turnPwm = constrain(turnPwm, -LINE_TURN_PWM_MAX, LINE_TURN_PWM_MAX);
    result.targetOmega = turnPwm;

    // 3. Tốc độ nền (basePwm)
    float absErrRatio = fabsf(error) / MAX_LINE_ERROR;
    if (absErrRatio > 1.0f) absErrRatio = 1.0f;
    float basePwm = LINE_BASE_PWM * (1.0f - 0.4f * absErrRatio);
    result.targetSpeed = basePwm;

    // 4. Tính PWM cho 2 bên bánh xe (Đảm bảo quay lùi cực khỏe khi ôm cua theo ý người dùng)
    int16_t pwmLeft, pwmRight;

    if (error >= 0.8f) {
        // Rẽ Trái gắt (Mắt L1 hoặc L2 quét trúng line)
        // Bánh Phải tiến mạnh mẽ
        pwmRight = (int16_t)(basePwm + turnPwm);
        pwmRight = constrain(pwmRight, MOTOR_MIN_PWM, MAX_PWM);
        
        // Bánh Trái quay LÙI cực khỏe, mức PWM âm chỉ kém bánh phải đúng LINE_TURN_ASYMMETRY (~25 PWM)
        pwmLeft  = -(pwmRight - LINE_TURN_ASYMMETRY);
        if (pwmLeft > -MOTOR_MIN_PWM) pwmLeft = -MOTOR_MIN_PWM;

    } else if (error <= -0.8f) {
        // Rẽ Phải gắt (Mắt R1 hoặc R2 quét trúng line)
        // Bánh Trái tiến mạnh mẽ
        pwmLeft  = (int16_t)(basePwm + fabsf(turnPwm));
        pwmLeft  = constrain(pwmLeft, MOTOR_MIN_PWM, MAX_PWM);
        
        // Bánh Phải quay LÙI cực khỏe, mức PWM âm chỉ kém bánh trái đúng LINE_TURN_ASYMMETRY (~25 PWM)
        pwmRight = -(pwmLeft - LINE_TURN_ASYMMETRY);
        if (pwmRight > -MOTOR_MIN_PWM) pwmRight = -MOTOR_MIN_PWM;

    } else {
        // Đi thẳng hoặc lệch nhẹ ở giữa (Mắt C)
        pwmLeft  = (int16_t)(basePwm - turnPwm);
        pwmRight = (int16_t)(basePwm + turnPwm);

        // Đảm bảo không rơi vào deadzone dưới 160 khi đi thẳng
        if (pwmLeft > 0 && pwmLeft < MOTOR_MIN_PWM) pwmLeft = MOTOR_MIN_PWM;
        if (pwmRight > 0 && pwmRight < MOTOR_MIN_PWM) pwmRight = MOTOR_MIN_PWM;
    }

    pwmLeft  = constrain(pwmLeft,  -MAX_PWM, MAX_PWM);
    pwmRight = constrain(pwmRight, -MAX_PWM, MAX_PWM);

    result.wheelSpeeds[0] = pwmLeft;  // FL
    result.wheelSpeeds[1] = pwmRight; // FR
    result.wheelSpeeds[2] = pwmLeft;  // RL
    result.wheelSpeeds[3] = pwmRight; // RR

    return result;
}

String LineFollower::formatLineBits(uint8_t lineData) {
    String s = "[ ";
    for (int i = 4; i >= 0; i--) {
        s += (lineData & (1 << i)) ? "● " : "○ ";
    }
    s += "]";
    return s;
}
