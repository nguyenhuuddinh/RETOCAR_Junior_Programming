/**
 * Sử dụng ESP32 LEDC (Hardware PWM) ở 20kHz 8-bit cho TẤT CẢ chân IN.
 * Fast Decay mode (cách đơn giản):
 * - Tiến: IN1 = PWM, IN2 = 0
 * - Lùi:  IN1 = 0,   IN2 = PWM
 * - Dừng: IN1 = 0,   IN2 = 0
 */

#include "MotorDriver.h"
#include "PinConfig.h"
#include "TuningConfig.h"

void MotorDriver::begin() {
    // Cấu hình LEDC PWM 20kHz 8-bit cho 8 kênh motor
    ledcSetup(LEDC_CH_FL_IN1, PWM_FREQUENCY, PWM_RESOLUTION);
    ledcSetup(LEDC_CH_FL_IN2, PWM_FREQUENCY, PWM_RESOLUTION);
    ledcSetup(LEDC_CH_FR_IN1, PWM_FREQUENCY, PWM_RESOLUTION);
    ledcSetup(LEDC_CH_FR_IN2, PWM_FREQUENCY, PWM_RESOLUTION);
    ledcSetup(LEDC_CH_RL_IN1, PWM_FREQUENCY, PWM_RESOLUTION);
    ledcSetup(LEDC_CH_RL_IN2, PWM_FREQUENCY, PWM_RESOLUTION);
    ledcSetup(LEDC_CH_RR_IN1, PWM_FREQUENCY, PWM_RESOLUTION);
    ledcSetup(LEDC_CH_RR_IN2, PWM_FREQUENCY, PWM_RESOLUTION);

    // Gắn kênh LEDC vào chân GPIO tương ứng
    ledcAttachPin(PIN_MOTOR_FL_IN1, LEDC_CH_FL_IN1);
    ledcAttachPin(PIN_MOTOR_FL_IN2, LEDC_CH_FL_IN2);
    ledcAttachPin(PIN_MOTOR_FR_IN1, LEDC_CH_FR_IN1);
    ledcAttachPin(PIN_MOTOR_FR_IN2, LEDC_CH_FR_IN2);
    ledcAttachPin(PIN_MOTOR_RL_IN1, LEDC_CH_RL_IN1);
    ledcAttachPin(PIN_MOTOR_RL_IN2, LEDC_CH_RL_IN2);
    ledcAttachPin(PIN_MOTOR_RR_IN1, LEDC_CH_RR_IN1);
    ledcAttachPin(PIN_MOTOR_RR_IN2, LEDC_CH_RR_IN2);

    // Đảm bảo motor đứng yên khi khởi tạo
    stopAll();
}

void MotorDriver::setMotors(int16_t pwmFL, int16_t pwmFR,
                             int16_t pwmRL, int16_t pwmRR) {
    setSingleMotor(LEDC_CH_FL_IN1, LEDC_CH_FL_IN2, pwmFL, MOTOR_DIR_FL);
    setSingleMotor(LEDC_CH_FR_IN1, LEDC_CH_FR_IN2, pwmFR, MOTOR_DIR_FR);
    setSingleMotor(LEDC_CH_RL_IN1, LEDC_CH_RL_IN2, pwmRL, MOTOR_DIR_RL);
    setSingleMotor(LEDC_CH_RR_IN1, LEDC_CH_RR_IN2, pwmRR, MOTOR_DIR_RR);
}

void MotorDriver::stopAll() {
    ledcWrite(LEDC_CH_FL_IN1, 0); ledcWrite(LEDC_CH_FL_IN2, 0);
    ledcWrite(LEDC_CH_FR_IN1, 0); ledcWrite(LEDC_CH_FR_IN2, 0);
    ledcWrite(LEDC_CH_RL_IN1, 0); ledcWrite(LEDC_CH_RL_IN2, 0);
    ledcWrite(LEDC_CH_RR_IN1, 0); ledcWrite(LEDC_CH_RR_IN2, 0);
}

void MotorDriver::setSingleMotor(uint8_t chIN1, uint8_t chIN2,
                                  int16_t pwmValue, int8_t motorDir) {
    // Áp dụng hệ số hướng lắp — đảo chiều nếu motorDir = -1
    int16_t adjustedPwm = pwmValue * motorDir;

    // Giới hạn an toàn tuyệt đối (constrain)
    adjustedPwm = constrain(adjustedPwm, -MAX_PWM, MAX_PWM);

    if (adjustedPwm > 0) {
        // Tiến: IN1 = PWM, IN2 = 0
        ledcWrite(chIN1, (uint8_t)adjustedPwm);
        ledcWrite(chIN2, 0);
    } else if (adjustedPwm < 0) {
        // Lùi: IN1 = 0, IN2 = PWM
        ledcWrite(chIN1, 0);
        ledcWrite(chIN2, (uint8_t)(-adjustedPwm));
    } else {
        // Dừng: cả 2 chân LOW
        ledcWrite(chIN1, 0);
        ledcWrite(chIN2, 0);
    }
}

