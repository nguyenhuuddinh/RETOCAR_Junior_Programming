/**
 * @file MotorDriver.h
 * @brief Điều khiển 4 motor Mecanum qua 2 mạch DRV8833.
 *
 * Input:  Giá trị PWM đã có dấu (-255 → +255) cho từng bánh.
 * Output: Hardware PWM 20kHz 8-bit + GPIO Direction cho DRV8833.
 *
 * DRV8833 sử dụng 2 chân mỗi motor: DIR (hướng) + PWM (tốc độ).
 * Mảng motorDirection[] trong TuningConfig.h cho phép đảo chiều
 * từng bánh mà không cần sửa dây phần cứng.
 */

#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include <Arduino.h>

class MotorDriver {
public:
    /**
     * @brief Khởi tạo LEDC PWM 20kHz 8-bit cho 4 motor.
     * Phải gọi 1 lần trong setup() trước khi dùng.
     */
    void begin();

    /**
     * @brief Đặt PWM cho 4 motor cùng lúc (có dấu).
     * @param pwmFL PWM Front-Left  (-255 → +255)
     * @param pwmFR PWM Front-Right (-255 → +255)
     * @param pwmRL PWM Rear-Left   (-255 → +255)
     * @param pwmRR PWM Rear-Right  (-255 → +255)
     *
     * Giá trị dương = tiến, âm = lùi. Tự động áp dụng motorDirection[].
     */
    void setMotors(int16_t pwmFL, int16_t pwmFR, int16_t pwmRL, int16_t pwmRR);

    /**
     * @brief Dừng tất cả motor ngay lập tức (PWM = 0).
     */
    void stopAll();

private:
    /**
     * @brief Xuất PWM cho 1 motor.
     * @param chIN1       LEDC channel cho chân IN1
     * @param chIN2       LEDC channel cho chân IN2
     * @param pwmValue    PWM đã có dấu (-255 → +255)
     * @param motorDir    Hệ số hướng lắp (1 hoặc -1) từ TuningConfig
     */
    void setSingleMotor(uint8_t chIN1, uint8_t chIN2,
                        int16_t pwmValue, int8_t motorDir);
};

#endif // MOTOR_DRIVER_H
