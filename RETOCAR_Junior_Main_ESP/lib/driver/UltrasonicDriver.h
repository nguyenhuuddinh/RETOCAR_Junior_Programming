/**
 * @file UltrasonicDriver.h
 * @brief Đo khoảng cách HC-SR04 + Median Filter + Servo quét trái/phải.
 *
 * Median Filter 5 mẫu: loại bỏ spike (giá trị nhiễu đột biến)
 * mà không gây độ trễ như Moving Average.
 *
 * Servo quét: Khi phát hiện vật cản phía trước, quét sang
 * trái/phải để tìm hướng thoát, rồi quay lại center.
 *
 * Không dùng delay() — hoàn toàn non-blocking.
 */

#ifndef ULTRASONIC_DRIVER_H
#define ULTRASONIC_DRIVER_H

#include <Arduino.h>

// Số mẫu cho Median Filter (lẻ để lấy giá trị giữa)
#define US_MEDIAN_SIZE    5

// Giá trị tối đa hợp lệ — bỏ qua đo > 400cm (out of range)
#define US_MAX_RANGE_CM   400.0f

// Timeout cho pulseIn (microseconds) — 400cm ≈ 23200us
#define US_PULSE_TIMEOUT_US  24000UL

class UltrasonicDriver {
public:
    /**
     * @brief Khởi tạo GPIO TRIG/ECHO + Servo PWM.
     * Gọi 1 lần trong setup().
     */
    void begin();

    /**
     * @brief Đo 1 lần khoảng cách (non-blocking style).
     * @return Khoảng cách đã lọc Median (cm), hoặc US_MAX_RANGE_CM nếu lỗi.
     *
     * Gọi mỗi 10ms trong Task_Control.
     * Dùng pulseIn() — block tối đa ~24ms nếu không có echo.
     * Trong thực tế vật cản < 4m thì < 2ms.
     */
    float measureFiltered_cm();

    /**
     * @brief Đặt góc Servo (non-blocking — chỉ ghi PWM, không chờ).
     * @param angleDeg Góc mong muốn (0–180 độ).
     */
    void setServoAngle(uint8_t angleDeg);

    /** @brief Quay servo về chính giữa (90°). */
    void servoCenter();

private:
    float m_buffer[US_MEDIAN_SIZE] = {};  // Bộ đệm mẫu cho Median
    uint8_t m_bufIndex = 0;               // Chỉ số mẫu tiếp theo
    bool m_bufferFull = false;            // Đã thu đủ 5 mẫu chưa

    /**
     * @brief Đo 1 lần thô (TRIG → ECHO → microseconds → cm).
     * @return Khoảng cách thô (cm), US_MAX_RANGE_CM nếu timeout.
     */
    float measureRaw_cm();

    /**
     * @brief Tính Median từ m_buffer[].
     * @return Giá trị giữa sau khi sắp xếp.
     *
     * Copy ra mảng tạm rồi insertion sort — O(n²) nhưng n=5
     * nên cực nhanh (< 0.01ms).
     */
    float computeMedian();
};

#endif // ULTRASONIC_DRIVER_H
