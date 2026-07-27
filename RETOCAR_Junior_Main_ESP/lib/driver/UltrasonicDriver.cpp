/**
 * @file UltrasonicDriver.cpp
 * @brief Triển khai HC-SR04 + Median Filter 5 mẫu + Servo quét.
 *
 * Quy trình đo 1 lần:
 * 1. TRIG HIGH 10μs → phát sóng siêu âm
 * 2. Đo thời gian ECHO HIGH (μs)
 * 3. Tính khoảng cách: distance = duration / 58.0 (cm)
 * 4. Lưu vào ring buffer → tính Median
 *
 * Servo dùng LEDC PWM (channel 8) thay vì thư viện Servo
 * để tránh xung đột timer với MotorDriver.
 */

#include "UltrasonicDriver.h"
#include "PinConfig.h"
#include "TuningConfig.h"

// LEDC config cho Servo: 50Hz (chu kỳ 20ms), 16-bit resolution
#define SERVO_PWM_FREQ      50
#define SERVO_PWM_BITS      16
// 16-bit: 0–65535. Servo chuẩn: 500μs (0°) → 2500μs (180°)
// Duty = pulse_us / 20000 * 65535
#define SERVO_MIN_DUTY      1638    // 500μs / 20000μs * 65535 ≈ 1638
#define SERVO_MAX_DUTY      8192    // 2500μs / 20000μs * 65535 ≈ 8192

void UltrasonicDriver::begin() {
    // GPIO cho HC-SR04
    pinMode(PIN_US_TRIG, OUTPUT);
    pinMode(PIN_US_ECHO, INPUT);
    digitalWrite(PIN_US_TRIG, LOW);

    // Servo PWM trên LEDC channel 8 (tách riêng timer với motor)
    ledcSetup(LEDC_CH_SERVO, SERVO_PWM_FREQ, SERVO_PWM_BITS);
    ledcAttachPin(PIN_SERVO, LEDC_CH_SERVO);

    // Quay servo về giữa khi khởi tạo
    servoCenter();

    // Khởi tạo buffer với giá trị mặc định (tránh Median bị rác)
    for (uint8_t i = 0; i < US_MEDIAN_SIZE; i++) {
        m_buffer[i] = US_MAX_RANGE_CM;
    }

    Serial.println("[US] HC-SR04 + Servo ready.");
}

float UltrasonicDriver::measureFiltered_cm() {
    // Đo 1 mẫu thô → đưa vào ring buffer
    float raw = measureRaw_cm();
    m_buffer[m_bufIndex] = raw;
    m_bufIndex++;

    if (m_bufIndex >= US_MEDIAN_SIZE) {
        m_bufIndex = 0;
        m_bufferFull = true;
    }

    // Chờ đủ 5 mẫu mới bật Median (tránh Median từ giá trị mặc định)
    if (!m_bufferFull) return raw;

    return computeMedian();
}

void UltrasonicDriver::setServoAngle(uint8_t angleDeg) {
    // Giới hạn 0–180°
    if (angleDeg > 180) angleDeg = 180;

    // Map tuyến tính: 0° → SERVO_MIN_DUTY, 180° → SERVO_MAX_DUTY
    uint32_t duty = SERVO_MIN_DUTY
                  + (uint32_t)(angleDeg) * (SERVO_MAX_DUTY - SERVO_MIN_DUTY) / 180;
    ledcWrite(LEDC_CH_SERVO, duty);
}

void UltrasonicDriver::servoCenter() {
    setServoAngle(SERVO_CENTER_DEG);
}

// ─── Private ────────────────────────────────────────────────

float UltrasonicDriver::measureRaw_cm() {
    // Phát xung TRIG 10μs
    digitalWrite(PIN_US_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_US_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_US_TRIG, LOW);

    // Đo thời gian ECHO HIGH (μs)
    unsigned long duration_us = pulseIn(PIN_US_ECHO, HIGH, US_PULSE_TIMEOUT_US);

    // Timeout → trả về max range
    if (duration_us == 0) return US_MAX_RANGE_CM;

    // Công thức: khoảng cách (cm) = thời gian (μs) / 58
    // (tốc độ âm thanh 343m/s, đi-về nên chia 2 → 1cm ≈ 58μs)
    float distance_cm = (float)duration_us / 58.0f;

    // Loại bỏ giá trị ngoài phạm vi hợp lệ
    if (distance_cm > US_MAX_RANGE_CM) distance_cm = US_MAX_RANGE_CM;

    return distance_cm;
}

float UltrasonicDriver::computeMedian() {
    // Copy ra mảng tạm — không thay đổi ring buffer gốc
    float sorted[US_MEDIAN_SIZE];
    for (uint8_t i = 0; i < US_MEDIAN_SIZE; i++) {
        sorted[i] = m_buffer[i];
    }

    // Insertion sort — O(n²) nhưng n=5 nên cực nhanh
    for (uint8_t i = 1; i < US_MEDIAN_SIZE; i++) {
        float key = sorted[i];
        int8_t j = i - 1;
        while (j >= 0 && sorted[j] > key) {
            sorted[j + 1] = sorted[j];
            j--;
        }
        sorted[j + 1] = key;
    }

    // Trả về giá trị giữa (index 2 khi n=5)
    return sorted[US_MEDIAN_SIZE / 2];
}
