/**
 * @file BuzzerDriver.cpp
 * @brief Triển khai Buzzer non-blocking pattern trên ESP32.
 *
 * Dùng digitalWrite() thay vì tone() để tương thích ESP32.
 * Mỗi lần gọi update(), kiểm tra millis() xem đã tới lúc toggle chưa.
 * Thời gian thực thi: < 0.01ms — an toàn cho realtime loop.
 */

#include "BuzzerDriver.h"
#include "PinConfig.h"

// Bảng timing cho từng pattern (ms ON, ms OFF)
static const uint16_t PATTERN_TIMING[][2] = {
    {0,    0},     // BUZZER_OFF — không kêu
    {100,  100},   // EMERGENCY — kêu liên tục nhanh
    {200,  800},   // LOW_BAT   — kêu chậm nhịp nhàng
    {100,  0}      // BEEP_ONCE — 1 tiếng rồi tắt
};

void BuzzerDriver::begin() {
    pinMode(PIN_BUZZER, OUTPUT);
    digitalWrite(PIN_BUZZER, LOW);  // Tắt khi khởi tạo (Active HIGH)
    m_currentPattern = BUZZER_OFF;
    m_buzzerOn = false;
    m_beepDone = false;
}

void BuzzerDriver::setPattern(BuzzerPattern_t pattern) {
    // Tránh reset timer nếu pattern không đổi
    if (pattern == m_currentPattern) return;

    m_currentPattern = pattern;
    m_buzzerOn = false;
    m_beepDone = false;
    m_lastToggle_ms = millis();
    digitalWrite(PIN_BUZZER, LOW); // Tắt buzzer
}

void BuzzerDriver::update() {
    // Không làm gì nếu tắt hoặc beep đã xong
    if (m_currentPattern == BUZZER_OFF) return;
    if (m_currentPattern == BUZZER_PATTERN_BEEP_ONCE && m_beepDone) return;

    unsigned long now = millis();
    uint16_t onTime  = PATTERN_TIMING[m_currentPattern][0];
    uint16_t offTime = PATTERN_TIMING[m_currentPattern][1];
    unsigned long elapsed = now - m_lastToggle_ms;

    if (!m_buzzerOn) {
        // Đang OFF — kiểm tra đã đủ thời gian tắt chưa
        if (elapsed >= offTime) {
            m_buzzerOn = true;
            m_lastToggle_ms = now;
            digitalWrite(PIN_BUZZER, HIGH); // Bật (Active HIGH)
        }
    } else {
        // Đang ON — kiểm tra đã đủ thời gian kêu chưa
        if (elapsed >= onTime) {
            m_buzzerOn = false;
            m_lastToggle_ms = now;
            digitalWrite(PIN_BUZZER, LOW); // Tắt (Active HIGH)

            // BEEP_ONCE: kêu 1 lần rồi ngừng hẳn
            if (m_currentPattern == BUZZER_PATTERN_BEEP_ONCE) {
                m_beepDone = true;
            }
        }
    }
}

void BuzzerDriver::off() {
    m_currentPattern = BUZZER_OFF;
    m_buzzerOn = false;
    m_beepDone = false;
    digitalWrite(PIN_BUZZER, LOW); // Tắt (Active HIGH)
}
