/**
 * @file BuzzerDriver.h
 * @brief Điều khiển Buzzer trên ESP32 — Non-blocking pattern beep.
 *
 * Buzzer kêu theo pattern (vd: Emergency = liên tục, LowBat = 2 tiếng ngắt quãng).
 * Không dùng delay() — sử dụng millis() để non-blocking.
 * Chạy trên cả Core 0 và Core 1 (không block Task_Control).
 */

#ifndef BUZZER_DRIVER_H
#define BUZZER_DRIVER_H

#include <Arduino.h>

// Pattern Buzzer (đơn vị: ms bật / ms tắt)
typedef enum {
    BUZZER_OFF = 0,            // Tắt hoàn toàn
    BUZZER_PATTERN_EMERGENCY,  // Liên tục: 100ms ON / 100ms OFF
    BUZZER_PATTERN_LOW_BAT,    // Chậm: 200ms ON / 800ms OFF
    BUZZER_PATTERN_BEEP_ONCE   // 1 tiếng beep 100ms rồi tắt
} BuzzerPattern_t;

class BuzzerDriver {
public:
    /**
     * @brief Khởi tạo Buzzer GPIO.
     * Phải gọi 1 lần trong setup().
     */
    void begin();

    /**
     * @brief Đặt pattern buzzer (non-blocking).
     * @param pattern Kiểu kêu (xem BuzzerPattern_t)
     *
     * Gọi nhiều lần cùng pattern không gây side effect.
     */
    void setPattern(BuzzerPattern_t pattern);

    /**
     * @brief Cập nhật trạng thái buzzer — gọi mỗi vòng lặp Task.
     *
     * Hàm này kiểm tra millis() để bật/tắt buzzer theo pattern.
     * Không blocking, thời gian thực thi < 0.01ms.
     */
    void update();

    /**
     * @brief Tắt buzzer ngay lập tức.
     */
    void off();

private:
    BuzzerPattern_t m_currentPattern = BUZZER_OFF;
    bool m_buzzerOn = false;             // Trạng thái hiện tại (ON/OFF)
    unsigned long m_lastToggle_ms = 0;   // Thời điểm toggle gần nhất
    bool m_beepDone = false;             // Cho pattern BEEP_ONCE
};

#endif // BUZZER_DRIVER_H
