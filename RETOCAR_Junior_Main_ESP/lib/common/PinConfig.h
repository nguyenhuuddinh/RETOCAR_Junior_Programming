/**
 * @file PinConfig.h
 * @brief Cấu hình chân GPIO cho DOIT ESP32 DEVKIT V1.
 *
 * Quy tắc:
 * - Tránh GPIO 6–11 (SPI Flash nội bộ).
 * - Tránh GPIO 1, 3 (UART0 Debug Serial).
 * - GPIO 34, 35, 36, 39 chỉ hỗ trợ INPUT (không có pull-up nội).
 * - Chỉnh lại pin theo PCB thực tế nếu cần.
 */

#ifndef PIN_CONFIG_H
#define PIN_CONFIG_H

// ═══════════════════════════════════════════════════════════════
//  MOTOR DRIVER — DRV8833 x2 (4 motor Mecanum)
//  Mỗi motor dùng 2 chân IN1, IN2 (đều là PWM)
// ═══════════════════════════════════════════════════════════════

// Front-Left
#define PIN_MOTOR_FL_IN1    33
#define PIN_MOTOR_FL_IN2    32

// Front-Right
#define PIN_MOTOR_FR_IN1    25
#define PIN_MOTOR_FR_IN2    26

// Rear-Left
#define PIN_MOTOR_RL_IN1    18
#define PIN_MOTOR_RL_IN2    19

// Rear-Right
#define PIN_MOTOR_RR_IN1    23
#define PIN_MOTOR_RR_IN2    13

// ═══════════════════════════════════════════════════════════════
//  IMU — MPU6050 (I2C)
// ═══════════════════════════════════════════════════════════════

#define PIN_IMU_SDA         21   // I2C Data
#define PIN_IMU_SCL         22   // I2C Clock

// ═══════════════════════════════════════════════════════════════
//  SIÊU ÂM — HC-SR04
// ═══════════════════════════════════════════════════════════════

#define PIN_US_TRIG          4   // Trigger (OUTPUT)
#define PIN_US_ECHO          2   // Echo    (INPUT — dùng ngắt)

// ═══════════════════════════════════════════════════════════════
//  SERVO — Quay cảm biến Siêu âm
// ═══════════════════════════════════════════════════════════════

#define PIN_SERVO            27  // RC Servo PWM (LEDC Channel 8)

// ═══════════════════════════════════════════════════════════════
//  BUZZER — Cảnh báo vật cản / Pin yếu (trên ESP32)
// ═══════════════════════════════════════════════════════════════

#define PIN_BUZZER           14  // Buzzer (Active LOW)

// ═══════════════════════════════════════════════════════════════
//  UART2 — Giao tiếp với STM32 Slave
// ═══════════════════════════════════════════════════════════════

#define PIN_UART2_TX        17   // UART2 TX → STM32 RX
#define PIN_UART2_RX        16   // UART2 RX ← STM32 TX

// ═══════════════════════════════════════════════════════════════
//  LEDC CHANNEL MAPPING (ESP32 Hardware Timer)
// ═══════════════════════════════════════════════════════════════

#define LEDC_CH_FL_IN1       0
#define LEDC_CH_FL_IN2       1
#define LEDC_CH_FR_IN1       2
#define LEDC_CH_FR_IN2       3
#define LEDC_CH_RL_IN1       4
#define LEDC_CH_RL_IN2       5
#define LEDC_CH_RR_IN1       6
#define LEDC_CH_RR_IN2       7

#define LEDC_CH_SERVO       12  // LEDC Channel cho Servo (Timer 2 low-speed, tránh xung đột motor)



#endif // PIN_CONFIG_H
