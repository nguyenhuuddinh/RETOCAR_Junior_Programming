/**
 * @file IMUDriver.cpp
 * @brief MPU6050 GyroZ — Thanh ghi trực tiếp (không DMP).
 *
 * Sprint 4: Viết lại hoàn toàn.
 *
 * Thanh ghi sử dụng:
 *   0x6B PWR_MGMT_1  → Wake + PLL X-Gyro
 *   0x6C PWR_MGMT_2  → Enable all sensors
 *   0x19 SMPLRT_DIV  → Sample Rate = 100Hz
 *   0x1A CONFIG      → DLPF BW=44Hz (lọc nhiễu motor)
 *   0x1B GYRO_CONFIG → ±500°/s (sensitivity = 65.5 LSB/°/s)
 *   0x75 WHO_AM_I    → Verify chip (phải = 0x68)
 *   0x47 GYRO_ZOUT_H → GyroZ byte cao
 *   0x48 GYRO_ZOUT_L → GyroZ byte thấp
 *
 * Thuật toán mỗi 10ms:
 *   raw = readGyroZRaw()
 *   gyroZ_dps = (raw - bias) / 65.5
 *   omega_fused = α×gyroZ + (1-α)×encOmega     (Complementary Filter)
 *   yaw += omega_fused × dt                     (tích phân Euler)
 *   wrap yaw về [-π, π]
 */

#include "IMUDriver.h"
#include "PinConfig.h"
#include "TuningConfig.h"

// ═══════════════════════════════════════════════════════════════
//  MPU6050 Register Addresses
// ═══════════════════════════════════════════════════════════════

#define MPU6050_ADDR        0x68    // I2C address (AD0 = GND)

#define REG_SMPLRT_DIV      0x19    // Sample Rate Divider
#define REG_CONFIG          0x1A    // DLPF Config
#define REG_GYRO_CONFIG     0x1B    // Gyro Full-Scale Range
#define REG_PWR_MGMT_1      0x6B    // Power Management 1
#define REG_PWR_MGMT_2      0x6C    // Power Management 2
#define REG_WHO_AM_I        0x75    // Device ID (should be 0x68)
#define REG_GYRO_ZOUT_H     0x47    // GyroZ High Byte
// REG_GYRO_ZOUT_L = 0x48 (đọc liên tiếp 2 bytes từ 0x47)

// ═══════════════════════════════════════════════════════════════
//  begin() — Khởi tạo 1 lần
// ═══════════════════════════════════════════════════════════════

bool IMUDriver::begin() {
    // Khởi tạo I2C với chân từ PinConfig.h
    Wire.begin(PIN_IMU_SDA, PIN_IMU_SCL);
    Wire.setClock(100000);     // 100kHz — chống nhiễu EMI từ motor 20kHz
    Wire.setTimeOut(10);       // 10ms timeout — tránh treo bus khi nhiễu

    // ─── Verify chip ───
    uint8_t whoAmI = readReg(REG_WHO_AM_I);
    if (whoAmI != 0x68) {
        Serial.printf("[IMU] WHO_AM_I = 0x%02X (expected 0x68) — NOT FOUND!\n", whoAmI);
        m_ready = false;
        return false;
    }
    Serial.println("[IMU] MPU6050 found (register mode).");

    // ─── Wake up + PLL X-Gyro clock (ổn định nhất) ───
    writeReg(REG_PWR_MGMT_1, 0x01);
    delay(10);   // Chờ clock ổn định

    // ─── Enable tất cả sensor ───
    writeReg(REG_PWR_MGMT_2, 0x00);

    // ─── Sample Rate = 1000 / (1 + SMPLRT_DIV) ───
    // IMU_SAMPLE_RATE_DIV = 9 → 1000/10 = 100Hz
    writeReg(REG_SMPLRT_DIV, IMU_SAMPLE_RATE_DIV);

    // ─── DLPF: Lọc tần số cao (nhiễu motor) ───
    // IMU_DLPF_MODE = 3 → Gyro BW = 44Hz, Delay = 4.9ms
    writeReg(REG_CONFIG, IMU_DLPF_MODE);

    // ─── Gyro Full-Scale: ±500°/s ───
    // FS_SEL = IMU_GYRO_FS = 1 → bits [4:3] = 01 → reg = 0x08
    writeReg(REG_GYRO_CONFIG, (uint8_t)(IMU_GYRO_FS << 3));

    // ─── Calibrate GyroZ bias (3 pha: warmup → collect → filter) ───
    Serial.println("[IMU] Calibrating... keep FLAT and STILL!");
    calibrate(IMU_CALIBRATION_SAMPLES);

    m_ready = true;
    Serial.printf("[IMU] Ready! GyroZ bias = %d raw\n", m_biasRaw);
    return true;
}

// ═══════════════════════════════════════════════════════════════
//  calibrate() — Tính bias GyroZ (xe đứng yên)
//
//  3 pha để đảm bảo bias chính xác:
//  1. WARMUP: Bỏ qua 50 mẫu đầu (MPU6050 PLL chưa ổn định)
//  2. COLLECT: Đọc N mẫu, loại bỏ mẫu lỗi I2C (raw = lastValid)
//  3. FILTER: Loại bỏ outlier (mẫu lệch > 2σ) rồi tính trung bình
//
//  QA [C6]: Chống division-by-zero nếu tất cả mẫu đều lỗi.
//  QA [W3]: Gọi trong setup() nên delay() an toàn.
// ═══════════════════════════════════════════════════════════════

void IMUDriver::calibrate(uint16_t samples) {
    // ─── Pha 1: WARMUP — Bỏ 50 mẫu đầu ───
    // MPU6050 cần ~500ms sau khi chuyển clock source (PLL X-Gyro)
    // để gyro output ổn định. Mẫu trong giai đoạn này thường bị spike.
    const uint16_t warmupCount = 50;
    Serial.printf("[IMU] Warmup: discarding %d samples...\n", warmupCount);
    for (uint16_t i = 0; i < warmupCount; i++) {
        readGyroZRaw();  // Đọc và bỏ
        delay(10);
    }

    // ─── Pha 2: COLLECT — Đọc mẫu, loại I2C error ───
    // Dùng mảng tạm trên stack (200 × 2 bytes = 400 bytes, OK cho setup)
    const uint16_t maxSamples = (samples > 500) ? 500 : samples;
    int16_t buf[500];  // Mảng tĩnh max 500 mẫu
    uint16_t validCount = 0;

    for (uint16_t i = 0; i < maxSamples; i++) {
        int16_t raw = readGyroZRaw();
        // Loại bỏ mẫu rõ ràng bất thường (raw = 0 hoặc -1 thường là I2C fail)
        // Giữ lại tất cả mẫu hợp lệ trong range ±500°/s (raw ≈ ±32750)
        if (raw != 0 || i == 0) {  // Cho phép raw=0 nếu là mẫu đầu tiên
            buf[validCount++] = raw;
        }
        delay(10);
    }

    // Fallback: Nếu quá ít mẫu hợp lệ, dùng phương pháp cũ
    if (validCount < 20) {
        Serial.println("[IMU] WARNING: Too few valid samples, using simple average");
        int32_t sum = 0;
        for (uint16_t i = 0; i < maxSamples; i++) {
            sum += readGyroZRaw();
            delay(10);
        }
        m_biasRaw = (int16_t)(sum / (int32_t)maxSamples);
        return;
    }

    // ─── Pha 3: FILTER — Loại outlier, tính trung bình ───
    // Bước 3a: Tính mean lần 1 (thô)
    int32_t sum1 = 0;
    for (uint16_t i = 0; i < validCount; i++) {
        sum1 += buf[i];
    }
    float mean1 = (float)sum1 / (float)validCount;

    // Bước 3b: Tính standard deviation
    float sumSq = 0.0f;
    for (uint16_t i = 0; i < validCount; i++) {
        float diff = (float)buf[i] - mean1;
        sumSq += diff * diff;
    }
    float stddev = sqrtf(sumSq / (float)validCount);

    // Bước 3c: Loại mẫu ngoài ±2σ, tính mean lần 2 (chính xác)
    int32_t sum2 = 0;
    uint16_t finalCount = 0;
    float threshold = (stddev > 1.0f) ? (2.0f * stddev) : 10.0f;  // Min threshold = 10 LSB

    for (uint16_t i = 0; i < validCount; i++) {
        if (fabsf((float)buf[i] - mean1) <= threshold) {
            sum2 += buf[i];
            finalCount++;
        }
    }

    if (finalCount > 0) {
        m_biasRaw = (int16_t)(sum2 / (int32_t)finalCount);
    } else {
        // Tất cả đều bị loại → dùng mean thô
        m_biasRaw = (int16_t)mean1;
    }

    Serial.printf("[IMU] Calibration: %d/%d samples used, stddev=%.1f, bias=%d\n",
                  finalCount, validCount, stddev, m_biasRaw);
}

// ═══════════════════════════════════════════════════════════════
//  readYaw() — Đọc GyroZ + Tích phân + Comp Filter + ZUPT
// ═══════════════════════════════════════════════════════════════

bool IMUDriver::readYaw(float &yawRad, float &yawDeg, float dt_s) {
    if (!m_ready) {
        yawRad = m_yawRad;
        yawDeg = m_yawDeg;
        return false;
    }

    // ─── Đọc GyroZ raw (2 bytes I2C, ~0.1ms, có retry + recovery) ───
    int16_t raw = readGyroZRaw();

    // ─── Chuyển đổi đơn vị ───
    // Sensitivity tại ±500°/s = 65.5 LSB/(°/s)
    float candidate_dps = (float)(raw - m_biasRaw) / IMU_GYRO_SENSITIVITY;

    // ─── Spike Rejection: Lọc giá trị vô lý do EMI ───
    // GyroZ ±500°/s range. Xe bình thường xoay < 200°/s
    // Nếu > 400°/s → gần như chắc chắn là rác từ I2C lỗi
    if (fabsf(candidate_dps) > 400.0f) {
        // Reject — giữ gyroZ cũ, không tích phân
        yawRad = m_yawRad;
        yawDeg = m_yawDeg;
        return true;
    }

    m_gyroZ_dps  = candidate_dps;
    m_gyroZ_rads = m_gyroZ_dps * (M_PI / 180.0f);

    // ─── ZUPT: Xe đứng yên → không tích phân (chống drift) ───
    if (m_zupt && fabsf(m_gyroZ_dps) < ZUPT_GYRO_THRESHOLD) {
        // Gyro gần 0 VÀ encoder xác nhận đứng yên → skip integration
        // yaw giữ nguyên giá trị cũ
    } else {
        // ─── Complementary Filter ───
        // Kết hợp GyroZ (chính xác ngắn hạn, drift dài hạn)
        // với Encoder omega (noise ngắn hạn, không drift dài hạn)
        //
        // omega_fused = α × gyroZ + (1-α) × encoderOmega
        // α = 0.98 → tin GyroZ 98%, Encoder 2%
        float omega_fused = COMP_FILTER_ALPHA * m_gyroZ_rads
                          + (1.0f - COMP_FILTER_ALPHA) * m_encoderOmega;

        // Tích phân Euler
        m_yawRad += omega_fused * dt_s;

        // Wrap [-π, π]
        while (m_yawRad >  M_PI) m_yawRad -= 2.0f * M_PI;
        while (m_yawRad < -M_PI) m_yawRad += 2.0f * M_PI;

        m_yawDeg = m_yawRad * (180.0f / M_PI);
    }

    // Output
    yawRad = m_yawRad;
    yawDeg = m_yawDeg;
    return true;
}

// ═══════════════════════════════════════════════════════════════
//  resetYaw() — Reset về 0
// ═══════════════════════════════════════════════════════════════

void IMUDriver::resetYaw() {
    m_yawRad = 0.0f;
    m_yawDeg = 0.0f;
}

// ═══════════════════════════════════════════════════════════════
//  I2C Register Helpers
// ═══════════════════════════════════════════════════════════════

void IMUDriver::writeReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

uint8_t IMUDriver::readReg(uint8_t reg) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);   // I2C restart (không stop)
    Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)1);
    return Wire.read();
}

int16_t IMUDriver::readGyroZRaw() {
    // Đọc 2 bytes từ REG_GYRO_ZOUT_H (0x47) + L (0x48)
    // 3 lớp bảo vệ: Return Check → Bus Recovery → Fallback
    //
    // I2C error suppression: Chỉ log mỗi 100 lỗi liên tiếp
    // để tránh spam Serial khi motor EMI gây lỗi liên tục.

    for (int attempt = 0; attempt < 2; attempt++) {
        // Lớp 1: Kiểm tra endTransmission
        Wire.beginTransmission(MPU6050_ADDR);
        Wire.write(REG_GYRO_ZOUT_H);
        uint8_t err = Wire.endTransmission(false);

        if (err != 0) {
            // I2C bus lỗi → thử recovery rồi retry
            recoverI2CBus();
            continue;
        }

        // Lớp 2: Kiểm tra số byte nhận được
        uint8_t count = Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)2);
        if (count != 2) {
            // Nhận thiếu byte → bus có thể stuck
            recoverI2CBus();
            continue;
        }

        // Đọc thành công
        int16_t raw = ((int16_t)Wire.read() << 8) | Wire.read();
        m_lastValidRaw = raw;
        if (m_consecutiveErrors > 0) {
            // Log khi phục hồi sau chuỗi lỗi
            if (m_consecutiveErrors >= 10) {
                Serial.printf("[IMU] I2C recovered after %d errors\n", m_consecutiveErrors);
            }
        }
        m_consecutiveErrors = 0;
        return raw;
    }

    // Cả 2 lần đều fail → dùng giá trị cũ (fallback)
    if (m_consecutiveErrors < 255) m_consecutiveErrors++;
    // Chỉ log mỗi 100 lỗi liên tiếp (tránh spam Serial)
    if (m_consecutiveErrors == 1 || m_consecutiveErrors == 10 || m_consecutiveErrors == 100) {
        Serial.printf("[IMU] I2C error x%d — using fallback raw=%d\n",
                      m_consecutiveErrors, m_lastValidRaw);
    }
    return m_lastValidRaw;
}

// ═══════════════════════════════════════════════════════════════
//  recoverI2CBus() — Phục hồi bus I2C bị stuck do EMI
//  Standard recovery: Toggle SCL 9 lần để giải phóng SDA
//  Tốn ~100µs — chấp nhận được trong chu kỳ 10ms (10000µs)
// ═══════════════════════════════════════════════════════════════

void IMUDriver::recoverI2CBus() {
    Wire.end();
    pinMode(PIN_IMU_SCL, OUTPUT);
    for (int i = 0; i < 9; i++) {
        digitalWrite(PIN_IMU_SCL, HIGH);
        delayMicroseconds(5);
        digitalWrite(PIN_IMU_SCL, LOW);
        delayMicroseconds(5);
    }
    digitalWrite(PIN_IMU_SCL, HIGH);
    Wire.begin(PIN_IMU_SDA, PIN_IMU_SCL);
    Wire.setClock(100000);
    Wire.setTimeOut(10);
}
