/**
 * @file SlaveComm.cpp
 * @brief Triển khai giao tiếp UART2 với STM32 — FSM parser + Ring Buffer.
 *
 * Luồng RX (nhận từ STM32):
 * 1. processIncoming() đọc hết Serial2.available() → ring buffer
 * 2. Lấy từng byte từ ring → đưa vào FSM parser
 * 3. FSM: WAIT_HEADER → READ_PAYLOAD → CHECK_CRC
 * 4. CRC OK → decode payload → cập nhật m_telemetry
 *
 * Luồng TX (gửi xuống STM32):
 * 1. sendCommand() so sánh với lệnh trước
 * 2. Chỉ gửi nếu có thay đổi (tiết kiệm bandwidth)
 * 3. Đóng gói: [0x55][ledStatus][systemConfig][CRC8]
 *
 * CRC8 Polynomial: 0x07 (CRC-8/CCITT), init = 0x00.
 * CRC tính trên Header + Payload (bao gồm cả byte Header).
 */

#include "SlaveComm.h"
#include "PinConfig.h"
#include "TuningConfig.h"

// ═══════════════════════════════════════════════════════════════
//  begin() — Khởi tạo UART2
// ═══════════════════════════════════════════════════════════════

void SlaveComm::begin() {
    Serial2.begin(115200, SERIAL_8N1, PIN_UART2_RX, PIN_UART2_TX);

    m_parseState = PARSE_WAIT_HEADER;
    m_payloadIdx = 0;
    m_lastRxTime_ms = millis();
    m_consecutiveOk = 0;
    m_firstSend = true;

    Serial.println("[UART] SlaveComm UART2 ready (115200 8N1).");
}

// ═══════════════════════════════════════════════════════════════
//  processIncoming() — Đọc + Parse
// ═══════════════════════════════════════════════════════════════

// Biến toàn cục (tạm thời) để debug UART RX
volatile uint32_t g_debug_rx_bytes = 0;

bool SlaveComm::processIncoming() {
    // 1. Đọc hết byte từ Serial2 hardware buffer → ring buffer
    while (Serial2.available()) {
        uint8_t byte = Serial2.read();
        ringPush(byte);
        g_debug_rx_bytes++; // Đếm số byte nhận được
    }

    // 2. Lấy từng byte từ ring → FSM parser
    bool gotValidPacket = false;
    uint8_t byte;
    while (ringPop(byte)) {
        if (parseByte(byte)) {
            gotValidPacket = true;
        }
    }

    return gotValidPacket;
}

// ═══════════════════════════════════════════════════════════════
//  sendCommand() — Gửi lệnh xuống STM32
// ═══════════════════════════════════════════════════════════════

void SlaveComm::sendCommand(const SlaveCommand_t &cmd) {
    // So sánh với lệnh trước — chỉ gửi khi có thay đổi
    if (!m_firstSend &&
        cmd.ledStatus    == m_lastSentCmd.ledStatus &&
        cmd.systemConfig == m_lastSentCmd.systemConfig) {
        return;  // Không thay đổi → không gửi
    }

    // Đóng gói: [Header(0x55)][ledStatus][systemConfig][CRC8]
    uint8_t packet[MASTER_PACKET_SIZE];
    packet[0] = UART_HEADER_MASTER_TO_SLAVE;  // 0x55
    packet[1] = cmd.ledStatus;
    packet[2] = cmd.systemConfig;
    
    // STM32 tính CRC trên 3 bytes (Header + Payload)
    packet[3] = calcCRC8(packet, 3);

    Serial2.write(packet, MASTER_PACKET_SIZE);

    m_lastSentCmd = cmd;
    m_firstSend = false;
}

// ═══════════════════════════════════════════════════════════════
//  isConnected() — Kiểm tra timeout
// ═══════════════════════════════════════════════════════════════

bool SlaveComm::isConnected() const {
    return (millis() - m_lastRxTime_ms) < UART_TIMEOUT_MS;
}

// ═══════════════════════════════════════════════════════════════
//  Ring Buffer (FIFO)
// ═══════════════════════════════════════════════════════════════

void SlaveComm::ringPush(uint8_t byte) {
    uint16_t nextHead = (m_rxHead + 1) % UART_RX_RING_SIZE;

    // Nếu ring đầy → ghi đè byte cũ nhất (tránh mất byte mới)
    if (nextHead == m_rxTail) {
        m_rxTail = (m_rxTail + 1) % UART_RX_RING_SIZE;
    }

    m_rxRing[m_rxHead] = byte;
    m_rxHead = nextHead;
}

bool SlaveComm::ringPop(uint8_t &byte) {
    if (m_rxTail == m_rxHead) return false;  // Rỗng

    byte = m_rxRing[m_rxTail];
    m_rxTail = (m_rxTail + 1) % UART_RX_RING_SIZE;
    return true;
}

uint16_t SlaveComm::ringAvailable() const {
    return (m_rxHead - m_rxTail + UART_RX_RING_SIZE) % UART_RX_RING_SIZE;
}

// ═══════════════════════════════════════════════════════════════
//  Parser FSM — Xử lý từng byte
// ═══════════════════════════════════════════════════════════════

bool SlaveComm::parseByte(uint8_t byte) {
    switch (m_parseState) {

    case PARSE_WAIT_HEADER:
        if (byte == UART_HEADER_SLAVE_TO_MASTER) {
            m_payloadIdx = 0;
            m_expectedLen = SLAVE_PAYLOAD_SIZE; // 19 bytes (4×int32 + line + bat)
            m_parseState = PARSE_READ_PAYLOAD;
        }
        // Byte khác → bỏ qua, tiếp tục chờ header
        return false;

    case PARSE_READ_PAYLOAD:
        m_payloadBuf[m_payloadIdx++] = byte;

        if (m_payloadIdx >= m_expectedLen) {
            m_parseState = PARSE_CHECK_CRC;
        }
        return false;

    case PARSE_CHECK_CRC: {
        // STM32 tính CRC trên 20 bytes (Header + Payload)
        uint8_t crcBuf[SLAVE_PAYLOAD_SIZE + 1]; // 20 bytes
        crcBuf[0] = UART_HEADER_SLAVE_TO_MASTER;
        memcpy(&crcBuf[1], m_payloadBuf, m_expectedLen);
        
        uint8_t calcCrc = calcCRC8(crcBuf, m_expectedLen + 1);

        m_parseState = PARSE_WAIT_HEADER;  // Reset FSM cho gói tiếp theo

        if (calcCrc == byte) {
            // CRC OK → decode + cập nhật telemetry
            decodePayload();
            m_lastRxTime_ms = millis();

            // Đếm gói OK liên tiếp (dùng cho reconnect logic)
            if (m_consecutiveOk < 255) m_consecutiveOk++;

            return true;  // Nhận thành công 1 gói
        } else {
            // CRC sai → gói lỗi, reset bộ đếm liên tiếp
            m_consecutiveOk = 0;
            m_telemetry.valid = false;
            return false;
        }
    }

    default:
        m_parseState = PARSE_WAIT_HEADER;
        return false;
    }
}

// ═══════════════════════════════════════════════════════════════
//  decodePayload() — Giải mã payload → SlaveTelemetry_t
// ═══════════════════════════════════════════════════════════════

void SlaveComm::decodePayload() {
    // Payload layout (19 bytes) — Phiên bản int32:
    // [0..3]   int32_t encoder_fl (little-endian)
    // [4..7]   int32_t encoder_fr
    // [8..11]  int32_t encoder_rl
    // [12..15] int32_t encoder_rr
    // [16]     uint8_t lineData
    // [17..18] uint16_t battery_mv (little-endian)

    int32_t raw_fl, raw_fr, raw_rl, raw_rr;
    memcpy(&raw_fl, &m_payloadBuf[0],  sizeof(int32_t));
    memcpy(&raw_fr, &m_payloadBuf[4],  sizeof(int32_t));
    memcpy(&raw_rl, &m_payloadBuf[8],  sizeof(int32_t));
    memcpy(&raw_rr, &m_payloadBuf[12], sizeof(int32_t));

    // Áp dụng ENCODER_DIR (xử lý ngược chiều do cấu trúc nối dây phần cứng)
    m_telemetry.encoder_fl = raw_fl * ENCODER_DIR_FL;
    m_telemetry.encoder_fr = raw_fr * ENCODER_DIR_FR;
    m_telemetry.encoder_rl = raw_rl * ENCODER_DIR_RL;
    m_telemetry.encoder_rr = raw_rr * ENCODER_DIR_RR;

    uint8_t rawLine = m_payloadBuf[16];
    
    // Đảo thứ tự 5 bit của cảm biến Line:
    // Vì STM32 gửi 00011 cho 2 mắt trái, điều đó có nghĩa là Bit 0, 1 là mắt trái.
    // Tuy nhiên theo logic hệ thống, bit 4 (MSB) nên là mắt trái ngoài cùng, bit 0 (LSB) là phải ngoài cùng.
    uint8_t reversedLine = 0;
    for(int i = 0; i < 5; i++) {
        if(rawLine & (1 << i)) {
            reversedLine |= (1 << (4 - i));
        }
    }
    m_telemetry.lineData = reversedLine;

    memcpy(&m_telemetry.battery_mv, &m_payloadBuf[17], sizeof(uint16_t));

    m_telemetry.valid = true;
}

// ═══════════════════════════════════════════════════════════════
//  CRC8 — Polynomial 0x07, init 0x00
// ═══════════════════════════════════════════════════════════════

uint8_t SlaveComm::calcCRC8(const uint8_t *data, uint8_t len) {
    uint8_t crc = 0x00;

    for (uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; bit++) {
            if (crc & 0x80) {
                crc = (crc << 1) ^ 0x07;
            } else {
                crc <<= 1;
            }
        }
    }

    return crc;
}
