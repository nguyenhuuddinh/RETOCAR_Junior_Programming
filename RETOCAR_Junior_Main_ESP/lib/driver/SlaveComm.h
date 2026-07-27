/**
 * @file SlaveComm.h
 * @brief Giao tiếp UART2 2 chiều với STM32 Slave Board.
 *
 * Protocol (Phiên bản int32 — Reverted):
 * ┌─────────────────────────────────────────────────────────┐
 * │ Slave → Master (Telemetry, mỗi 10-20ms):               │
 * │ [0xAA] [Enc_FL(4)] [Enc_FR(4)] [Enc_RL(4)]             │
 * │ [Enc_RR(4)] [Line(1)] [Bat(2)] [CRC8]                  │
 * │ Tổng: 21 bytes                                          │
 * ├─────────────────────────────────────────────────────────┤
 * │ Master → Slave (Command, khi có thay đổi):              │
 * │ [0x55] [ledStatus(1)] [systemConfig(1)] [CRC8]          │
 * │ Tổng: 4 bytes                                           │
 * └─────────────────────────────────────────────────────────┘
 *
 * CRC8: Polynomial 0x07, Initial 0x00 (CRC-8/CCITT)
 *       Tính trên Header + Payload (36 bytes cho Tele, 3 bytes cho Cmd).
 * Ring Buffer: Tránh mất byte khi CPU bận xử lý gói trước.
 *
 * Gọi begin() trong setup(), processIncoming() mỗi 10ms.
 */

#ifndef SLAVE_COMM_H
#define SLAVE_COMM_H

#include <Arduino.h>
#include "DataStructs.h"

// Biến debug đếm tổng bytes UART nhận — định nghĩa trong SlaveComm.cpp
extern volatile uint32_t g_debug_rx_bytes;

// ─── Protocol Constants ──────────────────────────────────

#define UART_HEADER_SLAVE_TO_MASTER   0xAA   // Header gói telemetry từ STM32
#define UART_HEADER_MASTER_TO_SLAVE   0x55   // Header gói command tới STM32

#define SLAVE_PAYLOAD_SIZE     19   // 4×int32_t(16) + uint8_t(1) + uint16_t(2)
#define SLAVE_PACKET_SIZE      21   // Header(1) + Payload(19) + CRC(1)
#define MASTER_PAYLOAD_SIZE     2   // ledStatus(1) + systemConfig(1)
#define MASTER_PACKET_SIZE      4   // Header(1) + Payload(2) + CRC(1)

// Ring Buffer lớn gấp 3 lần gói lớn nhất — tránh overflow khi CPU bận
#define UART_RX_RING_SIZE     128

// ─── Parsed Telemetry từ STM32 ──────────────────────────

typedef struct {
    int32_t  encoder_fl;     // Encoder tích lũy (tiến +, lùi −) - 4 bytes
    int32_t  encoder_fr;
    int32_t  encoder_rl;
    int32_t  encoder_rr;
    uint8_t  lineData;       // Trạng thái 5 mắt dò line
    uint16_t battery_mv;     // Điện áp pin (mV)
    bool     valid;          // Gói cuối cùng có CRC OK không?
} SlaveTelemetry_t;

// ─── Parser State Machine ───────────────────────────────

typedef enum {
    PARSE_WAIT_HEADER = 0,   // Chờ byte 0xAA
    PARSE_READ_PAYLOAD,      // Đọc payload bytes (19 bytes cố định)
    PARSE_CHECK_CRC          // Kiểm tra CRC8
} ParseState_t;

class SlaveComm {
public:
    /**
     * @brief Khởi tạo UART2 (115200, 8N1).
     * Gọi 1 lần trong setup().
     */
    void begin();

    /**
     * @brief Đọc tất cả byte từ UART RX → parse FSM → cập nhật telemetry.
     *
     * Gọi mỗi 10ms trong Task_Comm_Slave (Core 0).
     * Non-blocking — đọc hết buffer rồi return ngay.
     *
     * @return true nếu nhận được ít nhất 1 gói hợp lệ.
     */
    bool processIncoming();

    /**
     * @brief Gửi SlaveCommand (LED, blinker) xuống STM32.
     * @param cmd Lệnh cần gửi (LED R/G/B, blinker).
     *
     * Chỉ gửi khi có thay đổi so với lần gửi trước (tiết kiệm bandwidth).
     */
    void sendCommand(const SlaveCommand_t &cmd);

    /**
     * @brief Lấy telemetry đã parse (copy an toàn).
     * @return SlaveTelemetry_t mới nhất.
     */
    SlaveTelemetry_t getTelemetry() const { return m_telemetry; }

    /** @brief UART đã nhận dữ liệu gần đây? (kiểm tra timeout) */
    bool isConnected() const;

    /** @brief Số gói CRC OK liên tiếp (dùng cho reconnect logic). */
    uint8_t getConsecutiveOkCount() const { return m_consecutiveOk; }

private:
    // Ring Buffer
    uint8_t  m_rxRing[UART_RX_RING_SIZE] = {};
    uint16_t m_rxHead = 0;      // Vị trí ghi (ISR/available)
    uint16_t m_rxTail = 0;      // Vị trí đọc (parser)

    // Parser FSM
    ParseState_t m_parseState = PARSE_WAIT_HEADER;
    uint8_t  m_payloadBuf[SLAVE_PAYLOAD_SIZE] = {};
    uint8_t  m_payloadIdx  = 0;
    uint8_t  m_expectedLen = 0;

    // Kết quả
    SlaveTelemetry_t m_telemetry = {};
    unsigned long    m_lastRxTime_ms = 0;     // millis() lần nhận gói OK gần nhất
    uint8_t          m_consecutiveOk = 0;     // Đếm gói OK liên tiếp (max 255)

    // Lệnh cuối cùng đã gửi — dùng để so sánh tránh gửi trùng
    SlaveCommand_t   m_lastSentCmd = {};
    bool             m_firstSend = true;      // Luôn gửi lần đầu

    // ─── Private methods ────────────────────────────────────

    /** @brief Đẩy 1 byte vào ring buffer. */
    void ringPush(uint8_t byte);

    /** @brief Lấy 1 byte từ ring buffer. Trả false nếu rỗng. */
    bool ringPop(uint8_t &byte);

    /** @brief Số byte sẵn sàng trong ring buffer. */
    uint16_t ringAvailable() const;

    /** @brief Parser FSM — xử lý 1 byte, return true nếu xong 1 gói OK. */
    bool parseByte(uint8_t byte);

    /** @brief Decode payload → SlaveTelemetry_t. */
    void decodePayload();

    /**
     * @brief Tính CRC8 (polynomial 0x07, init 0x00).
     * @param data Mảng byte cần tính CRC.
     * @param len  Số byte.
     * @return CRC8 1 byte.
     */
    static uint8_t calcCRC8(const uint8_t *data, uint8_t len);
};

#endif // SLAVE_COMM_H
