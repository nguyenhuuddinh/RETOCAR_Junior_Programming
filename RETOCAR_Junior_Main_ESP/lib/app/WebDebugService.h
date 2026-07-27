/**
 * @file WebDebugService.h
 * @brief Web Debug Service — WiFi AP + AsyncWebServer + WebSocket.
 *
 * Chức năng:
 * - WiFi AP mode: SSID "RETOCAR_Junior", password "12345678"
 * - Trang HTML5 Joystick (PROGMEM) tại 192.168.4.1
 * - WebSocket /ws: nhận lệnh JSON → parse thành RobotCommand_t (Unified Format)
 * - Gửi Telemetry JSON mỗi 100ms về client
 *
 * Dữ liệu gửi/nhận ĐÚNG format với ESP-NOW (Unified Data Format):
 * - Command:   { vx, vy, omega, mode, targetX, targetY, navMode }
 * - Telemetry: { posX, posY, yaw, battery, lineData, mode, speed[], distance }
 *
 * Chạy trên Core 0 trong Task_Radio.
 */

#ifndef WEB_DEBUG_SERVICE_H
#define WEB_DEBUG_SERVICE_H

#include <ESPAsyncWebServer.h>
#include "DataStructs.h"

class WebDebugService {
public:
    /**
     * @brief Khởi tạo WiFi AP + WebServer + WebSocket.
     * Gọi 1 lần trong setup() hoặc Task_Radio.
     */
    void begin();

    /**
     * @brief Xử lý WebSocket events + gửi Telemetry định kỳ.
     * Gọi mỗi 30ms trong Task_Radio.
     *
     * @param state   RobotState hiện tại (đã copy qua Mutex).
     * @param cmdOut  Nơi ghi lệnh mới nhận từ Web (nếu có).
     * @return true nếu có lệnh mới từ client.
     */
    bool update(const RobotState_t &state, RobotCommand_t &cmdOut);

    /** @brief Kiểm tra có client WebSocket đang kết nối không. */
    bool hasClient() const;

    /** @brief Thời điểm nhận lệnh gần nhất (millis). */
    unsigned long getLastCmdTime() const { return m_lastCmdTime; }

private:
    AsyncWebServer  *m_server  = nullptr;
    AsyncWebSocket  *m_ws      = nullptr;

    RobotCommand_t   m_lastCmd = {};       // Lệnh mới nhất từ Web
    volatile bool    m_newCmd  = false;     // Flag: có lệnh mới chưa đọc
    unsigned long    m_lastCmdTime = 0;     // millis() lần nhận lệnh gần nhất
    unsigned long    m_lastTelemetrySend = 0;

    /** @brief Callback khi có WebSocket event. */
    void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client,
                   AwsEventType type, void *arg, uint8_t *data, size_t len);

    /** @brief Parse JSON command → RobotCommand_t. */
    bool parseCommand(uint8_t *data, size_t len);

    /** @brief Gửi Telemetry JSON tới tất cả client. */
    void sendTelemetry(const RobotState_t &state);

    /** @brief Trả HTML trang chính. */
    static const char* getIndexHtml();
};

#endif // WEB_DEBUG_SERVICE_H
