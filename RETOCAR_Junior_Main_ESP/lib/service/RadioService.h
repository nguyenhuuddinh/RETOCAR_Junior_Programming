/**
 * @file RadioService.h
 * @brief Dịch vụ quản lý giao tiếp ESP-NOW với tay cầm Joystick.
 *
 * Nhận lệnh từ Joystick qua struct ControlPacket_t và gửi trạng thái xe
 * qua struct TelemetryPacket_t.
 * Cần chạy update() trong Task_Radio (Core 0) chu kỳ 30ms.
 */

#ifndef RADIO_SERVICE_H
#define RADIO_SERVICE_H

#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>
#include "DataStructs.h"
#include "TuningConfig.h"

class RadioService {
public:
    void begin();
    
    // Gửi telemetry và trả về true nếu có command mới
    bool update(const RobotState_t& currentState, RobotCommand_t& outCmd);
    
    // Kiểm tra mất kết nối RF (> 500ms)
    bool isTimeout() const;

private:
    static ControlPacket_t s_incomingControl;
    static bool s_hasNewData;
    static uint32_t s_lastRecvTime_ms;

    // Callback khi nhận dữ liệu từ ESP-NOW
    static void onDataRecv(const uint8_t* mac_addr, const uint8_t* data, int data_len);

    void prepareTelemetry(const RobotState_t& state, TelemetryPacket_t& telemetry);
    void parseCommand(const ControlPacket_t& control, RobotCommand_t& cmd);
};

#endif // RADIO_SERVICE_H
