/**
 * @file RadioService.cpp
 * @brief Implement RadioService.
 *
 * ESP-NOW khởi tạo với địa chỉ Broadcast để gửi Telemetry,
 * và nhận ControlPacket_t từ tay cầm.
 */

#include "RadioService.h"
#include <esp_wifi.h>

// Define static members
ControlPacket_t RadioService::s_incomingControl = {0};
bool RadioService::s_hasNewData = false;
uint32_t RadioService::s_lastRecvTime_ms = 0;

// Địa chỉ MAC Broadcast (Gửi tới tất cả thiết bị trên cùng kênh)
static uint8_t broadcastAddress[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

void RadioService::begin() {
    // Khởi tạo WiFi STA
    WiFi.mode(WIFI_STA);
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(ESP_NOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);
    
    // Khởi tạo ESP-NOW
    if (esp_now_init() != ESP_OK) {
        // Init lỗi, nhưng ta không dùng Serial.print trên Core 1
        // Hàm begin() này sẽ được gọi ở setup() hoặc Task_Radio (Core 0), 
        // có thể dùng Serial nhưng tốt nhất là giữ im lặng theo chuẩn.
        return;
    }

    // Đăng ký Callback nhận dữ liệu
    esp_now_register_recv_cb(onDataRecv);

    // Đăng ký Peer (Broadcast)
    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, broadcastAddress, 6);
    peerInfo.channel = ESP_NOW_CHANNEL;
    peerInfo.encrypt = false;
    
    // Add peer
    esp_now_add_peer(&peerInfo);
}

void RadioService::onDataRecv(const uint8_t* mac_addr, const uint8_t* data, int data_len) {
    if (data_len == sizeof(ControlPacket_t)) {
        memcpy(&s_incomingControl, data, sizeof(ControlPacket_t));
        s_lastRecvTime_ms = millis();
        s_hasNewData = true;
    }
}

bool RadioService::update(const RobotState_t& currentState, RobotCommand_t& outCmd) {
    // 1. Chuẩn bị và gửi TelemetryPacket_t
    TelemetryPacket_t telemetry = {0};
    prepareTelemetry(currentState, telemetry);
    
    esp_err_t result = esp_now_send(broadcastAddress, (uint8_t*)&telemetry, sizeof(TelemetryPacket_t));
    (void)result; // Ignore result to avoid warning

    // 2. Kiểm tra nếu có dữ liệu mới từ Callback
    bool hasCommand = false;
    if (s_hasNewData) {
        parseCommand(s_incomingControl, outCmd);
        s_hasNewData = false;
        hasCommand = true;
    }

    return hasCommand;
}

bool RadioService::isTimeout() const {
    uint32_t now = millis();
    return (now - s_lastRecvTime_ms > RF_TIMEOUT_MS);
}

void RadioService::prepareTelemetry(const RobotState_t& state, TelemetryPacket_t& telemetry) {
    telemetry.posX = state.posX_m;
    telemetry.posY = state.posY_m;
    telemetry.heading = state.yaw_deg;
    telemetry.battery = state.battery_mv;
    telemetry.sensors = state.lineData;
    telemetry.distance = state.distance_cm;
}

void RadioService::parseCommand(const ControlPacket_t& control, RobotCommand_t& cmd) {
    cmd.vx = control.vx;
    cmd.vy = control.vy;
    cmd.omega = control.omega;
    
    // Validate Mode
    if (control.mode <= MODE_EMERGENCY) {
        cmd.mode = (RobotMode_t)control.mode;
    } else {
        cmd.mode = MODE_MANUAL;
    }
}
