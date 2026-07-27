#include <Arduino.h>
#include "RobotMaster.h"
#include "TaskManager.h"

// ==============================================================================
//  RETOCAR JUNIOR - ESP32 MAIN ENTRY POINT (SPRINT 7: PRODUCTION POLISH)
// ==============================================================================

RobotMaster robot;
TaskManager taskManager(&robot);

void setup() {
    Serial.begin(115200);
    delay(100);
    Serial.println("\n[SETUP] === RETOCAR JUNIOR ESP32 ===");

    robot.begin();
    taskManager.begin();
}

void loop() {
    // Không làm gì ở loop() vì tất cả logic đã chạy trong 4 Task của FreeRTOS
    vTaskDelete(nullptr);
}