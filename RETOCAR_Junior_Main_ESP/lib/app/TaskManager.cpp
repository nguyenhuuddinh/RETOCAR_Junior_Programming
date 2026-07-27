#include "TaskManager.h"

// ═══════════════════════════════════════════════════════════════
//  GLOBAL VARIABLES (Mutex protected)
// ═══════════════════════════════════════════════════════════════

RobotState_t   g_robotState = {};
RobotCommand_t g_robotCmd   = {};
SlaveCommand_t g_slaveCmd   = {};

SemaphoreHandle_t xMutexRobotState = nullptr;
SemaphoreHandle_t xMutexRobotCmd   = nullptr;
SemaphoreHandle_t xMutexSlaveCmd   = nullptr;

volatile bool g_encoderUpdated = false;

// Extern từ SlaveComm.cpp
extern volatile uint32_t g_debug_rx_bytes;

// ═══════════════════════════════════════════════════════════════

TaskManager::TaskManager(RobotMaster* robot) : m_robot(robot) {
}

void TaskManager::begin() {
    // ─── Tạo Mutex ───
    xMutexRobotState = xSemaphoreCreateMutex();
    xMutexRobotCmd   = xSemaphoreCreateMutex();
    xMutexSlaveCmd   = xSemaphoreCreateMutex();

    g_robotCmd.mode = MODE_MANUAL;

    // ─── Tạo 4 Task FreeRTOS ───
    xTaskCreatePinnedToCore(Task_Control,    "Control",  8192, this, 5, nullptr, 1);
    xTaskCreatePinnedToCore(Task_Comm_Slave, "CommSlave", 4096, this, 4, nullptr, 0);
    xTaskCreatePinnedToCore(Task_Radio,      "Radio",     8192, this, 3, nullptr, 0);
    xTaskCreatePinnedToCore(Task_System,     "System",    4096, this, 2, nullptr, 0);

    Serial.println("[SETUP] FreeRTOS tasks started.");
}

void TaskManager::Task_Control(void *pv) {
    TaskManager* tm = static_cast<TaskManager*>(pv);
    RobotMaster* robot = tm->m_robot;

    TickType_t xLastWakeTime = xTaskGetTickCount();
    int64_t prevTime_us = esp_timer_get_time();

    while (1) {
        int64_t cycleStart_us = esp_timer_get_time();
        int64_t nowTime_us = esp_timer_get_time();
        float dt_s = (float)(nowTime_us - prevTime_us) * 1e-6f;
        prevTime_us = nowTime_us;
        dt_s = constrain(dt_s, 0.001f, 0.05f);

        RobotCommand_t localCmd = {};
        RobotState_t   localState = {};

        if (xSemaphoreTake(xMutexRobotCmd, pdMS_TO_TICKS(2)) == pdTRUE) {
            localCmd = g_robotCmd;
            xSemaphoreGive(xMutexRobotCmd);
        }
        if (xSemaphoreTake(xMutexRobotState, pdMS_TO_TICKS(2)) == pdTRUE) {
            localState = g_robotState;
            xSemaphoreGive(xMutexRobotState);
        }

        bool encUpdated = g_encoderUpdated;
        if (encUpdated) {
            g_encoderUpdated = false;
        }

        robot->controlLoop(localCmd, localState, dt_s, encUpdated);
        
        uint32_t cycleTime_us = (uint32_t)(esp_timer_get_time() - cycleStart_us);
        localState.debugControlCycle_us = cycleTime_us;

        if (xSemaphoreTake(xMutexRobotState, pdMS_TO_TICKS(2)) == pdTRUE) {
            g_robotState = localState;
            xSemaphoreGive(xMutexRobotState);
        }

        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
    }
}

void TaskManager::Task_Comm_Slave(void *pv) {
    TaskManager* tm = static_cast<TaskManager*>(pv);
    RobotMaster* robot = tm->m_robot;

    TickType_t xLastWakeTime = xTaskGetTickCount();

    while (1) {
        bool gotNewPacket = robot->slaveComm.processIncoming();

        if (gotNewPacket) {
            SlaveTelemetry_t telem = robot->slaveComm.getTelemetry();
            if (telem.valid) {
                if (xSemaphoreTake(xMutexRobotState, pdMS_TO_TICKS(2)) == pdTRUE) {
                    g_robotState.encoder_fl  = telem.encoder_fl;
                    g_robotState.encoder_fr  = telem.encoder_fr;
                    g_robotState.encoder_rl  = telem.encoder_rl;
                    g_robotState.encoder_rr  = telem.encoder_rr;
                    g_robotState.battery_mv  = telem.battery_mv;
                    g_robotState.lineData    = telem.lineData;
                    xSemaphoreGive(xMutexRobotState);
                    g_encoderUpdated = true;
                }
            }
        }

        SlaveCommand_t localSlaveCmd = {};
        if (xSemaphoreTake(xMutexSlaveCmd, pdMS_TO_TICKS(2)) == pdTRUE) {
            localSlaveCmd = g_slaveCmd;
            xSemaphoreGive(xMutexSlaveCmd);
        }
        robot->slaveComm.sendCommand(localSlaveCmd);

        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(10));
    }
}

void TaskManager::Task_Radio(void *pv) {
    TaskManager* tm = static_cast<TaskManager*>(pv);
    RobotMaster* robot = tm->m_robot;

    TickType_t xLastWakeTime = xTaskGetTickCount();

    while (1) {
        RobotState_t localState = {};
        if (xSemaphoreTake(xMutexRobotState, pdMS_TO_TICKS(2)) == pdTRUE) {
            localState = g_robotState;
            xSemaphoreGive(xMutexRobotState);
        }

#if USE_WEB_DEBUG
        RobotCommand_t webCmd = {};
        if (xSemaphoreTake(xMutexRobotCmd, pdMS_TO_TICKS(2)) == pdTRUE) {
            webCmd = g_robotCmd;
            xSemaphoreGive(xMutexRobotCmd);
        }
        bool hasWebCmd = robot->webDebug.update(localState, webCmd);

        if (hasWebCmd) {
            if (xSemaphoreTake(xMutexRobotCmd, pdMS_TO_TICKS(2)) == pdTRUE) {
                g_robotCmd = webCmd;
                xSemaphoreGive(xMutexRobotCmd);
            }
        }
#else
        RobotCommand_t radioCmd = {};
        if (xSemaphoreTake(xMutexRobotCmd, pdMS_TO_TICKS(2)) == pdTRUE) {
            radioCmd = g_robotCmd;
            xSemaphoreGive(xMutexRobotCmd);
        }
        bool hasRadioCmd = robot->radioService.update(localState, radioCmd);
        bool rfTimeout = robot->radioService.isTimeout();

        if (hasRadioCmd || rfTimeout) {
            if (xSemaphoreTake(xMutexRobotCmd, pdMS_TO_TICKS(2)) == pdTRUE) {
                if (rfTimeout) {
                    g_robotCmd.vx = 0.0f;
                    g_robotCmd.vy = 0.0f;
                    g_robotCmd.omega = 0.0f;
                    g_robotCmd.mode = MODE_MANUAL;
                } else {
                    g_robotCmd = radioCmd;
                }
                xSemaphoreGive(xMutexRobotCmd);
            }
        }
#endif

        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(30));
    }
}

void TaskManager::Task_System(void *pv) {
    TaskManager* tm = static_cast<TaskManager*>(pv);
    RobotMaster* robot = tm->m_robot;

    TickType_t xLastWakeTime = xTaskGetTickCount();
    uint8_t logCounter = 0;

    while (1) {
        RobotState_t localState = {};
        if (xSemaphoreTake(xMutexRobotState, pdMS_TO_TICKS(2)) == pdTRUE) {
            localState = g_robotState;
            xSemaphoreGive(xMutexRobotState);
        }
        
        RobotCommand_t localCmd = {};
        if (xSemaphoreTake(xMutexRobotCmd, pdMS_TO_TICKS(2)) == pdTRUE) {
            localCmd = g_robotCmd;
            xSemaphoreGive(xMutexRobotCmd);
        }

        robot->systemLoop(localState, localCmd);
        
        if (xSemaphoreTake(xMutexRobotState, pdMS_TO_TICKS(2)) == pdTRUE) {
            g_robotState.distance_cm = localState.distance_cm;
            xSemaphoreGive(xMutexRobotState);
        }

        if (xSemaphoreTake(xMutexRobotCmd, pdMS_TO_TICKS(2)) == pdTRUE) {
            g_robotCmd.mode = localCmd.mode;
            xSemaphoreGive(xMutexRobotCmd);
        }

        logCounter++;
        if (logCounter >= 5) {
            logCounter = 0;
            bool uartOk = robot->slaveComm.isConnected();
            Serial.printf("[SYS] Yaw=%.1f° | US=%.1fcm | Bat=%umV | UART=%s | Heap=%u\n",
                localState.yaw_deg, localState.distance_cm, localState.battery_mv,
                uartOk ? "OK" : "LOST", ESP.getFreeHeap());
                
#if DEBUG_SPRINT4
            Serial.printf("[D1-ENC] FL=%ld FR=%ld RL=%ld RR=%ld\n",
                (long)localState.encoder_fl, (long)localState.encoder_fr,
                (long)localState.encoder_rl, (long)localState.encoder_rr);
            Serial.printf("[D3-ACT] FL=%.3f FR=%.3f RL=%.3f RR=%.3f m/s\n",
                localState.actualSpeed_mps[0], localState.actualSpeed_mps[1],
                localState.actualSpeed_mps[2], localState.actualSpeed_mps[3]);
#endif
        }

        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(100));
    }
}
