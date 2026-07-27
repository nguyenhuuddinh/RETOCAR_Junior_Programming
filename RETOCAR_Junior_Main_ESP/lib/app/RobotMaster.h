#ifndef ROBOT_MASTER_H
#define ROBOT_MASTER_H

#include <Arduino.h>
#include "DataStructs.h"
#include "ConfigManager.h"
#include "MotorDriver.h"
#include "BuzzerDriver.h"
#include "IMUDriver.h"
#include "UltrasonicDriver.h"
#include "SlaveComm.h"
#include "RadioService.h"
#include "WebDebugService.h"
#include "Odometry.h"
#include "Navigator.h"
#include "LineFollower.h"
#include "PIDController.h"

class RobotMaster {
public:
    RobotMaster();
    void begin();
    
    // Core 1 (Control)
    void controlLoop(const RobotCommand_t& localCmd, RobotState_t& localState, float dt_s, bool encoderUpdated);
    
    // Core 0 (System)
    void systemLoop(RobotState_t& localState, RobotCommand_t& localCmd);

    // Public exposed for Comm tasks
    SlaveComm slaveComm;
#if USE_WEB_DEBUG
    WebDebugService webDebug;
#else
    RadioService radioService;
#endif

    ConfigManager configManager;
    
private:
    int16_t applyDeadband(float rawPwm, float targetSpeed_mps);

    MotorDriver motorDriver;
    BuzzerDriver buzzerDriver;
    IMUDriver imuDriver;
    UltrasonicDriver ultrasonicDriver;
    
    Odometry odometry;
    Navigator navigator;
    LineFollower lineFollower;
    
    PIDController pidFL;
    PIDController pidFR;
    PIDController pidRL;
    PIDController pidRR;
    PIDController* pidControllers[4];
    
    RobotMode_t m_prevMode;
    int64_t m_lastOdoTime_us;
    float m_prevEncoderOmega;
    float m_lastActualSpeed[4];
};

#endif // ROBOT_MASTER_H
