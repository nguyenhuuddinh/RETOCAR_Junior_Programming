#include "RobotMaster.h"
#include "Kinematics.h"
#include <esp_timer.h>

RobotMaster::RobotMaster()
    : pidFL(VEL_PID_KP, VEL_PID_KI, VEL_PID_KD, VEL_PID_OUT_MIN, VEL_PID_OUT_MAX),
      pidFR(VEL_PID_KP, VEL_PID_KI, VEL_PID_KD, VEL_PID_OUT_MIN, VEL_PID_OUT_MAX),
      pidRL(VEL_PID_KP, VEL_PID_KI, VEL_PID_KD, VEL_PID_OUT_MIN, VEL_PID_OUT_MAX),
      pidRR(VEL_PID_KP, VEL_PID_KI, VEL_PID_KD, VEL_PID_OUT_MIN, VEL_PID_OUT_MAX),
      m_prevMode(MODE_MANUAL),
      m_lastOdoTime_us(0),
      m_prevEncoderOmega(0.0f) {
    
    pidControllers[0] = &pidFL;
    pidControllers[1] = &pidFR;
    pidControllers[2] = &pidRL;
    pidControllers[3] = &pidRR;

    for (int i = 0; i < 4; i++) m_lastActualSpeed[i] = 0.0f;
}

void RobotMaster::begin() {
    configManager.begin();
    
    // Apply PID params from config
    for (int i = 0; i < 4; i++) {
        pidControllers[i]->setKp(configManager.config.velKp);
        pidControllers[i]->setKi(configManager.config.velKi);
        pidControllers[i]->setKd(configManager.config.velKd);
    }
    lineFollower.begin(configManager.config.lineKp, configManager.config.lineKi, configManager.config.lineKd);
    navigator.begin();
    navigator.setPID(configManager.config.headKp, configManager.config.headKi, configManager.config.headKd);

    motorDriver.begin();
    buzzerDriver.begin();
    ultrasonicDriver.begin();
    slaveComm.begin();

    if (!imuDriver.begin()) {
        Serial.println("[WARN] IMU init FAILED — Yaw sẽ = 0!");
    }

#if USE_WEB_DEBUG
    webDebug.begin();
#else
    radioService.begin();
#endif

    buzzerDriver.setPattern(BUZZER_PATTERN_BEEP_ONCE);
    buzzerDriver.update();
    
    m_lastOdoTime_us = esp_timer_get_time();
}

int16_t RobotMaster::applyDeadband(float rawPwm, float targetSpeed_mps) {
    if (fabsf(targetSpeed_mps) < 0.001f) {
        return 0;
    }
    float base = (targetSpeed_mps > 0.0f) ? (float)MOTOR_MIN_PWM : (float)(-MOTOR_MIN_PWM);
    float pwm = base + rawPwm;
    return constrain((int16_t)pwm, (int16_t)(-MAX_PWM), (int16_t)MAX_PWM);
}

void RobotMaster::controlLoop(const RobotCommand_t& localCmd, RobotState_t& localState, float dt_s, bool encoderUpdated) {
    // ─── Mode Transition Detection ───
    if (localCmd.mode == MODE_AUTO_POSE && m_prevMode != MODE_AUTO_POSE) {
        odometry.reset();
        imuDriver.resetYaw();
    }
    if (localCmd.mode == MODE_AUTO_LINE && m_prevMode != MODE_AUTO_LINE) {
        lineFollower.reset();
    }
    m_prevMode = localCmd.mode;

    // ─── Đọc IMU ───
    float yawRad = 0.0f, yawDeg = 0.0f;
    imuDriver.setEncoderOmega(m_prevEncoderOmega);

    bool allStopped = true;
    for (int i = 0; i < 4; i++) {
        if (fabsf(localState.actualSpeed_mps[i]) > ZUPT_SPEED_THRESHOLD) {
            allStopped = false;
            break;
        }
    }
    imuDriver.setZuptActive(allStopped);
    imuDriver.readYaw(yawRad, yawDeg, dt_s);

    // ─── Odometry ───
    int32_t encoders[4] = {
        localState.encoder_fl, localState.encoder_fr,
        localState.encoder_rl, localState.encoder_rr
    };

    float actualSpeed[4] = {0};

    if (encoderUpdated) {
        int64_t odoNow_us = esp_timer_get_time();
        float odoDt_s = (float)(odoNow_us - m_lastOdoTime_us) * 1e-6f;
        m_lastOdoTime_us = odoNow_us;
        odoDt_s = constrain(odoDt_s, 0.005f, 0.1f);

        odometry.update(encoders, yawRad, odoDt_s, actualSpeed);
        for (int i = 0; i < 4; i++) {
            m_lastActualSpeed[i] = actualSpeed[i];
        }
    } else {
        for (int i = 0; i < 4; i++) {
            actualSpeed[i] = m_lastActualSpeed[i];
        }
    }
    m_prevEncoderOmega = odometry.getOmegaBody();

    // ─── Mode Decision ───
#if USE_UART_SAFETY
    bool uartSafe = slaveComm.isConnected();
    bool isEmergency = (localCmd.mode == MODE_EMERGENCY) || !uartSafe;
#else
    bool isEmergency = (localCmd.mode == MODE_EMERGENCY);
#endif

    float targetVx    = 0.0f;
    float targetVy    = 0.0f;
    float targetOmega = 0.0f;
    
    int16_t autoLinePwmOut[4] = {0, 0, 0, 0};
    bool bypassKinematicsAndPID = false;

    if (isEmergency) {
        for (int i = 0; i < 4; i++) pidControllers[i]->reset();
        navigator.reset();
        lineFollower.reset();
        targetVx = 0.0f;
        targetVy = 0.0f;
        targetOmega = 0.0f;
    } else if (localCmd.mode == MODE_MANUAL) {
        navigator.reset();
        lineFollower.reset();
        targetVx    = localCmd.vx;
        targetVy    = localCmd.vy;
        targetOmega = -localCmd.omega;
    } else if (localCmd.mode == MODE_AUTO_POSE) {
        navigator.compute(
            odometry.getPosX(), odometry.getPosY(), yawRad,
            localCmd.targetX_m, localCmd.targetY_m,
            dt_s,
            targetVx, targetVy, targetOmega
        );
    } else if (localCmd.mode == MODE_AUTO_LINE) {
        LineTestResult_t lineResult = lineFollower.update(localState.lineData, dt_s);
        for (int i = 0; i < 4; i++) {
            autoLinePwmOut[i] = lineResult.wheelSpeeds[i];
        }
        targetOmega = lineResult.targetOmega;
        targetVx = lineResult.targetSpeed;
        targetVy = 0.0f;
        bypassKinematicsAndPID = true;
    }

    // ─── Kinematics ───
    float targetWheelRad[4];
    Kinematics::inverse(targetVx, targetVy, targetOmega, targetWheelRad);

    float targetWheelMs[4];
    for (int i = 0; i < 4; i++) {
        targetWheelMs[i] = targetWheelRad[i] * WHEEL_RADIUS_M;
    }

    // ─── PID / Direct PWM ───
    int16_t pwmOut[4] = {0, 0, 0, 0};
    bool allTargetZero = (fabsf(targetVx) < 0.001f) &&
                         (fabsf(targetVy) < 0.001f) &&
                         (fabsf(targetOmega) < 0.001f);

    if (bypassKinematicsAndPID && !isEmergency) {
        for(int i = 0; i < 4; i++) pwmOut[i] = autoLinePwmOut[i];
    } else if (!isEmergency && !allTargetZero) {
#if USE_PID_VELOCITY
        for (int i = 0; i < 4; i++) {
            float rawPwm = pidControllers[i]->compute(targetWheelMs[i], actualSpeed[i], dt_s);
            pwmOut[i] = applyDeadband(rawPwm, targetWheelMs[i]);
        }
#else
        float maxAbs = 0.0f;
        for (int i = 0; i < 4; i++) {
            float a = fabsf(targetWheelRad[i]);
            if (a > maxAbs) maxAbs = a;
        }
        for (int i = 0; i < 4; i++) {
            if (maxAbs > 0.001f) {
                float normalized = targetWheelRad[i] / maxAbs;
                pwmOut[i] = (int16_t)(normalized * MAX_PWM);
            }
        }
#endif
    } else {
        for (int i = 0; i < 4; i++) pidControllers[i]->reset();
    }

    // ─── Safety & Motor Output ───
    if (isEmergency) {
        motorDriver.stopAll();
        buzzerDriver.setPattern(BUZZER_PATTERN_EMERGENCY);
    } else {
        static int16_t prevPwm[4] = {0, 0, 0, 0};
        for (int i = 0; i < 4; i++) {
            pwmOut[i] = constrain(pwmOut[i],
                (int16_t)(prevPwm[i] - MAX_PWM_DELTA_PER_CYCLE),
                (int16_t)(prevPwm[i] + MAX_PWM_DELTA_PER_CYCLE));
            pwmOut[i] = constrain(pwmOut[i], (int16_t)(-MAX_PWM), (int16_t)MAX_PWM);
            prevPwm[i] = pwmOut[i];
        }
        motorDriver.setMotors(pwmOut[0], pwmOut[1], pwmOut[2], pwmOut[3]);
        buzzerDriver.setPattern(BUZZER_OFF);
    }
    buzzerDriver.update();

    // ─── Update State ───
    localState.posX_m  = odometry.getPosX();
    localState.posY_m  = odometry.getPosY();
    localState.yaw_rad = yawRad;
    localState.yaw_deg = yawDeg;

    for (int i = 0; i < 4; i++) {
        localState.actualSpeed_mps[i]  = actualSpeed[i];
        localState.debugPwm[i]         = pwmOut[i];
        localState.debugTargetSpeed[i] = targetWheelMs[i];
    }
    localState.debugGyroZ_dps = imuDriver.getGyroZ_dps();
    localState.debugNavState = (uint8_t)navigator.getState();
    localState.debugNavDist_m = navigator.getDistToTarget_m();
    localState.debugNavHeadingErr_deg = navigator.getHeadingError_deg();
    localState.debugNavVx_mps = navigator.getCurrentVx();
}

void RobotMaster::systemLoop(RobotState_t& localState, RobotCommand_t& localCmd) {
    float distance_cm = ultrasonicDriver.measureFiltered_cm();
    localState.distance_cm = distance_cm;

    if (distance_cm > 0.0f && distance_cm < US_STOP_CM) {
        localCmd.mode = MODE_EMERGENCY;
    }

    if (localState.battery_mv > 0 && localState.battery_mv < LOW_BAT_MV) {
        buzzerDriver.setPattern(BUZZER_PATTERN_LOW_BAT);
    }
}
