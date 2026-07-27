# 🗺️ DEVELOPMENT ROADMAP A→Z — RETOCAR Junior Main ESP32

> Mỗi Sprint chia nhỏ thành **micro-task**. Mỗi micro-task có: Input → Thuật toán → Output → Test.

---

## 📊 Tổng quan Sprint

| Sprint | Tên | Status | Mô tả |
|:---:|:---|:---:|:---|
| 1 | Foundation | ✅ Done | PlatformIO + Motor + UART |
| 2 | Sensors | ✅ Done | IMU DMP + Ultrasonic + Buzzer |
| 3 | Algorithms + WebDebug | ✅ Done | PID + Kinematics + Odometry + WebSocket |
| **4** | **Fix Nền Tảng** | **🔄 TIẾP THEO** | **IMU Register + Encoder Dir + Bật PID** |
| 5 | Navigation + Auto | ⬜ | Navigator GoTo XY + LineFollower |
| 6 | ESP-NOW + Joystick | ⬜ | RadioService + Unified Protocol |
| 7 | Production | ⬜ | RobotMaster FSM + NVS + Full Test |

---

## SPRINT 4: FIX NỀN TẢNG 🔧

### 4.1 — Fix Encoder Direction trong Odometry

**Mục tiêu:** `ENCODER_DIR_*` phải được nhân vào `deltaTicks` để Odometry tính đúng.

**Input:** `encoder[4]` (raw từ STM32), `ENCODER_DIR_FL/FR/RL/RR` từ TuningConfig.h
**Output:** `deltaTicks[4]` đúng dấu (tiến = dương)

**File sửa:** `lib/service/Odometry.cpp`

**Thuật toán:**
```cpp
// Thứ tự: FL=0, FR=1, RL=2, RR=3
static const int8_t ENCODER_DIR[4] = {
    ENCODER_DIR_FL,   //  1
    ENCODER_DIR_FR,   // -1
    ENCODER_DIR_RL,   // -1
    ENCODER_DIR_RR    //  1
};

for (int i = 0; i < 4; i++) {
    int32_t deltaTicks = (encoder[i] - m_prevEncoder[i]) * ENCODER_DIR[i];
    wheelSpeed_mps[i] = (float)deltaTicks * METERS_PER_TICK / dt_s;
    // ...
}
```

**Test:**
```
1. Quay 4 bánh tiến bằng tay → Serial in deltaTicks → tất cả dương
2. Quay 4 bánh lùi → tất cả âm
3. Nếu sai → đảo giá trị ENCODER_DIR trong TuningConfig.h
```

---

### 4.2 — Viết lại IMUDriver bằng thanh ghi (bỏ DMP)

**Mục tiêu:** Đọc GyroZ từ MPU6050 bằng thanh ghi, tích phân thành Yaw, có Complementary Filter.

**File sửa:** `lib/driver/IMUDriver.h` + `lib/driver/IMUDriver.cpp`
**File xóa dependency:** `platformio.ini` → bỏ `electroniccats/MPU6050@^1.3.0`

#### 4.2.1 — Thanh ghi MPU6050

| Reg | Tên | Ghi | Mục đích |
|:---:|:---|:---:|:---|
| `0x6B` | PWR_MGMT_1 | `0x01` | Wake + PLL X-Gyro (ổn nhất) |
| `0x6C` | PWR_MGMT_2 | `0x00` | Enable tất cả sensor |
| `0x19` | SMPLRT_DIV | `0x09` | Sample Rate = 1000/(1+9) = 100Hz |
| `0x1A` | CONFIG | `0x03` | DLPF BW=44Hz (lọc nhiễu motor 20kHz) |
| `0x1B` | GYRO_CONFIG | `0x08` | ±500°/s (sensitivity = 65.5 LSB/°/s) |
| `0x75` | WHO_AM_I | đọc | Phải = `0x68` → xác nhận chip |
| `0x47-48` | GYRO_ZOUT | đọc | GyroZ raw (int16, big-endian) |

#### 4.2.2 — Calibrate GyroZ Bias

```
THUẬT TOÁN:
1. Xe đứng yên trên mặt phẳng
2. Đọc 200 mẫu GyroZ raw (mỗi 10ms → 2 giây)
3. bias = Σ(raw) / 200
4. Lưu bias → dùng suốt runtime

CODE:
int32_t sum = 0;
for (int i = 0; i < 200; i++) {
    sum += readGyroZRaw();
    delay(10);  // Chỉ dùng delay trong setup()
}
m_bias = sum / 200;
```

#### 4.2.3 — Đọc GyroZ + Tích phân Yaw

```
THUẬT TOÁN (mỗi 10ms):
1. raw = readGyroZRaw()                    // 2 bytes I2C
2. gyroZ_dps = (raw - bias) / 65.5        // °/s
3. gyroZ_rads = gyroZ_dps × (π / 180)     // rad/s

TÍCH PHÂN EULER:
4. yaw_rad += gyroZ_rads × dt_s

WRAP [-π, π]:
5. while (yaw_rad >  π) yaw_rad -= 2π
   while (yaw_rad < -π) yaw_rad += 2π
```

#### 4.2.4 — Complementary Filter (GyroZ + Encoder Omega)

```
THUẬT TOÁN:
  yaw_gyro  = yaw_prev + gyroZ_rads × dt     // Gyro tích phân (drift dài hạn)
  yaw_enc   = yaw_prev + omega_enc × dt       // Encoder omega (noise ngắn hạn)

  yaw = α × yaw_gyro + (1 - α) × yaw_enc
  α = 0.98    // Tin GyroZ 98% (chính xác ngắn hạn)
              // Tin Encoder 2% (bù drift dài hạn)

LƯU Ý:
  - omega_enc lấy từ Forward Kinematics output
  - Khi xe đứng yên: cả hai ≈ 0 → yaw giữ nguyên
  - Khi motor nhiễu encoder: Gyro vẫn ổn (DLPF 44Hz)
```

#### 4.2.5 — ZUPT (Zero-Velocity Update)

```
THUẬT TOÁN:
  IF |gyroZ_dps| < ZUPT_THRESHOLD      // 0.5 °/s
     AND Σ|deltaTicks[4]| < 3          // Encoder gần như đứng yên
  THEN:
     gyroZ_rads = 0                    // Không tích phân
     // yaw giữ nguyên giá trị cũ

MỤC ĐÍCH:
  - Giảm drift từ ~2°/phút xuống ~0.3°/phút
  - Khi xe đứng yên, yaw không bị trôi
```

**Test:**
```
1. In GyroZ raw → Serial: noise < ±5 LSB khi đứng yên
2. Xoay 360° CW → yaw ≈ 0 (sai số < 3°)
3. Xoay 360° CCW → yaw ≈ 0
4. Để yên 5 phút → drift < 2°
5. Bật motor max → IMU không bị crash / giá trị spike
```

---

### 4.3 — Fix IMU Timing trong main.cpp

**Mục tiêu:** `readYaw()` gọi TRƯỚC `odometry.update()`.

**File sửa:** `src/main.cpp` (Task_Control)

**Thay đổi:**
```
TRƯỚC (sai — L196-298):
  float yawRad = 0.0f, yawDeg = 0.0f;      ← Hardcode 0!
  odometry.update(encoders, yawRad, dt_s);  ← Dùng 0
  // ... PID + Motor ...
  imuDriver.readYaw(yawRad, yawDeg);        ← Đọc SAU, vứt đi

SAU (đúng):
  float yawRad = 0.0f, yawDeg = 0.0f;
  imuDriver.readYaw(yawRad, yawDeg);        ← Đọc TRƯỚC
  odometry.update(encoders, yawRad, dt_s);  ← Dùng yaw thật
  // ... PID + Motor ...
```

**Test:** Xoay xe → `yaw_deg` thay đổi trên WebDebug/Serial.

---

### 4.4 — Xóa Serial.printf khỏi Core 1

**Mục tiêu:** Task_Control (Core 1) không có bất kỳ hàm blocking nào.

**File sửa:** `src/main.cpp`, `lib/common/DataStructs.h`

**Thay đổi:**
```
1. Thêm debug fields vào RobotState_t:
   int16_t debugPwm[4];           // PWM output để Task_System in log

2. Trong Task_Control: ghi pwm vào g_robotState qua Mutex
   g_robotState.debugPwm[i] = pwmOut[i];

3. Xóa Serial.printf ở main.cpp L278-282

4. In log trong Task_System (Core 0, đã có sẵn debug log)
```

**Test:** Đo cycle time Task_Control bằng `esp_timer` → ổn định 10ms ± 0.1ms.

---

### 4.5 — Bật PID Velocity Loop

**Mục tiêu:** Thay Direct PWM mapping bằng PID feedback loop.

**File sửa:** `src/main.cpp`, `lib/common/TuningConfig.h`

#### 4.5.1 — Tách Deadband khỏi PID

```
TRƯỚC: Deadband nằm trong PIDController.compute()
SAU:   Deadband áp dụng SAU PID output, trong main.cpp

CODE:
float rawPwm = pidFL.compute(targetMs, actualMs, dt);

// Deadband compensation (sau PID, không phải trong PID)
int16_t pwmOut;
if (fabsf(rawPwm) < DEADBAND_THRESHOLD) {
    pwmOut = 0;  // Vùng chết — motor đứng im
} else if (rawPwm > 0) {
    pwmOut = (int16_t)(rawPwm + VEL_PID_DEADBAND);
} else {
    pwmOut = (int16_t)(rawPwm - VEL_PID_DEADBAND);
}
pwmOut = constrain(pwmOut, -MAX_PWM, MAX_PWM);
```

#### 4.5.2 — PID Tuning Guide

```
BƯỚC 1: PROPORTIONAL ONLY
  Kp = 20, Ki = 0, Kd = 0
  → Xe phản hồi nhưng steady-state error (không đạt target speed)
  → Tăng Kp đến khi motor bắt đầu dao động → giảm 30%

BƯỚC 2: THÊM INTEGRAL
  Ki = 0.5 (bắt đầu nhỏ)
  → Xóa steady-state error
  → Nếu overshoot → giảm Ki hoặc giảm integral clamp

BƯỚC 3: THÊM DERIVATIVE (nếu cần)
  Kd = 0.01
  → Giảm overshoot và oscillation
  → Nếu motor giật → giảm Kd

BƯỚC 4: FINE-TUNE qua WebDebug
  → Dùng WebSocket gửi Kp/Ki/Kd mới → PID setKp()/setKi()/setKd()
  → Quan sát actual_speed vs target_speed trên chart
```

**Test:**
```
1. Joystick gạt 50% → target ≈ 0.15 m/s
2. Serial log: actual_speed ≈ target ± 10%
3. Rise time < 300ms (đạt 90% target)
4. Không oscillation (dao động < 5%)
5. Joystick thả → motor dừng mượt (không giật)
```

---

### 4.6 — Bật UART Safety Watchdog

**Mục tiêu:** Khi mất UART với STM32 > 100ms → Emergency.

**File sửa:** `src/main.cpp` (Task_Control hoặc Task_System)

**Thuật toán:**
```
bool uartOk = slaveComm.isConnected();      // millis() - lastRx < UART_TIMEOUT_MS

if (!uartOk) {
    consecutiveLost++;
    if (consecutiveLost > 3) {               // 3 lần liên tiếp → Emergency
        g_robotCmd.mode = MODE_EMERGENCY;
    }
} else {
    consecutiveLost = 0;
    if (slaveComm.getConsecutiveOkCount() >= UART_RECONNECT_CNT) {
        // Đã nhận 3 gói CRC OK liên tiếp → Resume
        g_robotCmd.mode = MODE_MANUAL;
    }
}
```

**Test:**
```
1. Rút dây UART → xe dừng Emergency + buzzer
2. Cắm lại → xe quay về Manual sau 3 gói OK
3. Không false positive khi UART bình thường
```

---

## SPRINT 5: NAVIGATION + AUTO MODES 🧭

### 5.1 — Navigator: GoTo XY (Rotate-Then-Go)

**File mới:** `lib/service/Navigator.h`, `lib/service/Navigator.cpp`

**Input:** `posX_m, posY_m, yaw_rad` (từ Odometry), `targetX, targetY` (từ Command)
**Output:** `vx, vy, omega` (body frame) để truyền vào Kinematics

**Thuật toán FSM:**
```
┌─────────────────────────────────────────────────────────┐
│ State 0: IDLE                                           │
│ → setTarget(x, y) → chuyển State 1                     │
├─────────────────────────────────────────────────────────┤
│ State 1: ROTATE_TO_TARGET                               │
│                                                         │
│ targetHeading = atan2(targetY - posY, targetX - posX)   │
│ headingError = wrap_pi(targetHeading - yaw_rad)         │
│                                                         │
│ omega = HEADING_PID.compute(0, -headingError, dt)       │
│ vx = 0, vy = 0                                         │
│                                                         │
│ IF |headingError| < HEADING_TOLERANCE_RAD               │
│ → chuyển State 2                                        │
├─────────────────────────────────────────────────────────┤
│ State 2: DRIVE_STRAIGHT                                 │
│                                                         │
│ distance = sqrt((tgtX-posX)² + (tgtY-posY)²)           │
│ headingError = wrap_pi(targetHeading - yaw_rad)         │
│                                                         │
│ // Heading correction (giữ hướng khi chạy thẳng)       │
│ omega = HEADING_PID.compute(0, -headingError, dt)       │
│                                                         │
│ // Tốc độ với deceleration zone                         │
│ IF distance > DECEL_ZONE_M:                             │
│   vx = MAX_NAV_SPEED                                    │
│ ELSE:                                                   │
│   vx = MAX_NAV_SPEED × (distance / DECEL_ZONE_M)       │
│   vx = max(vx, MIN_NAV_SPEED)  // Tối thiểu để quay    │
│                                                         │
│ IF distance < DEADBAND_M → chuyển State 3               │
├─────────────────────────────────────────────────────────┤
│ State 3: ARRIVED                                        │
│ vx = 0, vy = 0, omega = 0                              │
│ Gọi callback / set flag                                 │
└─────────────────────────────────────────────────────────┘

HELPER: wrap_pi(angle)
  while (angle >  π) angle -= 2π
  while (angle < -π) angle += 2π
  return angle
```

**Test:**
```
1. setTarget(0.5, 0) → xe quay hướng → đi thẳng 0.5m → dừng
2. setTarget(0, 0.3) → xe quay 90° → đi 0.3m → dừng
3. setTarget(-0.5, 0.5) → xe quay ~135° → đi → dừng
4. Sai số cuối: < 3cm
```

---

### 5.2 — Navigator: Crab Walk Mode (Mecanum đặc biệt)

**Thuật toán:**
```
// Không xoay — chỉ trượt chéo bằng Mecanum
dx = targetX - posX
dy = targetY - posY
distance = sqrt(dx² + dy²)

// Body frame velocity (relative to current heading)
vx_world = dx / distance × speed
vy_world = dy / distance × speed

// World → Body frame (ngược với Odometry)
vx_body =  vx_world × cos(yaw) + vy_world × sin(yaw)
vy_body = -vx_world × sin(yaw) + vy_world × cos(yaw)

omega = 0  // Không xoay!
```

---

### 5.3 — LineFollower: PID dò line 5 mắt

**File mới:** Tích hợp vào `Navigator` hoặc tạo riêng `lib/service/LineFollower.h/.cpp`

**Input:** `lineData` (uint8_t, 5 bit: S4 S3 S2 S1 S0)
**Output:** `omega` (rad/s) để bẻ lái, `vx` (m/s) tốc độ tiến

**Thuật toán Weighted Average:**
```
BƯỚC 1: Parse lineData thành 5 sensor
  sensor[0] = (lineData >> 0) & 1;  // Ngoài cùng phải
  sensor[1] = (lineData >> 1) & 1;
  sensor[2] = (lineData >> 2) & 1;  // Giữa
  sensor[3] = (lineData >> 3) & 1;
  sensor[4] = (lineData >> 4) & 1;  // Ngoài cùng trái

BƯỚC 2: Tính Weighted Average
  weights[] = {-2.0, -1.0, 0.0, +1.0, +2.0}

  numerator   = Σ(sensor[i] × weight[i])
  denominator = Σ(sensor[i])

  IF denominator == 0:
    // Mất line hoàn toàn!
    → Giữ hướng quẹo cuối cùng (left/right)
    → Hoặc dừng + cảnh báo
  ELSE:
    linePos = numerator / denominator    // [-2.0, +2.0]

BƯỚC 3: PID tính omega
  omega = LINE_PID.compute(0.0, linePos, dt)
  // setpoint = 0 (giữa line)
  // measurement = linePos (vị trí hiện tại)
  // output = omega (rad/s)

BƯỚC 4: Giảm tốc khi cua gắt
  curvature = |linePos| / MAX_LINE_ERROR     // 0.0 → 1.0
  speedFactor = 1.0 - curvature × LINE_SPEED_REDUCE_RATIO
  vx = LINE_BASE_SPEED × speedFactor

  // Ví dụ: linePos = ±2.0 → speedFactor = 0.5 → vx = 0.075 m/s
  // linePos = 0 → speedFactor = 1.0 → vx = 0.15 m/s
```

**Test:**
```
1. Đặt xe giữa line → omega ≈ 0, vx = 0.15 m/s
2. Đẩy xe lệch phải → omega < 0 (quẹo trái bù)
3. Cua gấp → vx giảm tự động
4. Mất line → xe dừng hoặc quẹo theo hướng cuối
```

---

## SPRINT 6: ESP-NOW + JOYSTICK 📡

### 6.1 — RadioService: ESP-NOW

**File mới:** `lib/driver/RadioService.h`, `lib/driver/RadioService.cpp`

**Thuật toán:**
```
KHỞI TẠO:
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_now_init();
  esp_now_register_recv_cb(onDataRecv);  // Callback ISR
  esp_now_register_send_cb(onDataSent);

  // Đăng ký peer (Joystick MAC)
  esp_now_peer_info_t peer;
  memcpy(peer.peer_addr, JOYSTICK_MAC, 6);
  peer.channel = 0;
  peer.encrypt = false;
  esp_now_add_peer(&peer);

NHẬN (ISR callback — ngắn nhất có thể):
  void onDataRecv(const uint8_t *mac, const uint8_t *data, int len) {
      if (len == sizeof(ControlPacket_t)) {
          memcpy(&m_pendingCmd, data, len);
          m_newCmd = true;  // volatile flag
      }
  }

GỬI TELEMETRY (mỗi 30ms, trong Task_Radio):
  TelemetryPacket_t telem;
  telem.posX_m = state.posX_m;
  telem.posY_m = state.posY_m;
  // ... fill all fields ...
  esp_now_send(peerAddr, (uint8_t*)&telem, sizeof(telem));

UPDATE (mỗi 30ms):
  bool update(const RobotState_t& state, RobotCommand_t& cmdOut) {
      sendTelemetry(state);
      if (m_newCmd) {
          m_newCmd = false;
          cmdOut = convertToRobotCmd(m_pendingCmd);
          return true;
      }
      return false;
  }
```

---

## SPRINT 7: PRODUCTION POLISH 🏆

### 7.1 — RobotMaster State Machine

**File mới:** `lib/app/RobotMaster.h`, `lib/app/RobotMaster.cpp`

**Thuật toán FSM:**
```
          ┌───── button_mode ──────┐
          ▼                        │
    ┌──────────┐  mode=1  ┌───────┴────┐  mode=2  ┌──────────┐
    │  MANUAL  │ ───────→ │ AUTO_LINE  │ ───────→ │ AUTO_POSE│
    └────┬─────┘          └─────┬──────┘          └─────┬────┘
         │                      │                       │
    obstacle OR           obstacle OR              obstacle OR
    RF_lost OR            RF_lost                  RF_lost
    UART_lost                                           │
         │                      │                       │
         ▼                      ▼                       ▼
    ┌──────────┐          ┌──────────┐            ┌──────────┐
    │EMERGENCY │          │EMERGENCY │            │EMERGENCY │
    └────┬─────┘          └──────────┘            └──────────┘
         │
    clear_all (no obstacle + RF_ok + UART_ok)
         ▼
    ┌──────────┐
    │  MANUAL  │ (luôn về Manual khi clear)
    └──────────┘

ENTRY/EXIT ACTIONS:
  → Enter EMERGENCY:
      motorDriver.stopAll()
      buzzerDriver.setPattern(BUZZER_PATTERN_EMERGENCY)
      pidFL.reset(); pidFR.reset(); pidRL.reset(); pidRR.reset();

  → Exit EMERGENCY:
      buzzerDriver.setPattern(BUZZER_OFF)
      odometry.reset()  // (tuỳ chọn)

  → Enter AUTO_LINE:
      linePID.reset()

  → Enter AUTO_POSE:
      navigator.reset()
      headingPID.reset()
```

### 7.2 — NVS (Non-Volatile Storage)

```
Lưu vào Flash:
  - PID Kp/Ki/Kd (velocity, heading, line)
  - Encoder DIR
  - Motor DIR
  - GyroZ bias
  - WiFi SSID/Password

API:
  Preferences prefs;
  prefs.begin("retocar", false);
  prefs.putFloat("vel_kp", VEL_PID_KP);
  float kp = prefs.getFloat("vel_kp", VEL_PID_KP);  // default
  prefs.end();
```

### 7.3 — Battery Monitor

```
THUẬT TOÁN:
  battery_mv = g_robotState.battery_mv;  // Từ STM32 ADC

  IF battery_mv < LOW_BAT_MV (6400mV):
      buzzerDriver.setPattern(BUZZER_PATTERN_LOW_BAT);
      g_slaveCmd.ledStatus = LED_LOW_BAT;  // LED đỏ nhấp nháy

  IF battery_mv < CRITICAL_BAT_MV (6000mV):
      g_robotCmd.mode = MODE_EMERGENCY;    // Dừng xe bảo vệ pin
```

---

## ACCEPTANCE CRITERIA (Tiêu chí nghiệm thu cuối)

| # | Tiêu chí | Phép đo | Ngưỡng |
|:---:|:---|:---|:---:|
| AC1 | Độ trễ Joystick → Motor | Timestamp ESP-NOW recv → PWM output | < 50ms |
| AC2 | Phanh Emergency | Siêu âm detect → Motor stop | < 50ms |
| AC3 | Đi thẳng 2m | Sai lệch ngang | < 3cm |
| AC4 | Xoay 360° | Sai số yaw cuối | < 3° |
| AC5 | GoTo XY 1m | Sai số vị trí cuối | < 3cm |
| AC6 | Dò line | Hoàn thành track hình 8 | Không mất line |
| AC7 | Mất RF | Xe dừng an toàn | Trong 500ms |
| AC8 | Pin yếu | Cảnh báo buzzer + LED | < 6.4V trigger |
| AC9 | Chạy liên tục | Không treo/crash | > 30 phút |
