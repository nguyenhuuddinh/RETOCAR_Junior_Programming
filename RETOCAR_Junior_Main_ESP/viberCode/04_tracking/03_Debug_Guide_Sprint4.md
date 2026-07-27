# 🔧 SPRINT 4 — HƯỚNG DẪN DEBUG

> Tài liệu này hướng dẫn cách debug từng module sau khi flash firmware Sprint 4.

---

## 1. Chuẩn Bị

### Flash firmware
```bash
# Từ thư mục project
pio run --target upload
```

### Mở Serial Monitor
```bash
pio device monitor --baud 115200
```

### Bật Debug mode
Trong [TuningConfig.h](file:///d:/RETOCAR_V2/RETOCAR_Junior_Programming/RETOCAR_Junior_Main_ESP/lib/common/TuningConfig.h):
```c
#define DEBUG_SPRINT4    1   // Bật log D1-D5 mỗi 500ms
```

---

## 2. Đọc Debug Tags

Mở Serial Monitor sẽ thấy 5 dòng debug mỗi 500ms:

```
[SYS] Yaw=12.3° | US=25.4cm | Bat=7200mV | UART=OK | Heap=280000
[D1-ENC] FL=1234 FR=-1200 RL=-1180 RR=1220
[D2-IMU] GyroZ=0.15°/s | Yaw=12.3°
[D3-TGT] FL=0.100 FR=0.100 RL=0.100 RR=0.100 m/s
[D3-ACT] FL=0.095 FR=0.098 RL=0.092 RR=0.097 m/s
[D4-PWM] FL=185 FR=-185 RL=-185 RR=185
[D5-CYC] Control=420us | Pos=(0.150, 0.020)m
────────────────────────────────────────
```

---

## 3. Checklist Debug Từng Module

### ✅ D1: UART + Encoder (Kiểm tra kết nối STM32)

| Kiểm tra | Mong đợi | Lỗi thường gặp |
|:---|:---|:---|
| `UART=OK` | Hiện OK | `LOST` → Kiểm tra dây TX2/RX2, baud 115200, STM32 có chạy không |
| Encoder thay đổi | Quay bánh → giá trị tăng/giảm | Giá trị không đổi → Encoder hỏng hoặc STM32 không gửi |
| Hướng encoder | FL quay tiến → FL tăng | Giá trị ngược → Kiểm tra `ENCODER_DIR_*` trong TuningConfig.h |

**Test:**
1. Quay tay **bánh FL tiến** → `FL` phải **tăng**
2. Quay tay **bánh FR tiến** → `FR` phải **tăng** (sau khi nhân ENCODER_DIR=-1, giá trị raw sẽ giảm nhưng deltaTicks sẽ dương)
3. Kiểm tra 4 bánh đều phản ứng đúng chiều

**Fix nếu sai chiều:** Đảo dấu `ENCODER_DIR_*` trong [TuningConfig.h:L145-L148](file:///d:/RETOCAR_V2/RETOCAR_Junior_Programming/RETOCAR_Junior_Main_ESP/lib/common/TuningConfig.h)

---

### ✅ D2: IMU GyroZ + Yaw

| Kiểm tra | Mong đợi | Lỗi thường gặp |
|:---|:---|:---|
| GyroZ khi đứng yên | < ±0.5°/s | Lớn hơn → Calibrate thất bại, tăng `IMU_CALIBRATE_SAMPLES` |
| Yaw khi đứng yên | Ổn định, drift < 1°/phút | Drift nhanh → Giảm `GYRO_DLPF_BW` (hiện BW3=42Hz) |
| Xoay 360° | Yaw ≈ ±360° | Sai nhiều → Kiểm tra `IMU_GYRO_SCALE_DPS` |

**Test:**
1. **Đứng yên 30 giây** → Yaw phải ổn định (< 1° drift)
2. **Xoay tay 90° sang phải** → Yaw tăng ~90°
3. **Xoay 360° chậm** → Yaw ≈ 360°
4. **Xoay 360° nhanh** → Yaw ≈ 360° (nếu sai lớn → IMU bị saturation)

**Lưu ý:** ZUPT sẽ tự động ngăn tích phân khi xe đứng yên + GyroZ < 0.5°/s

---

### ✅ D3: PID Target vs Actual Speed

| Kiểm tra | Mong đợi | Lỗi thường gặp |
|:---|:---|:---|
| Khi đứng yên | Target = Actual ≈ 0.000 | Actual dao động → Encoder noise |
| Khi chạy | Actual bám sát Target | Sai lệch lớn → Tuning PID |

**Test PID Velocity:**
1. Gửi lệnh `vx=0.1` từ WebDebug
2. Quan sát `[D3-TGT]` vs `[D3-ACT]`
3. Actual phải bám sát Target trong 200-500ms

**Tuning PID:**
```
Bước 1: Chỉ Kp — tăng cho đến khi bắt đầu rung (oscillate)
Bước 2: Ki — thêm nhỏ để bù steady-state error
Bước 3: Kd — thêm nhỏ để giảm overshoot
```

Sửa trong [TuningConfig.h:L52-L57](file:///d:/RETOCAR_V2/RETOCAR_Junior_Programming/RETOCAR_Junior_Main_ESP/lib/common/TuningConfig.h):
```c
#define VEL_PID_KP    40.0f   // Tăng → phản ứng nhanh hơn
#define VEL_PID_KI     0.5f   // Tăng → bù sai số tĩnh
#define VEL_PID_KD     0.01f  // Tăng → giảm overshoot
```

---

### ✅ D4: PWM Output + Deadband

| Kiểm tra | Mong đợi | Lỗi thường gặp |
|:---|:---|:---|
| Khi đứng yên | PWM = 0 0 0 0 | Khác 0 → PID không reset khi target=0 |
| Khi chạy tiến | FL>0, FR<0, RL<0, RR>0 | Ngược → Motor wiring hoặc ENCODER_DIR sai |
| Giá trị PWM | 140-255 (sau deadband) | <140 → Deadband MOTOR_MIN_PWM quá cao |

**Kiểm tra hướng bánh:**
- **Tiến (vx>0):** FL=+, FR=-, RL=-, RR=+ (Mecanum forward)
- **Crab trái (vy>0):** FL=-, FR=-, RL=+, RR=+
- **Xoay phải (omega>0):** FL=+, FR=+, RL=+, RR=+

---

### ✅ D5: Cycle Time + Position

| Kiểm tra | Mong đợi | Lỗi thường gặp |
|:---|:---|:---|
| Control cycle | < 2000us (2ms) | >5000us → I2C timeout, giảm clock hoặc check dây |
| Position | Tăng dần khi chạy | Không đổi → Odometry hoặc Encoder lỗi |

---

## 4. Quy Trình Debug Hoàn Chỉnh

```
Flash → Bật Serial Monitor
         ↓
    [1] Kiểm tra UART=OK?  ──── LOST → Fix dây/STM32
         ↓ OK
    [2] Kiểm tra Encoder   ──── Không đổi → Fix encoder hardware
         ↓ OK
    [3] Kiểm tra IMU        ──── Drift nhanh → Re-calibrate / DLPF
         ↓ OK
    [4] Test chạy thẳng     ──── Lệch → Fix ENCODER_DIR / PID
         ↓ OK
    [5] Test xoay 360°      ──── Sai > 5° → Fix IMU scale / filter
         ↓ OK
    ✅ Sprint 4 DONE → Comment DEBUG_SPRINT4 → Chuyển Sprint 5
```

---

## 5. Tắt Debug Khi Xong

Khi debug hoàn tất, đặt:
```c
#define DEBUG_SPRINT4    0   // Tắt log D1-D5
```

Hoặc comment toàn bộ khối `#if DEBUG_SPRINT4` trong [main.cpp](file:///d:/RETOCAR_V2/RETOCAR_Junior_Programming/RETOCAR_Junior_Main_ESP/src/main.cpp) nếu muốn giảm flash size.

---

## 6. Web Debug (Thay thế Serial)

Nếu không muốn cắm dây USB, bật WiFi debug:
1. Đặt `USE_WEB_DEBUG 1` trong TuningConfig.h
2. Flash → Kết nối WiFi `RETOCAR_Junior` (pass: `12345678`)
3. Mở browser: `http://192.168.4.1`
4. Dùng Joystick HTML5 để điều khiển + xem telemetry JSON real-time
