# 🔄 SPRINT WORKFLOW — Quy Trình Mỗi Session Coding

> Quy trình 6 bước cho mỗi lần ngồi code. Tuân thủ nghiêm ngặt để tránh code vào sai chỗ, gây bug regression.

---

## Sơ đồ tổng quát

```
┌───────────┐   ┌───────────┐   ┌───────────┐
│ BƯỚC 1    │──→│ BƯỚC 2    │──→│ BƯỚC 3    │
│ CHỌN ROLE │   │ XÁC ĐỊNH  │   │ CUNG CẤP  │
│           │   │ TASK      │   │ CONTEXT    │
└───────────┘   └───────────┘   └───────────┘
                                      │
┌───────────┐   ┌───────────┐   ┌─────▼─────┐
│ BƯỚC 6    │◄──│ BƯỚC 5    │◄──│ BƯỚC 4    │
│ GHI LOG   │   │ REVIEW    │   │ CODE      │
│           │   │           │   │           │
└───────────┘   └───────────┘   └───────────┘
```

---

## BƯỚC 1: CHỌN ROLE 🎭

Đọc file role phù hợp trong `viberCode/01_roles/`:

| Bạn muốn làm gì? | Đọc file |
|:---|:---|
| Thiết kế module mới, quyết định file nào ở tầng nào | `01_System_Architect.md` |
| Viết code C/C++ firmware | `02_Embedded_C_Engineer.md` |
| Review code vừa viết, tìm bug | `03_QA_Reviewer.md` |
| Tách code, đổi thuật toán, sửa cấu trúc | `04_Refactor_Specialist.md` |

### Prompt mẫu cho AI:
```
Hãy đọc file viberCode/01_roles/02_Embedded_C_Engineer.md
rồi giúp tôi viết module [tên module] theo đúng conventions.
```

---

## BƯỚC 2: XÁC ĐỊNH TASK 📋

Mở file `viberCode/03_processes/01_Development_Roadmap.md` → tìm task tiếp theo.

Hoặc mở `viberCode/04_tracking/01_Project_Roadmap.md` → tìm `[ ]` chưa xong.

### Quy tắc chọn task:
1. **Ưu tiên CRITICAL bug** trước feature mới
2. **1 session = 1 micro-task** (vd: 4.1, không phải cả Sprint 4)
3. Đọc kỹ **Input / Output / Thuật toán / Test** của task đó

### Prompt mẫu:
```
Hãy đọc file viberCode/03_processes/01_Development_Roadmap.md,
tìm task 4.2 (Viết lại IMUDriver bằng thanh ghi).
Giúp tôi implement theo đúng thuật toán mô tả trong đó.
```

---

## BƯỚC 3: CUNG CẤP CONTEXT 📚

Cho AI đọc các file liên quan TRƯỚC khi code:

### Context bắt buộc (mọi task):
```
Đọc các file:
- lib/common/DataStructs.h    (struct dùng chung)
- lib/common/PinConfig.h      (GPIO mapping)
- lib/common/TuningConfig.h   (hằng số tuning)
- src/main.cpp                (nơi gọi module)
```

### Context theo task:

| Task liên quan đến | File cần đọc thêm |
|:---|:---|
| Motor / PWM | `lib/driver/MotorDriver.h/.cpp` |
| IMU / Yaw | `lib/driver/IMUDriver.h/.cpp` |
| UART / STM32 | `lib/driver/SlaveComm.h/.cpp` |
| Siêu âm | `lib/driver/UltrasonicDriver.h/.cpp` |
| PID | `lib/service/PIDController.h/.cpp` |
| Kinematics | `lib/service/Kinematics.h/.cpp` |
| Odometry | `lib/service/Odometry.h/.cpp` |
| WebDebug | `lib/app/WebDebugService.h/.cpp` |

### Prompt mẫu:
```
Đọc các file sau đây để hiểu context:
- lib/driver/IMUDriver.h
- lib/driver/IMUDriver.cpp
- lib/common/TuningConfig.h
- src/main.cpp (dòng 160-300)

Sau đó giúp tôi viết lại IMUDriver bằng thanh ghi theo task 4.2 trong Roadmap.
```

---

## BƯỚC 4: CODE ⌨️

### Quy tắc khi code:

1. **Một file một lúc** — không sửa 5 file cùng lúc
2. **Compile sau mỗi thay đổi** — `pio run` để bắt lỗi sớm
3. **Backward compatible** — dùng `#if` flag nếu thay đổi lớn
4. **Comment TẠI SAO** — không comment cái gì

### Prompt mẫu cho từng loại task:

#### Viết module mới:
```
Dựa trên role 02_Embedded_C_Engineer.md và task 4.2 trong Roadmap:
Viết lại IMUDriver.h và IMUDriver.cpp bằng thanh ghi.
Giữ nguyên API: begin(), readYaw(float&, float&).
Thêm: calibrate(), ZUPT, Complementary Filter.
```

#### Fix bug:
```
Dựa trên role 04_Refactor_Specialist.md và task 4.3 trong Roadmap:
Sửa IMU timing trong main.cpp:
- Di chuyển imuDriver.readYaw() lên TRƯỚC odometry.update()
- Xóa float yawRad = 0.0f hardcode
```

#### Thêm tính năng:
```
Dựa trên role 01_System_Architect.md:
Thiết kế module Navigator (lib/service/Navigator.h/.cpp).
Trả lời 5 câu hỏi checklist trước, rồi code.
```

---

## BƯỚC 5: REVIEW 🔍

Sau khi code xong, gọi QA Reviewer:

### Prompt mẫu:
```
Hãy đọc file viberCode/01_roles/03_QA_Reviewer.md
rồi review đoạn code tôi vừa sửa:
- [file1.h/.cpp]
- [file2.h/.cpp]

Trả lời theo format QA Report trong skill đó.
Đặc biệt kiểm tra:
- Mutex coverage
- Core 1 purity (không Serial/delay)
- PWM bounds
- Encoder direction
```

### Quy tắc review:
- **CRITICAL** phải fix hết → không flash lên board nếu còn Critical
- **WARNING** nên fix → chấp nhận tạm nếu không ảnh hưởng test hiện tại
- **INFO** → ghi TODO, fix sau

---

## BƯỚC 6: GHI LOG 📝

Cập nhật 2 file tracking:

### File 1: `04_tracking/01_Project_Roadmap.md`
```markdown
Tick [x] cho task vừa xong:
- [x] 4.1 Fix Encoder Direction
- [/] 4.2 Viết lại IMUDriver (đang làm)
- [ ] 4.3 Fix IMU Timing
```

### File 2: `04_tracking/02_Sprint_Log.md`
```markdown
## Session [Ngày] — Sprint 4

### Đã xong
- Task 4.1: Fix Encoder Direction trong Odometry.cpp
  - Thêm ENCODER_DIR[4] array
  - Test: 4 bánh quay tiến → deltaTicks dương ✅

### Vướng
- IMU noise khi motor chạy max → cần test thêm DLPF bandwidth

### Session tiếp
- Tiếp tục task 4.2: Test ZUPT + Complementary Filter
```

---

## Checklist nhanh cho mỗi session

```
☐ 1. Đọc ROLE phù hợp
☐ 2. Mở ROADMAP → chọn 1 micro-task
☐ 3. Cho AI đọc CONTEXT files
☐ 4. CODE theo thuật toán trong Roadmap
☐ 5. REVIEW bằng QA Reviewer
☐ 6. GHI LOG vào tracking/
☐ 7. Compile OK (`pio run`)
☐ 8. (Nếu có board) Flash + test thực tế
```
