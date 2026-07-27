# **KIẾN TRÚC CHƯƠNG TRÌNH STM32**

## 1\. PHÂN TẦNG KIẾN TRÚC (SOFTWARE LAYERS)

Để đảm bảo tính thời gian thực và độ tin cậy của dữ liệu phản hồi (Feedback), chương trình được chia làm 3 lớp xử lý:

- **Lớp Driver (Hardware Abstraction Layer):** Cấu hình trực tiếp các thanh ghi ngoại vi.
  - **Timers (TIM1, 2, 3, 4):** Cấu hình chế độ **Encoder Mode** để đếm xung phần cứng.
  - **ADC:** Đọc điện áp Pin (VBAT) qua mạch phân áp.
  - **GPIO:** Đọc 05 mắt dò Line và điều khiển LED RGB/Xi-nhan.
  - **UART + DMA:** Truyền dữ liệu tốc độ cao không gây nghẽn CPU.
- **Lớp Service (Middleware):** Xử lý và làm sạch dữ liệu.
  - **Encoder Manager:** Quản lý giá trị tích lũy của 4 bộ đếm, xử lý hiện tượng tràn số (Overflow).
  - **Filter Service:**
    - Áp dụng thuật toán Majority Voting để lọc Cảm biến Line để tránh các tín hiệu ảo từ ánh sáng môi trường.
    - Áp dụng thuật toán Median Filter (Lọc trung vị) kết hợp Threshold Checking cho Encoder
    - Áp dụng thuật toán Trung bình động lũy thừa (EMA) cho đọc điện áp Pin
  - **Protocol Manager:** Đóng gói dữ liệu cảm biến kèm mã kiểm tra lỗi **CRC8**.
- **Lớp Application (Task Dispatcher):** Điều phối hoạt động theo chu kỳ.
  - Đảm bảo việc đẩy dữ liệu lên Master diễn ra đúng chu kỳ (10ms - 20ms).

## 2\. THIẾT KẾ MÁY TRẠNG THÁI (FINITE STATE MACHINE)

Trong vai trò mới, máy trạng thái của Slave được tối giản hóa để tập trung vào việc báo cáo thông tin:

- **STATE_INIT (Khởi tạo):**
  - Khởi động 4 Timer Encoder, xóa các bộ đếm về 0.
  - Khởi tạo UART DMA ở chế độ Idle Line để sẵn sàng nhận lệnh từ Master.
- **STATE_ACTIVE (Thu thập & Báo cáo):**
  - **Công việc định kỳ (10ms):** Đọc xung 4 bánh, đọc trạng thái 5 mắt Line, đọc điện áp Pin.
  - **Truyền thông:** Đẩy gói tin Telemetry lên Master.
  - **Thực thi lệnh:** Cập nhật màu LED RGB dựa trên yêu cầu từ Master
- **STATE_FAULT (Báo lỗi):**
  - Kích hoạt khi mất kết nối UART với Master > 500ms hoặc điện áp Pin dưới ngưỡng an toàn.
  - Đưa toàn bộ tín hiệu báo hiệu về trạng thái cảnh báo (LED Đỏ nháy nhanh).

## 3\. QUẢN LÝ NGOẠI VI (PERIPHERAL CONFIGURATION)

Để đáp ứng tốc độ phản hồi cần thiết cho thuật toán Odometry trên Master, các ngoại vi được cấu hình chuyên sâu:

- **Encoder (Hardware Timers):**
  - Sử dụng cả 2 kênh (Combined Channels) của Timer để đạt độ phân giải tối đa (x4).
  - Bật bộ lọc nhiễu **Input Filter** để loại bỏ nhiễu điện từ phát ra từ chổi than của motor TT.
- **UART2 + DMA (Communication):**
  - **TX DMA:** Master yêu cầu dữ liệu rất thường xuyên (100Hz), do đó việc dùng DMA là bắt buộc để tránh làm trôi nhịp đọc Encoder.
  - **RX DMA (Idle Line):** Nhận lệnh điều khiển LED/Buzzer từ Master một cách linh hoạt mà không cần biết trước độ dài gói tin.
- **ADC (Battery Monitor):**
  - Sử dụng chế độ Scan hoặc ngắt ADC để cập nhật mức pin mỗi 100ms.

## 4\. GIAO THỨC TRUYỀN THÔNG (SLAVE PUSH MODEL)

Slave không đợi Master hỏi mà chủ động đẩy dữ liệu theo nhịp thời gian cố định. Điều này cực kỳ quan trọng để Master tính toán vận tốc bánh xe một cách chính xác.

**Cấu trúc gói tin Telemetry (Slave → Master) - Dùng Struct:**

- **Header:** 0xAA (Nhận diện gói tin).
- **Encoder Data:** 4 biến int32_t chứa giá trị tích lũy của 4 bánh.
- **Line Data:** 1 biến uint8_t (mỗi bit đại diện cho 1 mắt dò line).
- **Voltage:** 1 biến uint16_t (giá trị ADC pin).
- **Checksum:** CRC8 (Kiểm tra toàn vẹn dữ liệu).

## 5\. LƯU Ý KỸ THUẬT KHI LẬP TRÌNH

- **Xử lý đảo hướng:** Do các motor Mecanum có hướng lắp đặt khác nhau, Slave nên gửi giá trị xung thô. Việc quy định hướng tiến/lùi nên để Master xử lý trong thuật toán Kinematics.
- **Chống treo UART:** Cần triển khai hàm HAL_UART_ErrorCallback để tự động khởi động lại kênh DMA nếu có nhiễu điện từ làm lỗi khung truyền.