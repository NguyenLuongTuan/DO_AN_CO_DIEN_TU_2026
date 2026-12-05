# BÁO CÁO TIẾN ĐỘ ĐỒ ÁN CHUYÊN NGÀNH CƠ ĐIỆN TỬ
**Đề tài:** Thiết kế và chế tạo xe tự hành AGV (Automated Guided Vehicle) điều hướng bám line, nhận diện trạm bằng RFID và giám sát qua Web Server

---

## 1. Thông tin chung & Mục tiêu đề tài

| Hạng mục | Thông tin |
| :--- | :--- |
| **Tên đề tài** | Xe tự hành AGV bám line, tránh vật cản và giao nhận hàng theo trạm RFID |
| **Nhóm thực hiện** | *(Điền tên nhóm)* |
| **Thành viên** | 1. *(Họ tên – MSSV)*<br>2. *(Họ tên – MSSV)*<br>3. *(Họ tên – MSSV)* |
| **Giảng viên hướng dẫn** | *(Điền tên GVHD)* |
| **Ngày báo cáo** | 05/12/2026 |

**Mục tiêu đề tài:**
- Thiết kế phần cứng và mạch điều khiển trung tâm sử dụng vi điều khiển ESP32 tích hợp các khối: truyền động 2 bánh độc lập có hồi tiếp encoder, dò line 5 kênh, tránh vật cản siêu âm, nhận diện trạm RFID và cơ cấu kẹp hàng Servo.
- Xây dựng thuật toán điều khiển vòng kín PID ổn định vận tốc hai bánh và thuật toán bám đường theo vạch kẻ.
- Phát triển giao diện Web Server nội bộ (ESP32 phát WiFi Access Point) cho phép điều khiển vận hành, chọn lộ trình trạm (A, B, C) và giám sát thông số cảm biến theo thời gian thực.

---

## 2. Kiến trúc hệ thống & Phân bổ phần cứng

### 2.1. Sơ đồ khối tổng quát
Hệ thống gồm 4 khối chính kết nối trực tiếp về vi điều khiển trung tâm ESP32 DevKit V1:
1. **Khối nguồn:** Pin 12V cấp trực tiếp cho mạch công suất động cơ (VM của TB6612FNG) và qua mạch hạ áp Buck DC-DC 5A XL4015 xuống 5V để cấp cho cảm biến, Servo SG90 và bo ESP32.
2. **Khối cảm biến:** Mảng 5 mắt hồng ngoại TCRT5000L (qua bộ chuyển mức logic WCMCU-0108 / TXS0108E từ 5V về 3.3V), cảm biến siêu âm HC-SR04 (chân ECHO qua cầu phân áp R1 = 1kΩ, R2 = 2kΩ), đầu đọc RFID RC522 giao tiếp SPI, và 2 bộ Encoder quang/từ gắn trên động cơ.
3. **Khối chấp hành:** Mạch cầu H TB6612FNG điều khiển 2 động cơ DC giảm tốc GB37-520; Servo SG90 điều khiển tay kẹp 2 ngón.
4. **Khối giao tiếp:** ESP32 tự phát WiFi AP (`AGV_Control`) phục vụ Web Server tại địa chỉ `192.168.4.1`.

### 2.2. Bảng danh mục phần cứng (BOM chính)

| STT | Tên linh kiện / Module | Số lượng | Thông số kỹ thuật chính | Vai trò trong hệ thống |
| :---: | :--- | :---: | :--- | :--- |
| 1 | ESP32 DevKit V1 (30 chân) | 1 | WiFi/BLE, 3.3V logic | Vi điều khiển trung tâm & Web Server |
| 2 | Driver động cơ TB6612FNG | 1 | 2 kênh cầu H, 1.2A liên tục / 3.2A đỉnh | Điều khiển tốc độ & chiều quay 2 động cơ |
| 3 | Động cơ DC GB37-520 + Encoder | 2 | 12V, 333 RPM, có Encoder 2 kênh A/B | Cơ cấu di chuyển vi sai & hồi tiếp tốc độ |
| 4 | Mảng dò line 5 kênh TCRT5000L | 1 | 5 cặp thu phát hồng ngoại, ngõ ra số | Phát hiện vạch dẫn hướng |
| 5 | Chuyển mức logic TXS0108E (WCMCU-0108) | 1 | 8 kênh hai chiều 5V ↔ 3.3V | Bảo vệ GPIO ESP32 khi đọc tín hiệu TCRT5000L |
| 6 | Cảm biến siêu âm HC-SR04 | 1 | Dải đo 2cm – 400cm, nguồn 5V | Phát hiện vật cản phía trước |
| 7 | Đầu đọc RFID RC522 + 3 thẻ 13.56MHz | 1 + 3 | Giao tiếp SPI, nguồn 3.3V | Nhận diện vị trí các trạm A, B, C |
| 8 | Động cơ Servo SG90 + bộ kẹp 2 ngón | 1 | Nguồn 5V, điều khiển xung PWM 50Hz | Đóng/mở kẹp giữ hàng hóa |
| 9 | Nguồn Pin 12V + Buck XL4015 5A | 1 + 1 | Pin 12V; Buck hạ áp xuống 5V – 5A | Cấp nguồn động lực và nguồn điều khiển |

### 2.3. Bảng phân bổ chân GPIO trên ESP32 DevKit V1

| Khối chức năng | Tín hiệu / Chân module | Chân GPIO ESP32 | Ghi chú kỹ thuật |
| :--- | :--- | :---: | :--- |
| **Driver TB6612FNG** | PWMA | GPIO16 | PWM điều tốc động cơ Trái |
| | AIN1 / AIN2 | GPIO21 / GPIO15 | Điều khiển chiều động cơ Trái |
| | PWMB | GPIO17 | PWM điều tốc động cơ Phải |
| | BIN1 / BIN2 | GPIO12 / GPIO2 | Điều khiển chiều động cơ Phải *(chân Strapping)* |
| | STBY | 3.3V | Nối cứng mức cao 3.3V |
| **Encoder Trái** | Kênh A / Kênh B | GPIO34 / GPIO35 | Chân Input-only, có trở kéo lên ngoài 10kΩ |
| **Encoder Phải** | Kênh A / Kênh B | GPIO36 / GPIO39 | Chân Input-only, có trở kéo lên ngoài 10kΩ |
| **RFID RC522 (SPI)** | SCK / MISO / MOSI | GPIO18 / GPIO19 / GPIO23 | Bus SPI phần cứng VSPI |
| | SS (SDA) / RST | GPIO5 / GPIO22 | Chọn chip & Reset |
| **Siêu âm HC-SR04** | TRIG / ECHO | GPIO14 / GPIO27 | ECHO qua cầu phân áp 1kΩ / 2kΩ về 3.3V |
| **Dò line TCRT5000L** | OUT1 → OUT5 | GPIO32, 33, 25, 26, 4 | Qua module chuyển mức TXS0108E |
| **Servo kẹp SG90** | PWM Signal | GPIO13 | Tần số 50Hz, nguồn 5V từ Buck XL4015 |

---

## 3. Tổng hợp tiến độ hoàn thành theo chức năng

| STT | Hạng mục / Chức năng | Trạng thái hiện tại | Mức độ hoàn thành | Ghi chú thực tế |
| :---: | :--- | :--- | :---: | :--- |
| 1 | Thiết kế mạch & PCB v1 | Đã gia công & hàn linh kiện | 80% | Phát sinh lỗi kết nối ở cụm Servo/RC522 và vấn đề nguồn; đã câu dây tạm để test, đang lên phương án PCB v2. |
| 2 | Dò line 5 kênh TCRT5000L | Đã đấu nối đúng GPIO | 60% | Đọc được tín hiệu nhưng xe chưa bám line ổn định; cần kiểm tra lại logic mức 0/1 và hiệu chỉnh trọng số. |
| 3 | PID điều khiển vận tốc (Encoder) | Đã hoàn thiện giải thuật | 70% | Đã viết code PID và đọc xung ngắt; đang tiến hành chạy thử lấy dữ liệu CSV để tinh chỉnh Kp, Ki, Kd. |
| 4 | Tránh vật cản HC-SR04 | Đã kiểm chứng hoạt động | 90% | Đo khoảng cách ổn định qua cầu phân áp, đã tích hợp ngưỡng cảnh báo (<40cm) và dừng khẩn (<15cm). |
| 5 | Nhận diện trạm RFID RC522 | Đã kiểm chứng hoạt động | 90% | Đọc tốt UID 3 thẻ trạm A, B, C sau khi câu dây khắc phục lỗi trên PCB v1. |
| 6 | Cơ cấu kẹp Servo SG90 | Đã kiểm chứng hoạt động | 90% | Đóng/mở mượt mà góc 30° – 100° sau khi tách dây nguồn và tín hiệu khỏi vùng lỗi PCB v1. |
| 7 | Web Server giám sát & điều khiển | Đang tích hợp | 75% | ESP32 phát AP ổn định; đang đồng bộ dữ liệu cảm biến và nút điều khiển từ giao diện Web vào vòng lặp chính. |

---

## 4. Kết quả kiểm thử từng khối phần cứng

*(Ghi chú: Thực hiện chạy các chế độ tương ứng trong firmware `agv_test_esp32.ino` qua Serial Monitor 115200 baud và điền số liệu đo thực tế vào bảng dưới đây trước khi nộp).*

| Khối chức năng | Phương pháp test (Lệnh Serial) | Thông số đo thực tế | Đánh giá |
| :--- | :--- | :--- | :--- |
| **Nguồn hệ thống** | Đo áp ngõ ra XL4015 và chân 3.3V ESP32 khi có tải bằng đồng hồ VOM | `Vin = ... V`, `V_buck = ... V`, `V_3V3 = ... V` | *(Đạt / Chưa đạt)* |
| **Động cơ & TB6612FNG** | Lệnh `m`: chạy tiến 2s – dừng – lùi 2s ở PWM = 100/255 | `Dòng không tải: ... A`, `Chiều quay: ...` | *(Đạt / Chưa đạt)* |
| **Encoder 2 bánh** | Lệnh `e`: quay bánh hoặc chạy thử 5s, đọc số xung và RPM quy đổi | `Xung/vòng: ...`, `Sai số Trái/Phải: ... %` | *(Đạt / Chưa đạt)* |
| **Cảm biến line 5 kênh** | Lệnh `l`: đặt xe trên vạch đen và nền trắng, kiểm tra trạng thái 5 mắt & `error` | `Mức vạch đen: ...`, `Mức nền trắng: ...` | *(Đạt / Chưa đạt)* |
| **Siêu âm HC-SR04** | Lệnh `u`: đặt vật cản tại các mốc 10cm, 15cm, 30cm, 50cm và so sánh thước | `Sai số trung bình: ... cm` | *(Đạt / Chưa đạt)* |
| **RFID RC522** | Lệnh `r`: quét lần lượt 3 thẻ trạm A, B, C | `UID A: ...`, `UID B: ...`, `UID C: ...` | *(Đạt / Chưa đạt)* |
| **Servo kẹp SG90** | Lệnh `s`: test đóng/mở góc 30° và 100° có kẹp thử vật mẫu | `Góc mở: ...°`, `Góc kẹp: ...°`, `Độ giữ: ...` | *(Đạt / Chưa đạt)* |
| **PID vận tốc** | Lệnh `p`: chạy setpoint 80 RPM trong 5s, xuất CSV kiểm tra độ vọt lố & xác lập | `Thời gian xác lập: ... s`, `Sai số xác lập: ... RPM` | *(Đạt / Chưa đạt)* |
| **Web Server (AP)** | Kết nối WiFi `AGV_Control`, truy cập `192.168.4.1`, thử các nút điều khiển | `Độ trễ cập nhật: ... ms`, `Phản hồi nút: ...` | *(Đạt / Chưa đạt)* |

---

## 5. Phân tích sự cố phần cứng trên PCB v1 & Phương án khắc phục

Trong quá trình kiểm tra mạch in PCB v1, nhóm đã phát hiện và khoanh vùng được các sự cố sau:

### 5.1. Lỗi cụm Servo SG90 và đầu đọc RFID RC522 không hoạt động trên PCB
- **Hiện tượng:** Khi cắm trực tiếp vào header trên PCB v1, Servo không nhúc nhích và RC522 không khởi tạo được giao tiếp SPI.
- **Nguyên nhân:** Thiếu đường nối mass (GND) chung/phủ đồng (copper pour) tại cụm chân cắm này và sai khác thứ tự chân trên footprint thiết kế so với module thực tế.
- **Khắc phục tạm thời (phục vụ demo):** Cắt/bỏ qua đường mạch lỗi trên PCB, sử dụng dây cắm test (jumper) câu trực tiếp tín hiệu từ chân ESP32 ra Servo và RC522, đồng thời nối mass trực tiếp về điểm GND chung của nguồn Buck. Cả hai khối đã hoạt động ổn định.

### 5.2. Sự cố làm hỏng 3–4 bo ESP32 và hiện tượng nóng IC trên bo
- **Hiện tượng:** Khi cấp nguồn thử nghiệm trên PCB v1, chip ổn áp và vi điều khiển ESP32 nóng nhanh, dẫn đến hỏng 3–4 bo mạch.
- **Nguyên nhân đã khoanh vùng:**
  1. **Lật gương đế cắm (Mirrored Footprint):** Hàng rào chân cắm ESP32 bị thiết kế lật ngược chiều, gây cấp nhầm cực tính nguồn/tín hiệu khi cắm trực tiếp không kiểm tra lại.
  2. **Quá tải IC ổn áp 3.3V trên bo ESP32:** Sử dụng đường 3.3V lấy ra từ chân `3V3` của DevKit để nuôi đồng thời nhiều tải ngoại vi (RC522, logic STBY, tham chiếu TXS0108E, kéo lên Encoder) vượt quá dòng định mức của IC AMS1117-3.3 trên bo.
  3. **Xung đột nguồn USB và nguồn ngoài 5V:** Cắm cáp USB nạp code/debug từ máy tính song song với nguồn 5V từ mạch hạ áp XL4015 mà không có diode chống ngược dòng (Schottky diode) trên đường `VIN`/`5V`.
  4. **Rủi ro hở mass tại cầu phân áp HC-SR04:** Nếu chân GND của cầu phân áp R1=1kΩ / R2=2kΩ bị hở hoặc tiếp xúc kém, điện áp 5V từ chân `ECHO` sẽ đi thẳng vào `GPIO27` gây quá áp phá hỏng chân I/O của ESP32.
  5. **Chân Strapping (GPIO2, GPIO12):** Dùng cho `BIN1`, `BIN2` của TB6612FNG khiến động cơ bị giật nhẹ hoặc ảnh hưởng quá trình boot nếu không kéo mức logic an toàn ngay đầu `setup()`.
- **Khắc phục tạm thời:** Tách test từng khối riêng lẻ qua mạch test ngoài; luôn ngắt nguồn 12V/5V ngoài (hoặc chỉ nối chung GND) khi cắm USB nạp code; dùng đồng hồ đo thông mạch GND cầu phân áp trước khi cấp nguồn; bổ sung lệnh kéo toàn bộ chân điều khiển động cơ về `LOW` ngay dòng đầu tiên của `setup()`.

### 5.3. Nguyên nhân bám line chưa chuẩn
- **Hiện tượng:** Cảm biến đã đấu đúng GPIO nhưng xe chạy lệch hoặc không bám theo vạch.
- **Nguyên nhân:** Chưa xác định chắc chắn mức logic xuất ra của mạch TCRT5000L qua TXS0108E khi gặp vạch đen (mức `0` hay `1`), độ cao lắp đặt mắt cảm biến so với mặt sân chưa đồng đều, và các hằng số trọng số/hệ số P (`Kp_line`) chưa được hiệu chỉnh theo tốc độ thực tế.
- **Khắc phục tạm thời:** Bổ sung chế độ debug `l` và macro `#define LINE_ACTIVE_LOW` trong code test để kiểm tra trực tiếp từng mắt cảm biến và đảo logic nhanh chóng.

### 5.4. Danh mục chỉnh sửa bắt buộc cho bản mạch PCB v2
1. Sửa lại footprint đế cắm ESP32 đúng chiều nhìn từ mặt trên (Top View), kiểm tra đối chiếu 100% với bản vẽ kích thước ESP32 DevKit V1 30 chân.
2. Bổ sung IC ổn áp 3.3V rời (ví dụ AMS1117-3.3 hoặc LM1117-3.3 kèm tụ lọc) trên PCB v2 lấy nguồn từ 5V Buck XL4015 để nuôi riêng cho RC522 và các khối logic 3.3V, giảm tải hoàn toàn cho bo ESP32.
3. Thêm Diode Schottky (như SS34 hoặc 1N5819) trên đường cấp nguồn 5V vào chân `VIN` của ESP32 để chống xung đột khi cắm đồng thời cáp USB.
4. Kiểm tra kỹ nối thông GND (Copper Pour + Via khâu mass) cho toàn bộ cụm Servo SG90, RC522 và chân mass của cầu phân áp HC-SR04.
5. Cân nhắc bố trí lại chân `BIN1` (hiện đang ở GPIO12 – strapping pin nhạy cảm khi khởi động) sang chân GPIO an toàn hơn nếu không bị ràng buộc cơ khí, hoặc thêm trở kéo xuống 10kΩ tại GPIO12.

---

## 6. Kế hoạch triển khai hoàn thiện giai đoạn tiếp theo

| Giai đoạn | Công việc cụ thể | Kết quả đầu ra dự kiến |
| :---: | :--- | :--- |
| **Tuần 1** | - Chạy test từng khối bằng `agv_test_esp32.ino` và điền đầy đủ bảng thông số thực nghiệm.<br>- Xác định chính xác logic TCRT5000L và cân chỉnh độ cao gá cảm biến line. | Hoàn thành kiểm thử phần cứng & chốt thông số cảm biến. |
| **Tuần 2** | - Thu thập dữ liệu CSV từ chế độ test PID (`p`), vẽ đồ thị đáp ứng tốc độ hai bánh.<br>- Tinh chỉnh bộ thông số `Kp, Ki, Kd` cho vận tốc và `Kp_line, Kd_line` cho bám đường. | Xe bám line mượt tại tốc độ mục tiêu, sai số 2 bánh < 5%. |
| **Tuần 3** | - Thiết kế, đặt gia công và hàn hoàn thiện bản mạch **PCB v2** đã khắc phục toàn bộ lỗi của v1.<br>- Lắp ráp cố định hệ thống cơ khí, đi dây gọn gàng. | Phần cứng ổn định, không còn dây câu tạm, không nóng ESP32. |
| **Tuần 4** | - Tích hợp hoàn chỉnh chu trình: Nhận lệnh lộ trình từ Web → Bám line → Dừng tại trạm RFID A/B/C → Đóng/mở kẹp hàng → Tránh vật cản.<br>- Đo đạc thực nghiệm sai số bám đường (mm) và tải trọng kẹp tối đa (gram) để hoàn thiện báo cáo cuối kỳ. | Hoàn thiện sản phẩm demo & báo cáo nghiệm thu đồ án. |
