<div align="center">

**ĐẠI HỌC QUỐC GIA HÀ NỘI**  
**TRƯỜNG ĐẠI HỌC CÔNG NGHỆ**  
**KHOA CƠ HỌC KỸ THUẬT VÀ TỰ ĐỘNG HÓA**

---

### BÁO CÁO ĐỒ ÁN CHUYÊN NGÀNH CƠ ĐIỆN TỬ

**ĐỀ TÀI:**  
**THIẾT KẾ XE AGV TỰ HÀNH DÒ LINE, KẸP VÀ VẬN CHUYỂN HÀNG THEO TRẠM DỪNG, GIÁM SÁT QUA WI-FI**

| Hạng mục | Thông tin |
| :--- | :--- |
| **Ngành đào tạo** | Công nghệ Kỹ thuật Cơ điện tử |
| **Nhóm sinh viên thực hiện** | Nguyễn Xuân Tân – MSV: 23021339<br>Nguyễn Lương Tuấn – MSV: 23021349<br>Nguyễn Duy Khánh – MSV: 23021293 |
| **Giảng viên hướng dẫn** | *[Học hàm, học vị và Họ tên GVHD]* |

**HÀ NỘI – 2026**

</div>

---

## TÓM TẮT
Đề tài thiết kế và chế tạo nguyên mẫu xe tự hành AGV quy mô nhỏ phục vụ vận chuyển hàng giữa các trạm cố định, giải quyết bài toán đồng bộ vận tốc hai bánh khi vào cua, dừng đúng vị trí trạm và ổn định nguồn điều khiển. Hệ thống sử dụng vi điều khiển **ESP32 DevKit V1** kết hợp cầu H **TB6612FNG** dẫn động 2 động cơ giảm tốc **GB37-520** (12V, 333 RPM) có Encoder, mảng 5 cảm biến hồng ngoại **TCRT5000L** (qua bộ chuyển mức **TXS0108E**), đầu đọc **RFID RC522**, cảm biến siêu âm **HC-SR04** và cơ cấu kẹp **Servo SG90**. Thuật toán điều khiển gồm 2 vòng lồng nhau (PD bám line vòng ngoài, PID vận tốc Encoder vòng trong) cùng giao diện Web Server qua Wi-Fi Access Point (`192.168.4.1`). Kết quả thử nghiệm bước đầu kiểm chứng được các khối đọc RFID, siêu âm, Servo và điều khiển động cơ; đồng thời khoanh vùng và khắc phục các lỗi phần cứng trên PCB v1 để hoàn thiện sa bàn chạy tích hợp.

**Từ khóa:** Xe tự hành AGV, động học vi sai, PID hai vòng, RFID RC522, ESP32, Web Server.

---

## DANH MỤC TỪ VIẾT TẮT

| Từ viết tắt | Cụm từ đầy đủ | Nghĩa tiếng Việt |
| :--- | :--- | :--- |
| **AGV** | Automated Guided Vehicle | Xe tự hành dẫn hướng tự động |
| **AP** | Access Point | Điểm truy cập Wi-Fi nội bộ |
| **GPIO** | General Purpose Input/Output | Chân vào/ra số đa năng |
| **PCB** | Printed Circuit Board | Bảng mạch in điện tử |
| **PID** | Proportional – Integral – Derivative | Bộ điều khiển Tỉ lệ – Tích phân – Vi phân |
| **PPR** | Pulses Per Revolution | Số xung trên một vòng quay |
| **PWM** | Pulse Width Modulation | Điều chế độ rộng xung |
| **RFID** | Radio Frequency Identification | Nhận dạng qua tần số vô tuyến |
| **SPI** | Serial Peripheral Interface | Giao tiếp ngoại vi nối tiếp đồng bộ |

---

## MỞ ĐẦU
Xe tự hành AGV giữ vai trò then chốt trong tự động hóa vận chuyển nội bộ tại nhà xưởng và kho thông minh. Với quy mô đồ án chuyên ngành Cơ điện tử, bài toán đặt ra là xây dựng nguyên mẫu xe AGV chi phí hợp lý nhưng vẫn đảm bảo ba yêu cầu cốt lõi: bám vạch dẫn hướng ổn định qua góc cua, định vị chính xác trạm dừng để thực hiện thao tác kẹp/thả hàng, và dừng an toàn trước vật cản.

Báo cáo gồm 4 chương:
- **Chương 1:** Cơ sở lý thuyết dẫn đường, động học vi sai và điều khiển PID.
- **Chương 2:** Phân tích yêu cầu, kiến trúc phần cứng, nguồn và phân bổ chân ESP32.
- **Chương 3:** Thiết kế mạch in PCB, cơ khí, phần mềm và giao diện Web.
- **Chương 4:** Kết quả kiểm thử từng khối, phân tích sự cố PCB v1 và hướng hoàn thiện.

---

## CHƯƠNG 1: TỔNG QUAN VÀ CƠ SỞ LÝ THUYẾT

### 1.1. Lựa chọn phương pháp dẫn đường
Đối sánh ba phương án dẫn đường phổ biến được trình bày tại Bảng 1.1:

**Bảng 1.1: Đối sánh các phương pháp dẫn đường cho xe tự hành**

| Tiêu chí | Dẫn đường băng từ | LiDAR SLAM | Quang học kết hợp RFID |
| :--- | :--- | :--- | :--- |
| **Chi phí** | Trung bình – Cao | Rất cao | **Thấp – Tối ưu** |
| **Yêu cầu xử lý** | Vi điều khiển cơ bản | Máy tính nhúng cấu hình cao | **Vi điều khiển ESP32** |
| **Định danh trạm** | Không mang mã số trạm | Tương đối theo bản đồ | **Chính xác qua mã UID** |

Nhóm lựa chọn giải pháp **Quang học (TCRT5000L) kết hợp RFID (RC522) và Encoder**, giúp bám vạch liên tục với tần số lấy mẫu cao và loại bỏ sai số tích lũy khi đếm ngã tư.

### 1.2. Mô hình động học vi sai và đo lường cảm biến
Xe sử dụng hệ truyền động vi sai 2 bánh chủ động đồng trục phía sau (bán kính $R$, khoảng cách hai bánh $L$) và 1 bánh tự lựa phía trước.

> *[Chèn Hình 1.1: Mô hình động học vi sai và hệ trục tọa độ của xe tự hành hai bánh]*

- **Động học thuận và nghịch:**

$$v = \frac{v_R + v_L}{2}, \qquad \omega = \frac{v_R - v_L}{L}$$

$$v_R = v_{\text{cmd}} + \frac{\omega_{\text{cmd}} \cdot L}{2}, \qquad v_L = v_{\text{cmd}} - \frac{\omega_{\text{cmd}} \cdot L}{2}$$

- **Tính vận tốc bánh xe từ Encoder:** Với chu kỳ lấy mẫu $\Delta t$, số xung đếm được $\Delta N$ và tổng số xung trên một vòng bánh xe $N_{\text{rev}}$:

$$v_{\text{wheel}} = \frac{2\pi R \cdot \Delta N}{N_{\text{rev}} \cdot \Delta t}$$

- **Nội suy sai lệch tâm vạch (5 mắt TCRT5000L):** Trạng thái $s_i \in \{0, 1\}$ gắn với véc-tơ trọng số đối xứng $w = [-2, -1, 0, +1, +2]$:

$$e_{\text{line}} = \frac{\sum_{i=1}^{5} w_i \cdot s_i}{\sum_{i=1}^{5} s_i}$$

- **Đo khoảng cách siêu âm HC-SR04:**

$$d = \frac{t_{\text{echo}} \cdot 0.0343}{2} \approx \frac{t_{\text{echo}}}{58} \text{ (cm)}$$

### 1.3. Điều khiển PID số hai vòng lồng nhau
> *[Chèn Hình 1.2: Sơ đồ khối cấu trúc bộ điều khiển số hai vòng lồng nhau PD–PID]*

- **Vòng ngoài (PD bám vạch):** Lược bỏ khâu I để tránh dao động "đuôi cá" khi thoát cua:

$$\omega_{\text{cmd}}[k] = K_{p,\text{line}} \cdot e_{\text{line}}[k] + K_{d,\text{line}} \cdot \frac{e_{\text{line}}[k] - e_{\text{line}}[k-1]}{\Delta t_{\text{line}}}$$

- **Vòng trong (PID vận tốc hai bánh):** Dùng cho từng động cơ trái/phải dựa trên hồi tiếp Encoder nhằm bù vùng chết ma sát và giữ cân bằng hai bánh khi sụt áp pin:

$$u[k] = K_p e_v[k] + K_i \sum e_v[k]\Delta t + K_d \frac{e_v[k] - e_v[k-1]}{\Delta t}$$

---

## CHƯƠNG 2: KIẾN TRÚC HỆ THỐNG VÀ PHÂN BỔ PHẦN CỨNG

### 2.1. Yêu cầu kỹ thuật mục tiêu
- **Bám vạch:** Bám vạch đen rộng 22 mm trên đường thẳng và góc cua 90°.
- **Định vị trạm:** Đọc đúng mã UID thẻ RFID 13.56 MHz tại các trạm A, B, C và dừng đúng vùng trạm.
- **An toàn:** Cảnh báo vật cản (< 40 cm) và dừng khẩn cấp (< 15 cm) qua cảm biến HC-SR04.
- **Cơ cấu kẹp:** Servo SG90 đóng/mở bộ ngón kẹp 2 ngón (30° – 100°).
- **Giám sát:** ESP32 phát Wi-Fi AP (`AGV_Control`, IP `192.168.4.1`) hiển thị thông số và điều khiển từ trình duyệt.

### 2.2. Kiến trúc phần cứng và phân phối nguồn
> *[Chèn Hình 2.1: Sơ đồ khối kiến trúc phần cứng và phân phối nguồn hệ thống]*

- **Nguồn động lực (12V):** Pin 12V cấp trực tiếp cho chân `VM` của driver **TB6612FNG** nuôi 2 động cơ **GB37-520** (333 RPM).
- **Nguồn điều khiển (5V):** Mạch hạ áp Buck DC-DC **XL4015 (5A)** hạ từ 12V xuống 5V cấp cho TCRT5000L, HC-SR04, Servo SG90 và chân `VIN` của ESP32.
- **Bảo vệ mức logic 3.3V:**
  - Tín hiệu 5 kênh TCRT5000L (5V) đi qua module chuyển mức **TXS0108E (WCMCU-0108)** về 3.3V trước khi vào ESP32.
  - Chân `ECHO` của HC-SR04 (5V) qua cầu phân áp $R_1 = 1\text{ k}\Omega, R_2 = 2\text{ k}\Omega$:

$$V_{\text{in,ESP32}} = 5.0 \cdot \frac{R_2}{R_1 + R_2} = 5.0 \cdot \frac{2}{1 + 2} = 3.33\text{ V}$$

### 2.3. Danh mục linh kiện và phân bổ chân GPIO trên ESP32 DevKit V1

**Bảng 2.1: Tổng hợp phần cứng và phân bổ chân GPIO cố định trên ESP32 DevKit V1 (30 chân)**

| Phân hệ chức năng | Linh kiện sử dụng | Chân GPIO ESP32 | Ghi chú kỹ thuật |
| :--- | :--- | :---: | :--- |
| **Truyền động** | Driver TB6612FNG + 2x GB37-520 (12V, 333 RPM) | PWMA=`16`, AIN1=`21`, AIN2=`15`<br>PWMB=`17`, BIN1=`12`, BIN2=`2` | `STBY` nối 3.3V; `GPIO2, 12` là chân Strapping |
| **Encoder Trái** | Encoder tích hợp trên động cơ Trái | A=`34`, B=`35` | Input-only, có trở kéo lên ngoài 10kΩ |
| **Encoder Phải** | Encoder tích hợp trên động cơ Phải | A=`36`, B=`39` | Input-only, có trở kéo lên ngoài 10kΩ |
| **Định vị trạm** | Đầu đọc RFID RC522 + 3 thẻ 13.56 MHz | SCK=`18`, MISO=`19`, MOSI=`23`<br>SS=`5`, RST=`22` | Giao tiếp SPI phần cứng |
| **Tránh vật cản** | Siêu âm HC-SR04 | TRIG=`14`, ECHO=`27` | ECHO qua cầu phân áp 1kΩ / 2kΩ |
| **Dò line 5 kênh** | Mảng TCRT5000L + TXS0108E | OUT1→OUT5: `32, 33, 25, 26, 4` | Chuyển mức logic 5V ↔ 3.3V |
| **Cơ cấu kẹp** | Servo SG90 + bộ ngón kẹp 2 ngón | Signal=`13` | PWM 50 Hz, góc mở 30° – góc kẹp 100° |

---

## CHƯƠNG 3: THIẾT KẾ CHI TIẾT VÀ TRIỂN KHAI HỆ THỐNG

### 3.1. Thiết kế sơ đồ nguyên lý và mạch in PCB v1
Toàn bộ mạch điều khiển trung tâm được thiết kế trên phần mềm **EasyEDA** tích hợp các hàng rào kết nối ESP32 DevKit V1, driver TB6612FNG, mạch hạ áp XL4015, cầu phân áp siêu âm, bộ chuyển mức TXS0108E và các cổng cắm cảm biến/chấp hành.

![Sơ đồ nguyên lý mạch điều khiển xe AGV trên EasyEDA](images/schematic_v1.jpg)  
*Hình 3.1: Sơ đồ nguyên lý (Schematic) mạch điều khiển xe AGV v1*

![Layout mạch in PCB 2D v1 trên EasyEDA](images/pcb_layout_2d_v1.png)  
*Hình 3.2: Bố trí đường mạch (Layout PCB 2D) phiên bản v1*

> *[Chèn Hình 3.3: Ảnh chụp bo mạch PCB v1 thực tế đã hàn linh kiện và dây câu khắc phục]*

### 3.2. Kết cấu cơ khí và lắp đặt phần cứng trên xe
Khung xe sử dụng kết cấu 2 tầng nhỏ gọn, đặt khối pin 12V ở tầng dưới để hạ thấp trọng tâm, bo mạch điều khiển đặt tầng trên.
- **Thanh dò line TCRT5000L:** Gắn sát mũi xe, cách mặt sàn 8–10 mm để phân biệt rõ vạch đen và nền trắng.
- **Đầu đọc RFID RC522:** Gắn dưới gầm xe cách mặt sàn ~15 mm để bắt nhạy thẻ từ 13.56 MHz.
- **Cảm biến HC-SR04 & Tay kẹp SG90:** Bố trí phía trước mũi xe, đảm bảo ngón kẹp khi đóng/mở không che khuất búp sóng siêu âm.

> *[Chèn Hình 3.4: Ảnh chụp tổng thể xe AGV hoàn chỉnh]*

> *[Chèn Hình 3.5: Ảnh chụp cận cảnh cụm cảm biến gầm/mũi xe và cơ cấu kẹp Servo SG90]*

### 3.3. Phần mềm nhúng và giao diện Web giám sát
- **Firmware (Arduino IDE – ESP32 Core 3.x):** Thiết kế theo mô hình vòng lặp không chặn (`non-blocking`) kết hợp ngắt ngoài (`ISR`) đọc 2 kênh Encoder và hàm `analogWrite()` xuất xung PWM cho TB6612FNG. Ngay đầu `setup()`, toàn bộ chân điều khiển động cơ được cưỡng bức kéo về `LOW` để tránh giật bánh khi khởi động (do sử dụng chân Strapping `GPIO2`, `GPIO12`).
- **Web Server nội bộ:** ESP32 tự phát Wi-Fi AP (`SSID: AGV_Control`, `PASS: 12345678`, IP `192.168.4.1`), cập nhật trạng thái siêu âm, 5 mắt line, tốc độ bánh, UID thẻ RFID gần nhất và cung cấp các nút **Start Test / Stop khẩn cấp / Mở kẹp / Đóng kẹp / Chọn lộ trình trạm**.

> *[Chèn Hình 3.6: Ảnh chụp màn hình giao diện Web điều khiển và giám sát xe AGV]*

---

## CHƯƠNG 4: KẾT QUẢ THỬ NGHIỆM VÀ PHÂN TÍCH SỰ CỐ

### 4.1. Sa bàn thử nghiệm và kiểm tra từng khối phần cứng
> *[Chèn Hình 4.1: Sơ đồ/Ảnh chụp sa bàn thử nghiệm và xe chạy thực tế]*

**Bảng 4.1: Kết quả kiểm thử từng khối phần cứng (qua firmware `agv_test_esp32.ino`)**

| Khối chức năng | Phương pháp kiểm tra | Kết quả thực tế | Đánh giá |
| :--- | :--- | :--- | :--- |
| **Động cơ & TB6612FNG** | Chạy tiến/lùi PWM thấp (100/255) | Quay đúng chiều, không giật khi boot | Đạt |
| **Encoder Trái / Phải** | Đọc xung ngắt `RISING`, quy đổi RPM | Đếm xung ổn định *(điền sai số đo: ... %)* | Đạt |
| **Siêu âm HC-SR04** | Đo liên tục 5 lần/giây qua cầu phân áp | Cảnh báo < 40 cm, dừng < 15 cm chính xác | Đạt |
| **RFID RC522** | Quét 3 thẻ trạm A, B, C | Nhận diện đúng mã UID sau khi câu dây sửa PCB | Đạt |
| **Servo kẹp SG90** | Đóng/mở góc 30° – 100° | Đóng mở mượt sau khi cấp mass/tín hiệu trực tiếp | Đạt |
| **Dò line TCRT5000L** | Đọc raw 5 kênh trên vạch đen & nền trắng | Đã đọc được tín hiệu, đang tinh chỉnh trọng số & độ cao | Đang hoàn thiện |
| **PID vận tốc** | Xuất CSV (`Time, Setpoint, SpeedL, SpeedR`) | Đã lên thuật toán, đang chạy lấy mẫu tinh chỉnh | Đang hoàn thiện |

> *[Chèn Hình 4.2: Đồ thị đáp ứng tốc độ PID hai bánh (từ dữ liệu CSV thực nghiệm)]*

### 4.2. Phân tích sự cố phần cứng trên PCB v1 và giải pháp cho PCB v2
Trong quá trình thử nghiệm bo mạch PCB v1, nhóm đã ghi nhận và khoanh vùng được các lỗi kỹ thuật sau:

1. **Cụm Servo SG90 và RFID RC522 không hoạt động trên PCB:**
   - *Nguyên nhân:* Thiếu đường nối mass (GND) / phủ đồng tại cụm chân cắm (thể hiện qua các đường airwire chưa nối trên Layout Hình 3.2) và sai thứ tự chân footprint.
   - *Khắc phục tạm:* Câu dây trực tiếp từ chân ESP32 và nối mass chung về nguồn Buck để chạy demo; cả 2 module đã hoạt động bình thường.

2. **Hỏng 3–4 bo ESP32 và hiện tượng nóng IC khi cấp nguồn:**
   - *Nguyên nhân:* (i) Đế cắm ESP32 trên PCB bị lật gương; (ii) Quá tải IC ổn áp 3.3V trên bo DevKit khi nuôi quá nhiều tải ngoại vi; (iii) Xung đột nguồn khi cắm đồng thời cáp USB với nguồn 5V từ XL4015; (iv) Rủi ro hở mass cầu phân áp HC-SR04 đưa 5V trực tiếp vào `GPIO27`.
   - *Khắc phục tạm:* Tách test từng khối an toàn, luôn ngắt nguồn 5V ngoài khi cắm USB nạp code, kiểm tra thông mạch GND cầu phân áp trước khi bật nguồn.

3. **Xe chưa bám line chuẩn:**
   - *Nguyên nhân:* Cần chuẩn hóa mức logic `0/1` đầu ra của TCRT5000L qua TXS0108E và hiệu chỉnh độ cao gá cảm biến cùng hệ số P/D.

**Định hướng sửa đổi cho PCB v2:** Sửa đúng chiều footprint ESP32 (Top View); bổ sung IC ổn áp 3.3V rời nuôi riêng RC522 và khối logic; thêm Diode Schottky chống ngược dòng trên đường `VIN`; kiểm tra nối thông toàn bộ mặt phẳng GND bằng phủ đồng 2 lớp và via stitching.

---

## KẾT LUẬN
Đồ án đã hoàn thành thiết kế kiến trúc phần cứng, chế tạo khung xe cơ khí, lắp ráp mạch điều khiển trung tâm và xây dựng bộ phần mềm kiểm thử + Web Server điều khiển trên ESP32. Các khối chức năng độc lập gồm động cơ – Encoder, siêu âm tránh vật cản, RFID nhận diện trạm A/B/C và Servo kẹp hàng đã được kiểm chứng hoạt động. Trên cơ sở khoanh vùng triệt để các lỗi trên PCB v1, giai đoạn tiếp theo nhóm sẽ hoàn thiện bản mạch **PCB v2**, tinh chỉnh bộ tham số PID vận tốc và bám line để nghiệm thu vận hành hoàn chỉnh trên sa bàn.

---

## TÀI LIỆU THAM KHẢO
[1] R. Siegwart, I. R. Nourbakhsh, and D. Scaramuzza, *Introduction to Autonomous Mobile Robots*, 2nd ed., MIT Press, 2011.  
[2] K. Ogata, *Modern Control Engineering*, 5th ed., Prentice Hall, 2010.  
[3] Espressif Systems, *ESP32-WROOM-32 Datasheet & Technical Reference Manual*, 2023.  
[4] Toshiba Corp., *TB6612FNG Driver IC for Dual DC Motor*, Datasheet Rev. 1.2, 2014.  
[5] NXP Semiconductors, *MFRC522 Standard 3.3V Contactless Reader IC*, Datasheet Rev. 3.9, 2016.
