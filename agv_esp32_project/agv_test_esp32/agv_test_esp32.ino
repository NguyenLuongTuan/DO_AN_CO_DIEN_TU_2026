/*
 * ============================================================================
 * DỰ ÁN: XE TỰ HÀNH AGV - CODE TEST PHẦN CỨNG TỔNG HỢP & WEB SERVER
 * Vi điều khiển : ESP32 DevKit V1 (30 chân) - Arduino IDE (ESP32 Core 3.x)
 * Driver động cơ: TB6612FNG | Động cơ: 2x GB37-520 12V 333RPM + Encoder
 * Cảm biến      : 5x TCRT5000L (qua TXS0108E), HC-SR04, RFID RC522
 * Chấp hành     : Servo SG90 (ngón kẹp)
 * ============================================================================
 */

#include <WiFi.h>
#include <WebServer.h>
#include <SPI.h>
#include <MFRC522.h>
#include <ESP32Servo.h>

// ============================================================================
// 1. CẤU HÌNH ĐẢO LOGIC & THÔNG SỐ HIỆU CHỈNH (DỄ DÀNG THAY ĐỔI)
// ============================================================================

// Đặt true nếu mạch TCRT5000L xuất mức LOW (0) khi gặp vạch đen, HIGH (1) khi nền trắng.
// Đặt false nếu mạch xuất mức HIGH (1) khi gặp vạch đen.
#define LINE_ACTIVE_LOW     false

// Góc Servo kẹp SG90 (độ)
#define SERVO_OPEN_ANGLE    30
#define SERVO_CLOSE_ANGLE   100

// Thông số Encoder & Bánh xe (GB37-520 333RPM)
// Mặc định đọc cạnh lên kênh A: 11 xung/vòng * tỉ số truyền 30 = 330 xung/vòng bánh xe
#define ENCODER_PPR         330.0f
#define WHEEL_DIAMETER_CM   6.5f    // Đường kính bánh xe (cm) - đo thực tế để sửa lại
#define PI_VAL              3.14159265f

// Nếu chiều đếm encoder bị ngược khi xe chạy tiến, đổi 1 thành -1
#define ENC_LEFT_DIR        1
#define ENC_RIGHT_DIR       1

// Ngưỡng an toàn siêu âm HC-SR04 (cm)
#define DIST_WARN_CM        40.0f
#define DIST_STOP_CM        15.0f

// Thông số WiFi Access Point
const char* AP_SSID = "AGV_Control";
const char* AP_PASS = "12345678";

// Danh sách UID mẫu cho 3 trạm A, B, C (4 byte mỗi thẻ - thay bằng UID thực tế của bạn)
byte UID_STATION_A[4] = {0xDE, 0xAD, 0xBE, 0x01};
byte UID_STATION_B[4] = {0xDE, 0xAD, 0xBE, 0x02};
byte UID_STATION_C[4] = {0xDE, 0xAD, 0xBE, 0x03};

// ============================================================================
// 2. SƠ ĐỒ CHÂN GPIO CỐ ĐỊNH (GIỮ NGUYÊN THEO MẠCH PCB)
// ============================================================================

// Driver TB6612FNG (STBY nối cứng 3.3V)
#define PIN_PWMA    16
#define PIN_AIN1    21
#define PIN_AIN2    15
#define PIN_PWMB    17
#define PIN_BIN1    12  // Lưu ý: chân Strapping (MTDI)
#define PIN_BIN2    2   // Lưu ý: chân Strapping (Onboard LED)

// Encoder Trái & Phải (đã có trở kéo lên ngoài 10k)
#define PIN_ENC_L_A 34
#define PIN_ENC_L_B 35
#define PIN_ENC_R_A 36
#define PIN_ENC_R_B 39

// RFID RC522 (SPI)
#define PIN_SPI_SCK  18
#define PIN_SPI_MISO 19
#define PIN_SPI_MOSI 23
#define PIN_RFID_SS  5
#define PIN_RFID_RST 22

// Siêu âm HC-SR04 (ECHO qua cầu phân áp 1k / 2k)
#define PIN_TRIG    14
#define PIN_ECHO    27

// Mảng dò line 5 kênh TCRT5000L (OUT1 -> OUT5: Trái -> Phải)
const int LINE_PINS[5] = {32, 33, 25, 26, 4};

// Servo kẹp SG90
#define PIN_SERVO   13

// ============================================================================
// 3. ĐỐI TƯỢNG & BIẾN TOÀN CỤC
// ============================================================================

WebServer server(80);
MFRC522 rfid(PIN_RFID_SS, PIN_RFID_RST);
Servo gripperServo;

// Biến đếm Encoder (dùng spinlock bảo vệ truy cập đa luồng/ngắt trên ESP32)
portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;
volatile long encLeftCount  = 0;
volatile long encRightCount = 0;

// Biến lưu trạng thái hệ thống phục vụ Web & Telemetry
float currentDistCm  = 999.0f;
float speedLeftRPM   = 0.0f;
float speedRightRPM  = 0.0f;
float speedLeftCmS   = 0.0f;
float speedRightCmS  = 0.0f;
int   lineState[5]   = {0, 0, 0, 0, 0};
float lineError      = 0.0f;
bool  lineLost       = false;
String lastUID       = "Chua quet";
String lastStation   = "Khong";
String routePlan     = "A -> B -> C";
bool   gripperClosed = false;

// Các chế độ chạy không chặn (Non-blocking State Machine)
enum TestMode {
  MODE_IDLE = 0,
  MODE_MOTOR_TEST,      // 'm'
  MODE_ENCODER_TEST,    // 'e'
  MODE_LINE_DEBUG,      // 'l'
  MODE_ULTRASONIC_TEST, // 'u'
  MODE_RFID_TEST,       // 'r'
  MODE_PID_TEST,        // 'p'
  MODE_AUTO_SAFE        // 'a'
};

TestMode currentMode = MODE_IDLE;
unsigned long modeStartMs = 0;
unsigned long lastTickMs  = 0;
unsigned long rfidPauseUntilMs = 0;

// Tham số PID vận tốc (RPM)
float Kp_spd = 1.2f, Ki_spd = 0.4f, Kd_spd = 0.05f;
float pidErrPrevL = 0, pidIntL = 0;
float pidErrPrevR = 0, pidIntR = 0;
long  prevEncL = 0, prevEncR = 0;

// ============================================================================
// 4. NGẮT ENCODER (ISR)
// ============================================================================

void IRAM_ATTR isrEncoderLeft() {
  int b = digitalRead(PIN_ENC_L_B);
  portENTER_CRITICAL_ISR(&encMux);
  if (b == HIGH) encLeftCount += ENC_LEFT_DIR;
  else           encLeftCount -= ENC_LEFT_DIR;
  portEXIT_CRITICAL_ISR(&encMux);
}

void IRAM_ATTR isrEncoderRight() {
  int b = digitalRead(PIN_ENC_R_B);
  portENTER_CRITICAL_ISR(&encMux);
  if (b == HIGH) encRightCount += ENC_RIGHT_DIR;
  else           encRightCount -= ENC_RIGHT_DIR;
  portEXIT_CRITICAL_ISR(&encMux);
}

// Đọc an toàn giá trị encoder
void readEncoders(long &leftVal, long &rightVal) {
  portENTER_CRITICAL(&encMux);
  leftVal  = encLeftCount;
  rightVal = encRightCount;
  portEXIT_CRITICAL(&encMux);
}

void resetEncoders() {
  portENTER_CRITICAL(&encMux);
  encLeftCount  = 0;
  encRightCount = 0;
  portEXIT_CRITICAL(&encMux);
  prevEncL = 0;
  prevEncR = 0;
}

// ============================================================================
// 5. HÀM ĐIỀU KHIỂN ĐỘNG CƠ TB6612FNG (ESP32 CORE 3.x - analogWrite)
// ============================================================================

void stopMotors() {
  analogWrite(PIN_PWMA, 0);
  analogWrite(PIN_PWMB, 0);
  digitalWrite(PIN_AIN1, LOW);
  digitalWrite(PIN_AIN2, LOW);
  digitalWrite(PIN_BIN1, LOW);
  digitalWrite(PIN_BIN2, LOW);
}

// Điều khiển từng bánh: pwm từ -255 (lùi) đến +255 (tiến)
void setMotorLeft(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm > 0) {
    digitalWrite(PIN_AIN1, HIGH);
    digitalWrite(PIN_AIN2, LOW);
    analogWrite(PIN_PWMA, pwm);
  } else if (pwm < 0) {
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, HIGH);
    analogWrite(PIN_PWMA, -pwm);
  } else {
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, LOW);
    analogWrite(PIN_PWMA, 0);
  }
}

void setMotorRight(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm > 0) {
    digitalWrite(PIN_BIN1, HIGH);
    digitalWrite(PIN_BIN2, LOW);
    analogWrite(PIN_PWMB, pwm);
  } else if (pwm < 0) {
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, HIGH);
    analogWrite(PIN_PWMB, -pwm);
  } else {
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, LOW);
    analogWrite(PIN_PWMB, 0);
  }
}

void setMotors(int pwmL, int pwmR) {
  setMotorLeft(pwmL);
  setMotorRight(pwmR);
}

void emergencyStop() {
  stopMotors();
  currentMode = MODE_IDLE;
  Serial.println(F("[KHAN CAP] Da dung toan bo dong co va dua ve trang thai IDLE!"));
}

// ============================================================================
// 6. HÀM ĐỌC CẢM BIẾN (SIÊU ÂM, DÒ LINE, RFID, ENCODER)
// ============================================================================

float readUltrasonicCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  // Timeout 25ms (~4.3m) tránh treo CPU khi đứt dây ECHO
  unsigned long duration = pulseIn(PIN_ECHO, HIGH, 25000);
  if (duration == 0) {
    return 999.0f; // Không có vật cản hoặc timeout
  }
  return (duration * 0.0343f) / 2.0f;
}

void readLineSensors() {
  const int weights[5] = {-2, -1, 0, 1, 2};
  int sumWeighted = 0;
  int activeCount = 0;

  for (int i = 0; i < 5; i++) {
    int raw = digitalRead(LINE_PINS[i]);
    // Chuẩn hóa: 1 = gặp vạch đen, 0 = nền trắng
    int val = LINE_ACTIVE_LOW ? (raw == LOW ? 1 : 0) : (raw == HIGH ? 1 : 0);
    lineState[i] = val;
    if (val == 1) {
      sumWeighted += weights[i];
      activeCount++;
    }
  }

  if (activeCount == 0) {
    lineLost = true;
    // Giữ nguyên dấu của lineError trước đó để biết lệch trái hay phải
  } else {
    lineLost = false;
    lineError = (float)sumWeighted / (float)activeCount;
  }
}

bool compareUID(byte *uid, byte *target) {
  for (byte i = 0; i < 4; i++) {
    if (uid[i] != target[i]) return false;
  }
  return true;
}

// Trả về true nếu quét được thẻ mới
bool checkRFID() {
  if (!rfid.PICC_IsNewCardPresent() || !rfid.PICC_ReadCardSerial()) {
    return false;
  }

  String uidStr = "";
  for (byte i = 0; i < rfid.uid.size; i++) {
    if (rfid.uid.uidByte[i] < 0x10) uidStr += "0";
    uidStr += String(rfid.uid.uidByte[i], HEX);
    if (i < rfid.uid.size - 1) uidStr += ":";
  }
  uidStr.toUpperCase();
  lastUID = uidStr;

  if (rfid.uid.size >= 4) {
    if (compareUID(rfid.uid.uidByte, UID_STATION_A))      lastStation = "Tram A";
    else if (compareUID(rfid.uid.uidByte, UID_STATION_B)) lastStation = "Tram B";
    else if (compareUID(rfid.uid.uidByte, UID_STATION_C)) lastStation = "Tram C";
    else                                                  lastStation = "The la";
  } else {
    lastStation = "The la";
  }

  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();
  return true;
}

void updateWheelSpeeds(float dtSec) {
  if (dtSec <= 0.001f) return;
  long curL, curR;
  readEncoders(curL, curR);

  long dL = curL - prevEncL;
  long dR = curR - prevEncR;
  prevEncL = curL;
  prevEncR = curR;

  speedLeftRPM  = ((float)dL / ENCODER_PPR) * (60.0f / dtSec);
  speedRightRPM = ((float)dR / ENCODER_PPR) * (60.0f / dtSec);

  float circumCm = PI_VAL * WHEEL_DIAMETER_CM;
  speedLeftCmS   = (speedLeftRPM / 60.0f) * circumCm;
  speedRightCmS  = (speedRightRPM / 60.0f) * circumCm;
}

// ============================================================================
// 7. HÀM SERVO KẸP SG90
// ============================================================================

void openGripper() {
  gripperServo.write(SERVO_OPEN_ANGLE);
  gripperClosed = false;
  Serial.printf("[SERVO] Mo kep (%d do)\n", SERVO_OPEN_ANGLE);
}

void closeGripper() {
  gripperServo.write(SERVO_CLOSE_ANGLE);
  gripperClosed = true;
  Serial.printf("[SERVO] Dong kep (%d do)\n", SERVO_CLOSE_ANGLE);
}

// ============================================================================
// 8. WEB SERVER (HTML TỐI GIẢN NỀN TRẮNG CHỮ ĐEN)
// ============================================================================

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>AGV Control Panel</title>
<style>
  body { font-family: Arial, sans-serif; background: #fff; color: #000; margin: 20px; max-width: 600px; }
  h2 { border-bottom: 2px solid #000; padding-bottom: 6px; }
  table { width: 100%; border-collapse: collapse; margin-bottom: 16px; }
  th, td { border: 1px solid #000; padding: 8px; text-align: left; }
  th { background: #f0f0f0; }
  button { padding: 10px 14px; margin: 4px 4px 4px 0; font-size: 14px; cursor: pointer; border: 1px solid #000; background: #fff; }
  button:hover { background: #e0e0e0; }
  .btn-stop { background: #000; color: #fff; font-weight: bold; }
  .btn-stop:hover { background: #333; }
  select { padding: 8px; font-size: 14px; border: 1px solid #000; }
</style>
</head>
<body>
  <h2>AGV Dièu Khiển & Giám Sát</h2>
  <table>
    <tr><th>Thong so</th><th>Gia tri</th></tr>
    <tr><td>Che do hien tai</td><td id="mode">--</td></tr>
    <tr><td>Sieu am (HC-SR04)</td><td id="dist">--</td></tr>
    <tr><td>Cam bien Line (1->5)</td><td id="line">--</td></tr>
    <tr><td>Toc do Trai / Phai</td><td id="spd">--</td></tr>
    <tr><td>RFID gan nhat</td><td id="rfid">--</td></tr>
    <tr><td>Lo trinh tram</td><td id="route">--</td></tr>
  </table>

  <div>
    <button onclick="cmd('/cmd?a=start')">Start Test</button>
    <button class="btn-stop" onclick="cmd('/cmd?a=stop')">STOP KHAN CAP</button><br>
    <button onclick="cmd('/cmd?a=open')">Mo kep</button>
    <button onclick="cmd('/cmd?a=close')">Dong kep</button>
  </div>
  <br>
  <div>
    <label for="rt">Chon lo trinh tram: </label>
    <select id="rt" onchange="setRoute(this.value)">
      <option value="A -> B -> C">A -> B -> C</option>
      <option value="A -> C -> B">A -> C -> B</option>
      <option value="B -> C -> A">B -> C -> A</option>
      <option value="Tram A">Chi Tram A</option>
      <option value="Tram B">Chi Tram B</option>
      <option value="Tram C">Chi Tram C</option>
    </select>
  </div>

<script>
function cmd(url) { fetch(url).then(() => updateStatus()); }
function setRoute(val) { fetch('/cmd?route=' + encodeURIComponent(val)).then(() => updateStatus()); }
function updateStatus() {
  fetch('/status').then(r => r.json()).then(d => {
    document.getElementById('mode').innerText  = d.mode;
    document.getElementById('dist').innerText  = d.dist + ' cm (' + d.warn + ')';
    document.getElementById('line').innerText  = d.line + ' | Err: ' + d.err;
    document.getElementById('spd').innerText   = d.rpmL + ' RPM (' + d.cmsL + ' cm/s) | ' + d.rpmR + ' RPM (' + d.cmsR + ' cm/s)';
    document.getElementById('rfid').innerText  = d.uid + ' [' + d.stn + ']';
    document.getElementById('route').innerText = d.route;
  }).catch(() => {});
}
setInterval(updateStatus, 500);
updateStatus();
</script>
</body>
</html>
)rawliteral";

String getModeName(TestMode m) {
  switch (m) {
    case MODE_IDLE:            return "IDLE (Dung)";
    case MODE_MOTOR_TEST:      return "Test Dong Co";
    case MODE_ENCODER_TEST:    return "Test Encoder";
    case MODE_LINE_DEBUG:      return "Debug Line";
    case MODE_ULTRASONIC_TEST: return "Test Sieu Am";
    case MODE_RFID_TEST:       return "Test RFID";
    case MODE_PID_TEST:        return "Test PID Toc Do";
    case MODE_AUTO_SAFE:       return "Chay Tich Hop An Toan";
    default:                   return "Khac";
  }
}

void setupWebServer() {
  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", INDEX_HTML);
  });

  server.on("/status", HTTP_GET, []() {
    // Cập nhật nhanh cảm biến nếu đang ở IDLE để Web luôn có số liệu tươi
    if (currentMode == MODE_IDLE) {
      readLineSensors();
    }
    String warn = "An toan";
    if (currentDistCm < DIST_STOP_CM)      warn = "DUNG KHAN!";
    else if (currentDistCm < DIST_WARN_CM) warn = "Canh bao!";

    String lineStr = String(lineState[0]) + " " + String(lineState[1]) + " " +
                     String(lineState[2]) + " " + String(lineState[3]) + " " + String(lineState[4]);

    String json = "{";
    json += "\"mode\":\"" + getModeName(currentMode) + "\",";
    json += "\"dist\":" + String(currentDistCm, 1) + ",";
    json += "\"warn\":\"" + warn + "\",";
    json += "\"line\":\"" + lineStr + "\",";
    json += "\"err\":" + String(lineError, 2) + ",";
    json += "\"rpmL\":" + String(speedLeftRPM, 1) + ",";
    json += "\"rpmR\":" + String(speedRightRPM, 1) + ",";
    json += "\"cmsL\":" + String(speedLeftCmS, 1) + ",";
    json += "\"cmsR\":" + String(speedRightCmS, 1) + ",";
    json += "\"uid\":\"" + lastUID + "\",";
    json += "\"stn\":\"" + lastStation + "\",";
    json += "\"route\":\"" + routePlan + "\"";
    json += "}";
    server.send(200, "application/json", json);
  });

  server.on("/cmd", HTTP_GET, []() {
    if (server.hasArg("a")) {
      String act = server.arg("a");
      if (act == "start") {
        resetEncoders();
        pidErrPrevL = pidErrPrevR = pidIntL = pidIntR = 0;
        rfidPauseUntilMs = 0;
        currentMode = MODE_AUTO_SAFE;
        modeStartMs = millis();
        lastTickMs  = millis();
        Serial.println(F("[WEB] Bat dau chay tich hop an toan (10s)"));
      } else if (act == "stop") {
        emergencyStop();
      } else if (act == "open") {
        openGripper();
      } else if (act == "close") {
        closeGripper();
      }
    }
    if (server.hasArg("route")) {
      routePlan = server.arg("route");
      Serial.println("[WEB] Da chon lo trinh: " + routePlan);
    }
    server.send(200, "text/plain", "OK");
  });

  server.begin();
}

// ============================================================================
// 9. MENU SERIAL MONITOR
// ============================================================================

void printMenu() {
  Serial.println(F("\n================ MENU TEST PHAN CUNG AGV ================"));
  Serial.println(F("  m : Test dong co Trai/Phai tien - lui - dung (PWM ~100, 2s)"));
  Serial.println(F("  e : Doc Encoder Trai/Phai & tinh RPM, cm/s trong 5s"));
  Serial.println(F("  l : Debug cam bien line 5 kenh (0/1 & error)"));
  Serial.println(F("  u : Do khoang cach sieu am HC-SR04 (5 lan/giay)"));
  Serial.println(F("  r : Quet the RFID RC522 & nhan dien tram A, B, C"));
  Serial.println(F("  s : Test dong/mo Servo kep SG90 (30 <-> 100 do)"));
  Serial.println(F("  p : Test PID toc do 2 banh trong 5s (in CSV de ve do thi)"));
  Serial.println(F("  a : Chay tich hop an toan trong 10s (Line + Sieu am + RFID)"));
  Serial.println(F("  x : DUNG KHAN CAP toan bo dong co & thoat che do test"));
  Serial.println(F("  h : Hien thi lai menu nay"));
  Serial.println(F("=========================================================\n"));
}

void handleSerialCommand() {
  if (!Serial.available()) return;
  char cmd = Serial.read();
  if (cmd == '\n' || cmd == '\r' || cmd == ' ') return;

  switch (cmd) {
    case 'x':
    case 'X':
      emergencyStop();
      break;

    case 'h':
    case 'H':
    case '?':
      printMenu();
      break;

    case 'm':
    case 'M':
      stopMotors();
      currentMode = MODE_MOTOR_TEST;
      modeStartMs = millis();
      lastTickMs  = 0;
      Serial.println(F("[MOTOR] Bat dau test: Tien (2s) -> Dung -> Lui (2s) -> Dung"));
      break;

    case 'e':
    case 'E':
      stopMotors();
      resetEncoders();
      currentMode = MODE_ENCODER_TEST;
      modeStartMs = millis();
      lastTickMs  = millis();
      Serial.println(F("[ENCODER] Doc xung trong 5s (hay quay banh bang tay hoac kiem tra chieu)..."));
      break;

    case 'l':
    case 'L':
      stopMotors();
      currentMode = MODE_LINE_DEBUG;
      modeStartMs = millis();
      lastTickMs  = 0;
      Serial.printf("[LINE] Debug 5 kenh (LINE_ACTIVE_LOW = %s). Nhan 'x' de thoat.\n",
                    LINE_ACTIVE_LOW ? "true" : "false");
      break;

    case 'u':
    case 'U':
      stopMotors();
      currentMode = MODE_ULTRASONIC_TEST;
      modeStartMs = millis();
      lastTickMs  = 0;
      Serial.println(F("[HC-SR04] Do khoang cach 5 lan/giay. Nhan 'x' de thoat."));
      break;

    case 'r':
    case 'R':
      stopMotors();
      currentMode = MODE_RFID_TEST;
      modeStartMs = millis();
      lastTickMs  = 0;
      Serial.println(F("[RFID] Dua the 13.56MHz lai gan dau doc RC522. Nhan 'x' de thoat."));
      break;

    case 's':
    case 'S':
      if (gripperClosed) openGripper();
      else               closeGripper();
      break;

    case 'p':
    case 'P':
      stopMotors();
      resetEncoders();
      pidErrPrevL = pidErrPrevR = pidIntL = pidIntR = 0;
      currentMode = MODE_PID_TEST;
      modeStartMs = millis();
      lastTickMs  = millis();
      Serial.println(F("[PID] Test PID toc do 5s (Setpoint = 80 RPM). Du lieu CSV:"));
      Serial.println(F("Time_ms,Setpoint_RPM,SpeedL_RPM,SpeedR_RPM,PWML,PWMR"));
      break;

    case 'a':
    case 'A':
      stopMotors();
      resetEncoders();
      rfidPauseUntilMs = 0;
      currentMode = MODE_AUTO_SAFE;
      modeStartMs = millis();
      lastTickMs  = millis();
      Serial.println(F("[AUTO] Chay tich hop an toan trong 10s..."));
      break;

    default:
      Serial.printf("[INFO] Lenh '%c' khong hop le. Nhan 'h' de xem menu.\n", cmd);
      break;
  }
}

// ============================================================================
// 10. SETUP & LOOP
// ============================================================================

void setup() {
  // BƯỚC 1: Cưỡng bức tắt PWM và kéo toàn bộ chân TB6612FNG về LOW ngay lập tức
  // để chống giật động cơ khi khởi động (đặc biệt với chân strapping GPIO2, GPIO12)
  pinMode(PIN_PWMA, OUTPUT);
  pinMode(PIN_PWMB, OUTPUT);
  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT);
  pinMode(PIN_BIN2, OUTPUT);
  stopMotors();

  // Cấu hình tần số PWM 10kHz cho ESP32 Core 3.x (chạy êm, hợp TB6612FNG)
  analogWriteFrequency(PIN_PWMA, 10000);
  analogWriteFrequency(PIN_PWMB, 10000);

  Serial.begin(115200);
  delay(200);
  Serial.println(F("\n[INIT] Khoi dong he thong AGV ESP32..."));

  // BƯỚC 2: Cấu hình chân Encoder (Input-only, đã có trở kéo lên ngoài 10k)
  pinMode(PIN_ENC_L_A, INPUT);
  pinMode(PIN_ENC_L_B, INPUT);
  pinMode(PIN_ENC_R_A, INPUT);
  pinMode(PIN_ENC_R_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrEncoderLeft, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrEncoderRight, RISING);

  // BƯỚC 3: Cấu hình cảm biến dò line 5 kênh
  for (int i = 0; i < 5; i++) {
    pinMode(LINE_PINS[i], INPUT);
  }

  // BƯỚC 4: Cấu hình siêu âm HC-SR04
  pinMode(PIN_TRIG, OUTPUT);
  digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);

  // BƯỚC 5: Khởi tạo Servo SG90
  gripperServo.attach(PIN_SERVO, 500, 2400);
  openGripper();

  // BƯỚC 6: Khởi tạo SPI & RFID RC522
  SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_RFID_SS);
  rfid.PCD_Init();
  Serial.print(F("[RFID] Phien ban chip RC522: 0x"));
  Serial.println(rfid.PCD_ReadRegister(rfid.VersionReg), HEX);

  // BƯỚC 7: Khởi tạo WiFi Access Point & Web Server
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print(F("[WIFI] AP da phat. SSID: "));
  Serial.print(AP_SSID);
  Serial.print(F(" | IP: "));
  Serial.println(WiFi.softAPIP());

  setupWebServer();
  printMenu();
}

void loop() {
  server.handleClient();
  handleSerialCommand();

  unsigned long now = millis();

  // Cập nhật siêu âm nền mỗi 300ms khi IDLE để Web luôn có dữ liệu
  static unsigned long lastBgSensorMs = 0;
  if (currentMode == MODE_IDLE && (now - lastBgSensorMs >= 300)) {
    lastBgSensorMs = now;
    currentDistCm = readUltrasonicCm();
  }

  switch (currentMode) {
    case MODE_IDLE:
      break;

    // ------------------------------------------------------------------------
    // 'm': Test động cơ Tiến (2s) -> Nghỉ (0.5s) -> Lùi (2s) -> Dừng
    // ------------------------------------------------------------------------
    case MODE_MOTOR_TEST: {
      unsigned long elapsed = now - modeStartMs;
      if (elapsed < 2000) {
        if (lastTickMs == 0) {
          lastTickMs = 1;
          Serial.println(F("  -> Dang chay TIEN (PWM = 100)..."));
          setMotors(100, 100);
        }
      } else if (elapsed < 2500) {
        if (lastTickMs == 1) {
          lastTickMs = 2;
          Serial.println(F("  -> Tam dung..."));
          stopMotors();
        }
      } else if (elapsed < 4500) {
        if (lastTickMs == 2) {
          lastTickMs = 3;
          Serial.println(F("  -> Dang chay LUI (PWM = -100)..."));
          setMotors(-100, -100);
        }
      } else {
        stopMotors();
        Serial.println(F("[MOTOR] Hoan thanh test dong co."));
        currentMode = MODE_IDLE;
      }
      break;
    }

    // ------------------------------------------------------------------------
    // 'e': Đọc Encoder 5 giây
    // ------------------------------------------------------------------------
    case MODE_ENCODER_TEST: {
      if (now - modeStartMs >= 5000) {
        Serial.println(F("[ENCODER] Ket thuc 5s doc encoder."));
        currentMode = MODE_IDLE;
        break;
      }
      if (now - lastTickMs >= 200) {
        float dt = (now - lastTickMs) / 1000.0f;
        lastTickMs = now;
        updateWheelSpeeds(dt);
        long cL, cR;
        readEncoders(cL, cR);
        Serial.printf("CountL=%ld (%.1f RPM, %.1f cm/s) | CountR=%ld (%.1f RPM, %.1f cm/s)\n",
                      cL, speedLeftRPM, speedLeftCmS, cR, speedRightRPM, speedRightCmS);
      }
      break;
    }

    // ------------------------------------------------------------------------
    // 'l': Debug cảm biến dò line 5 kênh
    // ------------------------------------------------------------------------
    case MODE_LINE_DEBUG: {
      if (now - lastTickMs >= 200) {
        lastTickMs = now;
        readLineSensors();
        Serial.printf("Line: [%d %d %d %d %d] | Error: %.2f | %s\n",
                      lineState[0], lineState[1], lineState[2], lineState[3], lineState[4],
                      lineError, lineLost ? "MAT LINE" : "OK");
      }
      break;
    }

    // ------------------------------------------------------------------------
    // 'u': Đo khoảng cách HC-SR04 (5 lần/giây)
    // ------------------------------------------------------------------------
    case MODE_ULTRASONIC_TEST: {
      if (now - lastTickMs >= 200) {
        lastTickMs = now;
        currentDistCm = readUltrasonicCm();
        const char* st = "AN TOAN";
        if (currentDistCm < DIST_STOP_CM)      st = "DUNG KHAN (<15cm)!";
        else if (currentDistCm < DIST_WARN_CM) st = "CANH BAO (<40cm)";
        Serial.printf("Khoang cach: %.1f cm | Trang thai: %s\n", currentDistCm, st);
      }
      break;
    }

    // ------------------------------------------------------------------------
    // 'r': Quét thẻ RFID RC522
    // ------------------------------------------------------------------------
    case MODE_RFID_TEST: {
      if (now - lastTickMs >= 100) {
        lastTickMs = now;
        if (checkRFID()) {
          Serial.printf("[RFID] Quet duoc the! UID: %s -> %s\n",
                        lastUID.c_str(), lastStation.c_str());
        }
      }
      break;
    }

    // ------------------------------------------------------------------------
    // 'p': Test PID tốc độ 2 bánh trong 5 giây (xuất CSV)
    // ------------------------------------------------------------------------
    case MODE_PID_TEST: {
      unsigned long elapsed = now - modeStartMs;
      if (elapsed >= 5000) {
        stopMotors();
        Serial.println(F("[PID] Hoan thanh test PID 5s."));
        currentMode = MODE_IDLE;
        break;
      }
      if (now - lastTickMs >= 50) { // Chu kỳ lấy mẫu 50ms (20Hz)
        float dt = (now - lastTickMs) / 1000.0f;
        lastTickMs = now;
        updateWheelSpeeds(dt);

        const float setpointRPM = 80.0f; // Tốc độ đặt thấp an toàn

        // PID bánh trái
        float errL = setpointRPM - speedLeftRPM;
        pidIntL = constrain(pidIntL + errL * dt, -100.0f, 100.0f);
        float dL = (errL - pidErrPrevL) / dt;
        pidErrPrevL = errL;
        int pwmL = constrain((int)(Kp_spd * errL + Ki_spd * pidIntL + Kd_spd * dL + 60), 0, 200);

        // PID bánh phải
        float errR = setpointRPM - speedRightRPM;
        pidIntR = constrain(pidIntR + errR * dt, -100.0f, 100.0f);
        float dR = (errR - pidErrPrevR) / dt;
        pidErrPrevR = errR;
        int pwmR = constrain((int)(Kp_spd * errR + Ki_spd * pidIntR + Kd_spd * dR + 60), 0, 200);

        setMotors(pwmL, pwmR);
        Serial.printf("%lu,%.1f,%.1f,%.1f,%d,%d\n",
                      elapsed, setpointRPM, speedLeftRPM, speedRightRPM, pwmL, pwmR);
      }
      break;
    }

    // ------------------------------------------------------------------------
    // 'a': Chạy tích hợp an toàn 10 giây
    //      Bám line + dừng nếu vật cản <15cm hoặc mất line + dừng tạm 2s nếu gặp thẻ RFID
    // ------------------------------------------------------------------------
    case MODE_AUTO_SAFE: {
      unsigned long elapsed = now - modeStartMs;
      if (elapsed >= 10000) {
        stopMotors();
        Serial.println(F("[AUTO] Ket thuc 10s chay tich hop."));
        currentMode = MODE_IDLE;
        break;
      }

      // Kiểm tra nếu đang tạm dừng do quét trúng thẻ RFID
      if (now < rfidPauseUntilMs) {
        stopMotors();
        break;
      }

      if (now - lastTickMs >= 50) {
        float dt = (now - lastTickMs) / 1000.0f;
        lastTickMs = now;
        updateWheelSpeeds(dt);

        // 1. Kiểm tra vật cản siêu âm
        currentDistCm = readUltrasonicCm();
        if (currentDistCm < DIST_STOP_CM) {
          stopMotors();
          Serial.printf("[AUTO] Vat can %.1f cm < 15cm -> DUNG AN TOAN!\n", currentDistCm);
          break;
        }

        // 2. Kiểm tra RFID
        if (checkRFID()) {
          stopMotors();
          rfidPauseUntilMs = now + 2000; // Dừng tạm 2 giây
          Serial.printf("[AUTO] Phat hien %s (UID: %s) -> Tam dung 2s!\n",
                        lastStation.c_str(), lastUID.c_str());
          break;
        }

        // 3. Đọc line & điều khiển bám line tỉ lệ (P)
        readLineSensors();
        if (lineLost) {
          stopMotors();
          Serial.println(F("[AUTO] Mat line hoan toan -> DUNG AN TOAN!"));
          break;
        }

        const int basePWM = 95;
        const float Kp_line = 35.0f;
        int steer = (int)(Kp_line * lineError);
        int pwmL = constrain(basePWM + steer, 0, 160);
        int pwmR = constrain(basePWM - steer, 0, 160);
        setMotors(pwmL, pwmR);
      }
      break;
    }
  }
}
