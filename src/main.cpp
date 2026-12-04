/*
 * ============================================================================
 * BỘ ĐIỀU KHIỂN SẠC ZTE ZXD4000 + GIÁM SÁT PIN JK BMS (BLE) v3.0
 * Màn hình cảm ứng ESP32 2.8 inch (ESP32-2432S028R / CYD — ILI9341 & ST7789)
 * ============================================================================
 * Điểm mới nổi bật v3.0:
 *  - Bảo mật điều khiển từ xa 4G MQTT bằng chữ ký HMAC-SHA256 + bộ đếm chống
 *    phát lại (seq), không phụ thuộc đồng hồ NTP, tự sinh khóa riêng cho mỗi mạch
 *  - Bảo vệ an toàn đa tầng luôn hoạt động: Quá áp từng cell (JK BMS), quá nhiệt
 *    module ZXD4000 (>=75°C), quá nhiệt MOS/Pin BMS, BMS ngắt MOS sạc, mất CAN
 *    kéo dài khi đang sạc, hẹn giờ sạc tối đa và ngắt khi không có tải
 *  - Khởi động mềm (Soft-Start) + Tự động giảm dòng theo nhiệt độ (Thermal Derating)
 *  - Giới hạn mức sạc SOC mục tiêu (50%–100%, ví dụ sạc 80%/90% bảo vệ tuổi thọ pin)
 *  - Tự phục hồi CAN TWAI khi lỗi BUS_OFF, xóa thông số ảo khi mất CAN, hỗ trợ lưu
 *    áp/dòng mặc định an toàn vào EEPROM ZXD4000 (0x12780022)
 *  - Kết nối BLE JK BMS bất đồng bộ (không chặn Web/CAN), tự nhận diện chuẩn
 *    JK02 24S/32S, hỗ trợ tới 32 cell, nhắc luồng 0x96 định kỳ & nút nhường BLE
 *    cho điện thoại, tự động nối lại Wi-Fi nhà khi chạy chế độ AP dự phòng
 * ============================================================================
 */

#include <Arduino.h>
#include <SPI.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <WebServer.h>
#include <Preferences.h>
#include <NimBLEDevice.h>
#include "driver/twai.h"
#include <WiFiClientSecure.h>
#include <HTTPUpdate.h>
#include <Update.h>
#include "esp_ota_ops.h"
#include <PubSubClient.h>
#include "mbedtls/md.h"

// ================= CẤU HÌNH UPDATE ONLINE (OTA TỪ GITHUB) =================
#define FW_VERSION "v3.0"
#ifdef ST7789_DRIVER
  const char* DEFAULT_OTA_URL = "https://vanbinh1810.github.io/-i-u-Khi-n-S-c-ZTE-4000-qua-esp32/firmware/st7789/firmware.bin";
#else
  const char* DEFAULT_OTA_URL = "https://vanbinh1810.github.io/-i-u-Khi-n-S-c-ZTE-4000-qua-esp32/firmware/ili9341/firmware.bin";
#endif
bool   otaPending = false;
String otaUrl     = "";

// ================= CẤU HÌNH MQTT CLOUD (ĐIỀU KHIỂN TỪ XA QUA 4G) =================
WiFiClient   mqttNetClient;
PubSubClient mqttClient(mqttNetClient);
String   mqttHost      = "broker.emqx.io";
int      mqttPort      = 1883;
String   mqttKey       = "";
String   mqttSecret    = ""; // Khóa HMAC-SHA256 ký lệnh từ xa (KHÔNG bao giờ gửi lên MQTT)
String   mqttUser      = "";
String   mqttPass      = "";
bool     mqttOnline    = false;
uint32_t mqttSeq       = 1000;
uint32_t lastMqttRetry = 0;
uint32_t lastMqttPub   = 0;
bool     forceMqttPub  = false;

// ================= WI-FI DỰ PHÒNG (AP) & BẢO MẬT WEB LAN =================
#define DEFAULT_PASS "Binh2026"                   // Mật khẩu chung: Wi-Fi AP, Web LAN & Khóa ký 4G
#define AP_WIFI_PASS DEFAULT_PASS
#define SHOP_INFO    "Binh Ebike Hue : 0869924488" // Dòng thông tin hiển thị đầu màn hình
const char* AP_SSID = "ZXD4000_Charger";
const char* AP_PASS = AP_WIFI_PASS;
String   webPw         = DEFAULT_PASS; // Mật khẩu HTTP Basic Auth (user: admin)
bool     apMode        = false;
uint32_t credUntilMs   = 0;

// ================= CHÂN PHẦN CỨNG CYD 2.8" =================
#define XPT2046_IRQ   36
#define XPT2046_MOSI  32
#define XPT2046_MISO  39
#define XPT2046_CLK   25
#define XPT2046_CS    33
#define TFT_BL_PIN    21
#define BOOT_BTN_PIN  0

#define CAN_TX_PIN    GPIO_NUM_22
#define CAN_RX_PIN    GPIO_NUM_27

#define FAN_PWM_PIN   26
#define FAN_PWM_CH    0
#define FAN_PWM_FREQ  25000
#define FAN_PWM_RES   8

TFT_eSPI tft = TFT_eSPI();
SPIClass touchSPI = SPIClass(VSPI);
XPT2046_Touchscreen ts(XPT2046_CS, XPT2046_IRQ);
WebServer server(80);
Preferences prefs;

// ================= 5 TAB GIAO DIỆN =================
enum ScreenTab { TAB_MAIN = 0, TAB_BMS = 1, TAB_SETTINGS = 2, TAB_HISTORY = 3, TAB_CAN = 4 };
ScreenTab currentTab = TAB_MAIN;
bool mainUiDirty = true;

// ================= BIẾN CAN & SẠC =================
int canBaudIdx = 0;
const char* canBaudLabels[3] = { "500K", "125K", "250K" };
bool     canInstalled    = false;
uint32_t canBusOffCount  = 0;
uint32_t canTxErr        = 0;
uint32_t canRxErr        = 0;

String wifiSsid = "";
String wifiPass = "";

float setVoltage       = 54.6f;
float setCurrent       = 15.0f;
float activeCmdCurrent = 5.0f;
float cutoffCurrent    = 1.5f;
bool  autoCutoffEn     = true;
int   targetSoc        = 100;   // % SOC mục tiêu (50..100%)
int   maxChargeHours   = 0;     // 0 = mặc định bảo vệ 14h, 1..14 = giới hạn giờ
float cellLimit        = 4.25f; // Điện áp bảo vệ tối đa mỗi cell (V)
float packTempLimit    = 55.0f; // Nhiệt độ pin tối đa cho phép (°C)
bool  thermalDerating  = false;
bool  fanAutoMode      = true;
int   fanManualPct     = 50;
int   fanCurrentPct    = 50;

bool     isCharging      = false;
bool     chargeCompleted = false;
String   lastStopReason  = "";
bool     canOnline       = false;
uint8_t  moduleAddr      = 0x00;

float actualVoltage = 0.0f;
float actualCurrent = 0.0f;
float actualPower   = 0.0f;
float actualTemp    = 25.0f;

float    sessionAh       = 0.0f;
float    sessionWh       = 0.0f;
uint32_t sessionStartMs  = 0;
uint32_t sessionDuration = 0;
uint32_t lowCurrStartMs  = 0;
uint32_t socCutStartMs   = 0;
uint32_t canLostSinceMs  = 0;
uint32_t noLoadStartMs   = 0;

// Lịch sử chu kỳ sạc (tương thích ngược NVS)
#define MAX_HISTORY 10
struct ChargeRecord {
  uint32_t cycleNo;
  float    ah;
  float    wh;
  uint32_t durationSec;
  bool     fullCutoff;
};
uint32_t     totalCycles = 0;
float        totalKwh    = 0.0f;
ChargeRecord history[MAX_HISTORY];
String       historyNote[MAX_HISTORY];
int          historyCount = 0;

// Log CAN thô
#define MAX_CAN_LOG 7
struct CanLogEntry {
  uint32_t id;
  uint8_t  dlc;
  uint8_t  data[8];
};
CanLogEntry canLogs[MAX_CAN_LOG];
int         canLogCount  = 0;
bool        canLogPaused = false;
bool        canLogDirty  = false;

// ================= BIẾN JK BMS (BLE) =================
NimBLEClient*               jkClient     = nullptr;
NimBLERemoteCharacteristic* jkWriteChar  = nullptr;
NimBLERemoteCharacteristic* jkNotifyChar = nullptr;

String  jkMac               = "";
uint8_t jkAddrType          = 0;
String  jkName              = "Chua ket noi";
String  jkLastErr           = "";
bool    jkConnected         = false;
bool    jk32sMode           = true;  // Tự động nhận diện 24S/32S khi nhận gói dữ liệu
bool    jkAutoConnectPaused = false; // Tạm ngắt để nhường kết nối BLE cho App điện thoại
bool    jkNeedScan          = false;
bool    jkDataDirty         = false;

// Yêu cầu kết nối BLE bất đồng bộ (chạy trong loop, không chặn HTTP/CAN)
bool    reqConnectBle       = false;
bool    bleConnectingNow    = false;
String  reqConnectMac       = "";
uint8_t reqConnectType      = 0;
String  reqConnectName      = "";

#define MAX_BLE_LIST 12
struct BleDevInfo {
  String  name;
  String  mac;
  uint8_t addrType;
  int     rssi;
  bool    isJk;
};
BleDevInfo bleList[MAX_BLE_LIST];
int        bleListCount   = 0;
bool       bleScanRunning = false;
bool       bleScanReqWeb  = false;

#define MAX_SAVED_BMS 5
struct SavedBms {
  char    name[20];
  char    mac[18];
  uint8_t addrType;
  bool    is32s;
};
SavedBms savedBms[MAX_SAVED_BMS];
int      savedBmsCount = 0;
int      activeBmsIdx  = -1;
int      reqSwitchBms  = -1;

uint8_t  jkBuf[340];
uint16_t jkBufLen    = 0;
uint32_t jkLastRxMs  = 0;

float    jkCells[32]   = {0};
uint8_t  jkCellNum[32] = {0};
uint8_t  jkCellCount   = 0;
float    jkMinCell     = 0.0f;
float    jkMaxCell     = 0.0f;
uint8_t  jkMinPos      = 0; // vị trí trong mảng jkCells (1-based)
uint8_t  jkMaxPos      = 0;
float    jkDeltaMv     = 0.0f;
float    jkPackV       = 0.0f;
float    jkPackI       = 0.0f;
int      jkSoc         = 0;
float    jkRemAh       = 0.0f;
float    jkCapAh       = 0.0f;
float    jkMosTemp     = 0.0f;
float    jkTemp1       = 0.0f;
float    jkTemp2       = 0.0f;
float    jkBalI        = 0.0f;
bool     jkChgMos      = false;
bool     jkDisMos      = false;

uint32_t lastRxTime    = 0;
uint32_t lastTxTime    = 0;
uint32_t lastEnergyMs  = 0;
uint32_t lastTouchTime = 0;

// ================= CÂN CHỈNH CẢM ỨNG & TIẾT KIỆM MÀN HÌNH =================
int touchX1 = 200,  touchX2 = 3700;
int touchY1 = 240,  touchY2 = 3800;
const int sleepPresets[5] = { 0, 30, 60, 120, 300 }; // giây (0 = Luôn sáng)
const char* sleepLabels[5] = { "OFF", "30s", "1p", "2p", "5p" };
int      sleepPresetIdx  = 3;
bool     screenAsleep    = false;
uint32_t lastActivityMs  = 0;
uint32_t bootHoldStartMs = 0;

// ================= TIỆN ÍCH CHUỖI & MẬT MÃ =================
static String randomToken(int n) {
  static const char A[] = "abcdefghjkmnpqrstuvwxyzABCDEFGHJKLMNPQRSTUVWXYZ23456789";
  String s;
  s.reserve(n + 1);
  for (int i = 0; i < n; i++) s += A[esp_random() % (sizeof(A) - 1)];
  return s;
}

static String defaultDeviceKey() {
  uint64_t mac = ESP.getEfuseMac();
  char buf[24];
  snprintf(buf, sizeof(buf), "zxd_%04x%04x",
           (unsigned)((mac >> 16) & 0xFFFF), (unsigned)((mac >> 32) & 0xFFFF));
  return String(buf);
}

static String jsonEsc(const String& in) {
  String out;
  out.reserve(in.length() + 4);
  for (size_t i = 0; i < in.length(); i++) {
    char c = in[i];
    if (c == '"') out += "\\\"";
    else if (c == '\\') out += "\\\\";
    else if ((uint8_t)c >= 0x20) out += c;
  }
  return out;
}

static String hmacSha256Hex(const String& key, const String& data) {
  uint8_t out[32];
  mbedtls_md_context_t ctx;
  mbedtls_md_init(&ctx);
  mbedtls_md_setup(&ctx, mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), 1);
  mbedtls_md_hmac_starts(&ctx, (const unsigned char*)key.c_str(), key.length());
  mbedtls_md_hmac_update(&ctx, (const unsigned char*)data.c_str(), data.length());
  mbedtls_md_hmac_finish(&ctx, out);
  mbedtls_md_free(&ctx);
  char hex[65];
  for (int i = 0; i < 32; i++) snprintf(hex + i * 2, 3, "%02x", out[i]);
  hex[64] = '\0';
  return String(hex);
}

// ================= NVS FLASH =================
void loadSettingsAndHistory() {
  prefs.begin("zxd4000", false);
  wifiSsid       = prefs.getString("wSsid", "");
  wifiPass       = prefs.getString("wPass", "");
  mqttHost       = prefs.getString("mHost", "broker.emqx.io");
  mqttPort       = prefs.getInt("mPort", 1883);
  mqttKey        = prefs.getString("mKey", "");
  if (mqttKey.length() < 6 || mqttKey == "zxd4000_vanbinh1810") {
    mqttKey = defaultDeviceKey();
    prefs.putString("mKey", mqttKey);
  }
  mqttSecret     = prefs.getString("mSec", DEFAULT_PASS);
  webPw          = prefs.getString("wPw", DEFAULT_PASS);
  // Chuyển đổi 1 lần: đặt toàn bộ mật khẩu về mặc định chung (người dùng vẫn đổi lại được sau đó)
  if (prefs.getInt("pwVer", 0) < 4) {
    mqttSecret = DEFAULT_PASS;
    webPw      = DEFAULT_PASS;
    prefs.putString("mSec", mqttSecret);
    prefs.putString("wPw", webPw);
    prefs.putInt("pwVer", 4);
  }
  if (mqttSecret.length() < 6) {
    mqttSecret = DEFAULT_PASS;
    prefs.putString("mSec", mqttSecret);
  }
  mqttUser       = prefs.getString("mUser", "");
  mqttPass       = prefs.getString("mPass", "");
  jkMac          = prefs.getString("jkMac", "");
  jkAddrType     = prefs.getUChar("jkType", 0);
  jk32sMode      = prefs.getBool("jk32s", true);
  canBaudIdx     = constrain(prefs.getInt("canBaud", 0), 0, 2);
  touchX1        = prefs.getInt("tX1", 200);
  touchX2        = prefs.getInt("tX2", 3700);
  touchY1        = prefs.getInt("tY1", 240);
  touchY2        = prefs.getInt("tY2", 3800);
  sleepPresetIdx = constrain(prefs.getInt("slpIdx", 3), 0, 4);
  setVoltage     = constrain(prefs.getFloat("setV", 54.6f), 42.0f, 58.5f);
  setCurrent     = constrain(prefs.getFloat("setI", 15.0f), 5.0f, 75.0f);
  cutoffCurrent  = constrain(prefs.getFloat("cutI", 1.5f), 0.5f, 15.0f);
  autoCutoffEn   = prefs.getBool("autoCut", true);
  targetSoc      = constrain(prefs.getInt("socCut", 100), 50, 100);
  maxChargeHours = constrain(prefs.getInt("maxH", 0), 0, 14);
  cellLimit      = constrain(prefs.getFloat("cellLim", 4.25f), 3.40f, 4.35f);
  packTempLimit  = constrain(prefs.getFloat("pTmpLim", 55.0f), 40.0f, 70.0f);
  fanAutoMode    = prefs.getBool("fanAuto", true);
  fanManualPct   = constrain(prefs.getInt("fanPct", 50), 0, 100);
  totalCycles    = prefs.getUInt("cycles", 0);
  totalKwh       = prefs.getFloat("totKwh", 0.0f);
  historyCount   = constrain(prefs.getInt("hCount", 0), 0, MAX_HISTORY);
  savedBmsCount  = constrain(prefs.getInt("bmsCnt", 0), 0, MAX_SAVED_BMS);
  activeBmsIdx   = prefs.getInt("bmsIdx", -1);

  for (int i = 0; i < savedBmsCount; i++) {
    char k[12]; snprintf(k, sizeof(k), "bms_%d", i);
    if (prefs.getBytesLength(k) == sizeof(SavedBms)) {
      prefs.getBytes(k, &savedBms[i], sizeof(SavedBms));
    }
  }

  int validHist = 0;
  for (int i = 0; i < historyCount; i++) {
    char key[12], nkey[12];
    snprintf(key, sizeof(key), "rec_%d", i);
    snprintf(nkey, sizeof(nkey), "rn_%d", i);
    if (prefs.getBytesLength(key) == sizeof(ChargeRecord)) {
      prefs.getBytes(key, &history[validHist], sizeof(ChargeRecord));
      historyNote[validHist] = prefs.getString(nkey, history[validHist].fullCutoff ? "DAY" : "DUNG");
      validHist++;
    }
  }
  historyCount = validHist;
  prefs.end();
}

void saveSettings() {
  prefs.begin("zxd4000", false);
  prefs.putInt("canBaud", canBaudIdx);
  prefs.putInt("slpIdx", sleepPresetIdx);
  prefs.putInt("tX1", touchX1); prefs.putInt("tX2", touchX2);
  prefs.putInt("tY1", touchY1); prefs.putInt("tY2", touchY2);
  prefs.putBool("jk32s", jk32sMode);
  prefs.putFloat("setV", setVoltage);
  prefs.putFloat("setI", setCurrent);
  prefs.putFloat("cutI", cutoffCurrent);
  prefs.putBool("autoCut", autoCutoffEn);
  prefs.putInt("socCut", targetSoc);
  prefs.putInt("maxH", maxChargeHours);
  prefs.putFloat("cellLim", cellLimit);
  prefs.putFloat("pTmpLim", packTempLimit);
  prefs.putBool("fanAuto", fanAutoMode);
  prefs.putInt("fanPct", fanManualPct);
  prefs.end();
}

void persistSavedBms() {
  prefs.begin("zxd4000", false);
  prefs.putInt("bmsCnt", savedBmsCount);
  prefs.putInt("bmsIdx", activeBmsIdx);
  for (int i = 0; i < savedBmsCount; i++) {
    char k[12]; snprintf(k, sizeof(k), "bms_%d", i);
    prefs.putBytes(k, &savedBms[i], sizeof(SavedBms));
  }
  prefs.end();
}

int upsertSavedBms(const String& name, const String& mac, uint8_t addrType, bool is32s) {
  String macUp = mac; macUp.toUpperCase();
  for (int i = 0; i < savedBmsCount; i++) {
    if (String(savedBms[i].mac).equalsIgnoreCase(macUp)) {
      if (name.length() > 0) strncpy(savedBms[i].name, name.c_str(), 19);
      savedBms[i].name[19] = '\0';
      savedBms[i].addrType = addrType;
      savedBms[i].is32s    = is32s;
      activeBmsIdx = i;
      persistSavedBms();
      return i;
    }
  }
  int slot = (savedBmsCount < MAX_SAVED_BMS) ? savedBmsCount++ : (MAX_SAVED_BMS - 1);
  String finalName = name.length() > 0 ? name : ("JK_" + macUp.substring(max(0, (int)macUp.length() - 5)));
  strncpy(savedBms[slot].name, finalName.c_str(), 19); savedBms[slot].name[19] = '\0';
  strncpy(savedBms[slot].mac,  macUp.c_str(), 17);     savedBms[slot].mac[17]  = '\0';
  savedBms[slot].addrType = addrType;
  savedBms[slot].is32s    = is32s;
  activeBmsIdx = slot;
  persistSavedBms();
  return slot;
}

void deleteSavedBms(int idx) {
  if (idx < 0 || idx >= savedBmsCount) return;
  for (int i = idx; i < savedBmsCount - 1; i++) savedBms[i] = savedBms[i + 1];
  savedBmsCount--;
  if (activeBmsIdx == idx) activeBmsIdx = -1;
  else if (activeBmsIdx > idx) activeBmsIdx--;
  persistSavedBms();
}

void saveJkMac() {
  prefs.begin("zxd4000", false);
  prefs.putString("jkMac", jkMac);
  prefs.putUChar("jkType", jkAddrType);
  prefs.end();
}

void saveChargeCycle(bool reachedFull, const String& note) {
  if (sessionDuration < 15 && sessionWh < 1.0f) return;
  totalCycles++;
  totalKwh += (sessionWh / 1000.0f);
  for (int i = MAX_HISTORY - 1; i > 0; i--) {
    history[i]     = history[i - 1];
    historyNote[i] = historyNote[i - 1];
  }
  history[0]     = { totalCycles, sessionAh, sessionWh, sessionDuration, reachedFull };
  historyNote[0] = note.length() > 0 ? note : String(reachedFull ? "DAY" : "DUNG");
  if (historyCount < MAX_HISTORY) historyCount++;

  prefs.begin("zxd4000", false);
  prefs.putUInt("cycles", totalCycles);
  prefs.putFloat("totKwh", totalKwh);
  prefs.putInt("hCount", historyCount);
  for (int i = 0; i < historyCount; i++) {
    char key[12], nkey[12];
    snprintf(key, sizeof(key), "rec_%d", i);
    snprintf(nkey, sizeof(nkey), "rn_%d", i);
    prefs.putBytes(key, &history[i], sizeof(ChargeRecord));
    prefs.putString(nkey, historyNote[i]);
  }
  prefs.end();
}

void clearHistory() {
  totalCycles = 0; totalKwh = 0.0f; historyCount = 0;
  prefs.begin("zxd4000", false);
  prefs.putUInt("cycles", 0);
  prefs.putFloat("totKwh", 0.0f);
  prefs.putInt("hCount", 0);
  prefs.end();
}

// Khai báo trước hàm nhận CAN để gọi xen kẽ khi kết nối BLE
void pumpCanRx();

// ================= JK BMS BLE DECODER (TỰ ĐỘNG NHẬN DIỆN JK02_24S & JK02_32S) =================
static uint16_t jkU16(const uint8_t* d, int i) { return (uint16_t)d[i] | ((uint16_t)d[i + 1] << 8); }
static uint32_t jkU32(const uint8_t* d, int i) { return (uint32_t)jkU16(d, i) | ((uint32_t)jkU16(d, i + 2) << 16); }

void decodeJkCellInfo(const uint8_t* d) {
  // Tính tổng áp 24 cell đầu (cùng vị trí byte ở cả 24S và 32S) để tự nhận diện chuẩn khung
  float sum24 = 0.0f;
  for (int i = 0; i < 24; i++) {
    float cv = jkU16(d, 6 + i * 2) * 0.001f;
    if (cv > 0.5f && cv < 5.0f) sum24 += cv;
  }
  if (sum24 > 10.0f) {
    int offCur = jk32sMode ? 32 : 0;
    int offAlt = jk32sMode ? 0 : 32;
    float pvCur = jkU32(d, 118 + offCur) * 0.001f;
    uint8_t socCur = d[141 + offCur];
    float pvAlt = jkU32(d, 118 + offAlt) * 0.001f;
    uint8_t socAlt = d[141 + offAlt];
    if ((pvCur < sum24 * 0.6f || pvCur > sum24 * 1.6f || socCur > 100) &&
        (pvAlt >= sum24 * 0.85f && pvAlt <= sum24 * 1.45f && socAlt <= 100)) {
      jk32sMode = !jk32sMode;
      if (activeBmsIdx >= 0 && activeBmsIdx < savedBmsCount) {
        savedBms[activeBmsIdx].is32s = jk32sMode;
      }
    }
  }

  int maxCells = jk32sMode ? 32 : 24;
  int off      = jk32sMode ? 32 : 0;

  uint8_t cnt = 0;
  float minV = 99.0f, maxV = 0.0f;
  uint8_t minP = 0, maxP = 0;

  for (int i = 0; i < maxCells; i++) {
    float cv = jkU16(d, 6 + i * 2) * 0.001f;
    if (cv > 0.5f && cv < 5.0f && cnt < 32) {
      jkCells[cnt]   = cv;
      jkCellNum[cnt] = i + 1;
      cnt++;
      if (cv < minV) { minV = cv; minP = cnt; }
      if (cv > maxV) { maxV = cv; maxP = cnt; }
    }
  }
  jkCellCount = cnt;
  jkMinCell   = (cnt > 0) ? minV : 0.0f;
  jkMaxCell   = (cnt > 0) ? maxV : 0.0f;
  jkMinPos    = minP;
  jkMaxPos    = maxP;
  jkDeltaMv   = (cnt > 0) ? (maxV - minV) * 1000.0f : 0.0f;

  jkPackV   = jkU32(d, 118 + off) * 0.001f;
  jkPackI   = (int32_t)jkU32(d, 126 + off) * 0.001f;
  jkTemp1   = (int16_t)jkU16(d, 130 + off) * 0.1f;
  jkTemp2   = (int16_t)jkU16(d, 132 + off) * 0.1f;
  jkMosTemp = (int16_t)jkU16(d, jk32sMode ? (112 + off) : (134 + off)) * 0.1f;
  jkBalI    = (int16_t)jkU16(d, 138 + off) * 0.001f;
  jkSoc     = constrain((int)d[141 + off], 0, 100);
  jkRemAh   = jkU32(d, 142 + off) * 0.001f;
  jkCapAh   = jkU32(d, 146 + off) * 0.001f;
  jkChgMos  = (d[166 + off] != 0);
  jkDisMos  = (d[167 + off] != 0);

  jkLastRxMs  = millis();
  jkDataDirty = true;
}

void jkSendCmd(uint8_t cmd) {
  if (!jkWriteChar) return;
  uint8_t frame[20] = {0};
  frame[0] = 0xAA; frame[1] = 0x55; frame[2] = 0x90; frame[3] = 0xEB;
  frame[4] = cmd;  frame[5] = 0x00;
  uint8_t sum = 0;
  for (int i = 0; i < 19; i++) sum += frame[i];
  frame[19] = sum;
  jkWriteChar->writeValue(frame, 20, false);
}

void jkNotifyCallback(NimBLERemoteCharacteristic* pChr, uint8_t* pData, size_t len, bool isNotify) {
  (void)pChr; (void)isNotify;
  if (len >= 4 && pData[0] == 0x55 && pData[1] == 0xAA && pData[2] == 0xEB && pData[3] == 0x90) {
    jkBufLen = 0;
  }
  if (jkBufLen + len > sizeof(jkBuf)) {
    jkBufLen = 0;
    return;
  }
  memcpy(jkBuf + jkBufLen, pData, len);
  jkBufLen += len;

  if (jkBufLen >= 300) {
    uint8_t crc = 0;
    for (int i = 0; i < 299; i++) crc += jkBuf[i];
    if (crc == jkBuf[299] && jkBuf[4] == 0x02) {
      decodeJkCellInfo(jkBuf);
    }
    jkBufLen = 0;
  }
}

void disconnectJkBms(bool pauseAutoReconnect) {
  jkAutoConnectPaused = pauseAutoReconnect;
  if (jkClient && jkClient->isConnected()) {
    jkClient->disconnect();
  }
  jkConnected = false;
  jkWriteChar = nullptr;
  jkNotifyChar = nullptr;
  if (pauseAutoReconnect) {
    jkLastErr = "Da ngat BLE (nhuong ket noi cho App ĐT)";
  }
}

bool connectJkBmsByMac(const String& mac, uint8_t addrType) {
  bleConnectingNow = true;
  jkLastErr = "";
  if (mac.length() < 11) {
    jkLastErr = "MAC khong hop le";
    bleConnectingNow = false;
    return false;
  }
  if (jkClient && jkClient->isConnected()) {
    jkClient->disconnect();
    delay(120);
  }
  if (!jkClient) {
    jkClient = NimBLEDevice::createClient();
  }
  jkClient->setConnectTimeout(4);

  pumpCanRx();
  NimBLEAddress addr(mac.c_str(), addrType);
  if (!jkClient->connect(addr)) {
    pumpCanRx();
    NimBLEAddress addrAlt(mac.c_str(), addrType == 0 ? 1 : 0);
    if (!jkClient->connect(addrAlt)) {
      jkConnected = false;
      jkLastErr = "Khong ket noi duoc BLE (tat App JK tren ĐT & dua gan pin)";
      bleConnectingNow = false;
      return false;
    }
  }
  pumpCanRx();

  NimBLERemoteService* pSvc = jkClient->getService(NimBLEUUID((uint16_t)0xFFE0));
  if (!pSvc) pSvc = jkClient->getService(NimBLEUUID((uint16_t)0xFF00));
  if (!pSvc) {
    jkClient->disconnect();
    jkConnected = false;
    jkLastErr = "Thiet bi khong co dich vu JK BMS (0xFFE0)";
    bleConnectingNow = false;
    return false;
  }

  jkWriteChar  = nullptr;
  jkNotifyChar = nullptr;
  NimBLEUUID uuidFFE1((uint16_t)0xFFE1);
  auto* chars = pSvc->getCharacteristics(true);

  for (auto* c : *chars) {
    if (c->getUUID().equals(uuidFFE1)) {
      if (c->canNotify() && !jkNotifyChar) jkNotifyChar = c;
      if ((c->canWriteNoResponse() || c->canWrite()) && !jkWriteChar) jkWriteChar = c;
    }
  }
  if (!jkNotifyChar || !jkWriteChar) {
    for (auto* c : *chars) {
      if (c->canNotify() && !jkNotifyChar) jkNotifyChar = c;
      if ((c->canWriteNoResponse() || c->canWrite()) && !jkWriteChar) jkWriteChar = c;
    }
  }

  if (!jkNotifyChar || !jkWriteChar) {
    jkClient->disconnect();
    jkConnected = false;
    jkLastErr = "Khong tim thay kenh du lieu 0xFFE1";
    bleConnectingNow = false;
    return false;
  }

  jkBufLen = 0;
  jkNotifyChar->subscribe(true, jkNotifyCallback);
  delay(180);
  pumpCanRx();
  jkSendCmd(0x97); // Device info
  delay(180);
  pumpCanRx();
  jkSendCmd(0x96); // Cell info stream
  jkConnected         = true;
  jkAutoConnectPaused = false;
  jkLastRxMs          = millis();
  bleConnectingNow    = false;
  return true;
}

void scanBleDevicesToList() {
  bleScanRunning = true;
  if (jkClient && jkClient->isConnected()) {
    jkClient->disconnect();
    jkConnected = false;
    delay(120);
  }
  bleListCount = 0;
  NimBLEScan* pScan = NimBLEDevice::getScan();
  pScan->stop();
  pScan->clearResults();
  pScan->setActiveScan(true);
  pScan->setInterval(160);
  pScan->setWindow(50);
  pScan->setDuplicateFilter(true);
  NimBLEScanResults results = pScan->start(5, false);
  pumpCanRx();

  for (int i = 0; i < results.getCount() && bleListCount < MAX_BLE_LIST; i++) {
    NimBLEAdvertisedDevice dev = results.getDevice(i);
    String name = dev.getName().c_str();
    String mac  = dev.getAddress().toString().c_str();
    bool matchSvc  = dev.isAdvertisingService(NimBLEUUID((uint16_t)0xFFE0));
    bool matchName = (name.startsWith("JK") || name.indexOf("JK-") >= 0 || name.indexOf("JK_") >= 0);
    bool isJk = matchSvc || matchName;

    int pos = bleListCount;
    if (isJk) {
      for (int k = bleListCount; k > 0; k--) bleList[k] = bleList[k - 1];
      pos = 0;
    }
    bleList[pos].name     = (name.length() > 0) ? name : "(Khong ten)";
    bleList[pos].mac      = mac;
    bleList[pos].addrType = dev.getAddress().getType();
    bleList[pos].rssi     = dev.getRSSI();
    bleList[pos].isJk     = isJk;
    bleListCount++;
  }
  pScan->clearResults();
  bleScanRunning = false;
}

bool scanAndConnectJkBms() {
  jkAutoConnectPaused = false;
  if (jkClient && jkClient->isConnected()) {
    jkClient->disconnect();
    jkConnected = false;
  }
  NimBLEScan* pScan = NimBLEDevice::getScan();
  pScan->stop();
  pScan->clearResults();
  pScan->setActiveScan(true);
  pScan->setInterval(160);
  pScan->setWindow(50);
  NimBLEScanResults results = pScan->start(5, false);
  pumpCanRx();

  for (int i = 0; i < results.getCount(); i++) {
    NimBLEAdvertisedDevice dev = results.getDevice(i);
    String name = dev.getName().c_str();
    bool matchSvc  = dev.isAdvertisingService(NimBLEUUID((uint16_t)0xFFE0));
    bool matchName = (name.startsWith("JK") || name.indexOf("JK-") >= 0 || name.indexOf("JK_") >= 0);
    if (matchSvc || matchName) {
      jkMac      = dev.getAddress().toString().c_str();
      jkAddrType = dev.getAddress().getType();
      jkName     = name.length() > 0 ? name : jkMac;
      saveJkMac();
      upsertSavedBms(jkName, jkMac, jkAddrType, jk32sMode);
      pScan->clearResults();
      return connectJkBmsByMac(jkMac, jkAddrType);
    }
  }
  pScan->clearResults();
  jkLastErr = "Khong tim thay JK BMS nao khi quet BLE";
  return false;
}

// ================= QUẠT PWM =================
void initFanPWM() {
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  ledcAttach(FAN_PWM_PIN, FAN_PWM_FREQ, FAN_PWM_RES);
#else
  ledcSetup(FAN_PWM_CH, FAN_PWM_FREQ, FAN_PWM_RES);
  ledcAttachPin(FAN_PWM_PIN, FAN_PWM_CH);
#endif
}

void updateFanSpeed() {
  if (fanAutoMode) {
    float refTemp = canOnline ? actualTemp : 25.0f;
    if (jkConnected && (millis() - jkLastRxMs < 10000UL) && jkMosTemp > refTemp && jkMosTemp < 120.0f) {
      refTemp = jkMosTemp;
    }
    if (!isCharging && refTemp < 36.0f) fanCurrentPct = 0;
    else if (refTemp <= 35.0f) fanCurrentPct = 30;
    else if (refTemp >= 60.0f) fanCurrentPct = 100;
    else fanCurrentPct = (int)(30 + (refTemp - 35.0f) * (70.0f / 25.0f));
  } else {
    fanCurrentPct = constrain(fanManualPct, 0, 100);
  }
  uint32_t duty = map(fanCurrentPct, 0, 100, 0, 255);
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  ledcWrite(FAN_PWM_PIN, duty);
#else
  ledcWrite(FAN_PWM_CH, duty);
#endif
}

// ================= CAN BUS ZTE ZXD4000 & TỰ PHỤC HỒI BUS_OFF =================
void initCAN(int baudIndex) {
  if (canInstalled) {
    twai_stop();
    twai_driver_uninstall();
    canInstalled = false;
  }
  canBaudIdx = constrain(baudIndex, 0, 2);
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  g_config.tx_queue_len = 10;
  g_config.rx_queue_len = 16;
  twai_timing_config_t  t_config = TWAI_TIMING_CONFIG_500KBITS();
  if (canBaudIdx == 1) t_config = TWAI_TIMING_CONFIG_125KBITS();
  else if (canBaudIdx == 2) t_config = TWAI_TIMING_CONFIG_250KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK && twai_start() == ESP_OK) {
    canInstalled = true;
  }
  canOnline = false;
}

void checkCanHealth() {
  if (!canInstalled) return;
  twai_status_info_t st;
  if (twai_get_status_info(&st) == ESP_OK) {
    canTxErr = st.tx_error_counter;
    canRxErr = st.rx_error_counter;
    if (st.state == TWAI_STATE_BUS_OFF) {
      canBusOffCount++;
      twai_initiate_recovery();
    } else if (st.state == TWAI_STATE_STOPPED) {
      twai_start();
    }
  }
}

void pushCanLog(const twai_message_t& msg) {
  if (canLogPaused) return;
  for (int i = MAX_CAN_LOG - 1; i > 0; i--) canLogs[i] = canLogs[i - 1];
  canLogs[0].id  = msg.identifier;
  canLogs[0].dlc = min((uint8_t)8, msg.data_length_code);
  memcpy(canLogs[0].data, msg.data, canLogs[0].dlc);
  if (canLogCount < MAX_CAN_LOG) canLogCount++;
  canLogDirty = true;
}

void sendZteVoltageCurrent(float voltage, float current, bool saveOffline = false) {
  if (!canInstalled) return;
  voltage = constrain(voltage, 42.0f, 58.5f);
  current = constrain(current, 5.0f, 75.0f);
  uint16_t vRaw = (uint16_t)roundf(voltage * 10.0f);
  uint16_t iRaw = (uint16_t)roundf(current * 10.0f);

  twai_message_t txMsg = {};
  txMsg.identifier = saveOffline ? 0x12780022 : 0x12780020;
  txMsg.extd = 1;
  txMsg.data_length_code = 8;
  txMsg.data[0] = 0x78;
  txMsg.data[1] = saveOffline ? 0x22 : 0x20;
  txMsg.data[2] = 0x02;
  txMsg.data[3] = 0x58;
  txMsg.data[4] = (vRaw >> 8) & 0xFF;
  txMsg.data[5] = vRaw & 0xFF;
  txMsg.data[6] = (iRaw >> 8) & 0xFF;
  txMsg.data[7] = iRaw & 0xFF;
  twai_transmit(&txMsg, pdMS_TO_TICKS(25));
}

void sendZtePowerState(bool enableOutput) {
  if (!canInstalled) return;
  twai_message_t txMsg = {};
  txMsg.identifier = 0x12780030 | ((uint32_t)moduleAddr << 8);
  txMsg.extd = 1;
  txMsg.data_length_code = 8;
  txMsg.data[0] = 0x78;
  txMsg.data[1] = 0x30;
  txMsg.data[2] = enableOutput ? 0x01 : 0x00;
  txMsg.data[3] = enableOutput ? 0x10 : 0x00;
  twai_transmit(&txMsg, pdMS_TO_TICKS(25));
}

void pollZteTelemetry() {
  if (!canInstalled) return;
  twai_message_t txMsg = {};
  txMsg.identifier = 0x1A780012 | ((uint32_t)moduleAddr << 8);
  txMsg.extd = 1;
  txMsg.data_length_code = 8;
  txMsg.data[0] = 0x78;
  txMsg.data[1] = 0x10;
  twai_transmit(&txMsg, pdMS_TO_TICKS(25));
}

void decodeZteFrame(const twai_message_t& rxMsg) {
  if (!rxMsg.extd || rxMsg.data_length_code < 8) return;
  if ((rxMsg.identifier & 0xFF00FF00) == 0x1A007800) moduleAddr = (rxMsg.identifier >> 16) & 0xFF;
  if ((rxMsg.identifier & 0xFF00FFFF) == 0x1A007810 && rxMsg.data[1] == 0x42) {
    actualVoltage = (((uint16_t)rxMsg.data[2] << 8) | rxMsg.data[3]) / 10.0f;
    actualCurrent = (((uint16_t)rxMsg.data[4] << 8) | rxMsg.data[5]) / 10.0f;
    actualPower   = actualVoltage * actualCurrent;
    actualTemp    = ((int16_t)(((uint16_t)rxMsg.data[6] << 8) | rxMsg.data[7])) / 10.0f;
  }
}

void drawHeaderAndTabs();

void pumpCanRx() {
  if (!canInstalled) return;
  twai_message_t rxMsg;
  while (twai_receive(&rxMsg, 0) == ESP_OK) {
    lastRxTime = millis();
    if (!canOnline) {
      canOnline = true;
      if (!screenAsleep) drawHeaderAndTabs();
    }
    pushCanLog(rxMsg);
    decodeZteFrame(rxMsg);
  }
}

// ================= LOGIC SẠC, KHỞI ĐỘNG MỀM, GIẢM DÒNG NHIỆT & BẢO VỆ =================
float computeEffectiveCurrent() {
  float maxAllowed = setCurrent;
  thermalDerating = false;

  if (canOnline && actualTemp > 62.0f) {
    float factor = constrain(1.0f - (actualTemp - 62.0f) * (0.60f / 11.0f), 0.35f, 1.0f);
    maxAllowed = min(maxAllowed, max(5.0f, setCurrent * factor));
    thermalDerating = true;
  }

  bool jkFresh = jkConnected && (millis() - jkLastRxMs < 10000UL) && jkPackV > 1.0f;
  if (jkFresh) {
    float btMax = -99.0f;
    if (jkTemp1 > -30.0f && jkTemp1 < 125.0f) btMax = max(btMax, jkTemp1);
    if (jkTemp2 > -30.0f && jkTemp2 < 125.0f) btMax = max(btMax, jkTemp2);
    float warnTemp = packTempLimit - 8.0f;
    if (btMax > warnTemp) {
      float factor = constrain(1.0f - (btMax - warnTemp) * (0.60f / 7.0f), 0.35f, 1.0f);
      maxAllowed = min(maxAllowed, max(5.0f, setCurrent * factor));
      thermalDerating = true;
    }
  }

  // Khởi động mềm (Soft-Start): tăng tối đa +5A mỗi giây để bảo vệ BMS và nguồn AC
  if (activeCmdCurrent < maxAllowed) {
    activeCmdCurrent = min(maxAllowed, activeCmdCurrent + 5.0f);
  } else {
    activeCmdCurrent = maxAllowed;
  }
  return activeCmdCurrent;
}

int computeEtaMinutes() {
  if (!isCharging || !jkConnected || (millis() - jkLastRxMs > 12000UL)) return -1;
  if (jkCapAh < 1.0f || jkCapAh > 1200.0f || jkSoc >= targetSoc) return 0;
  float chgI = (jkPackI > 0.3f) ? jkPackI : actualCurrent;
  if (chgI < 0.3f) return -1;
  float needAh = ((float)(targetSoc - jkSoc) / 100.0f) * jkCapAh;
  float mins   = (needAh / chgI) * 60.0f + (targetSoc >= 98 ? 10.0f : 2.0f);
  return constrain((int)roundf(mins), 1, 1440);
}

void startCharging() {
  lastStopReason   = "";
  isCharging       = true;
  chargeCompleted  = false;
  thermalDerating  = false;
  activeCmdCurrent = min(setCurrent, 5.0f);
  sessionAh        = 0.0f;
  sessionWh        = 0.0f;
  sessionDuration  = 0;
  sessionStartMs   = millis();
  lastEnergyMs     = millis();
  lowCurrStartMs   = 0;
  socCutStartMs    = 0;
  canLostSinceMs   = 0;
  noLoadStartMs    = 0;
  mainUiDirty      = true;
  forceMqttPub     = true;
  sendZteVoltageCurrent(setVoltage, activeCmdCurrent, false);
  sendZtePowerState(true);
}

void stopCharging(bool reachedFull, const char* reason = "") {
  String why = (reason && reason[0]) ? String(reason) : String(reachedFull ? "DAY - TU NGAT" : "NGUOI DUNG DUNG");
  if (isCharging) saveChargeCycle(reachedFull, why);
  isCharging       = false;
  chargeCompleted  = reachedFull;
  thermalDerating  = false;
  activeCmdCurrent = 5.0f;
  lowCurrStartMs   = 0;
  socCutStartMs    = 0;
  canLostSinceMs   = 0;
  noLoadStartMs    = 0;
  lastStopReason   = why;
  mainUiDirty      = true;
  forceMqttPub     = true;
  sendZtePowerState(false);
  sendZtePowerState(false);
}

void updateChargingLogic() {
  if (!isCharging) return;
  uint32_t now = millis();
  float dtHours = (now - lastEnergyMs) / 3600000.0f;
  lastEnergyMs = now;
  sessionDuration = (now - sessionStartMs) / 1000;

  // Chỉ cộng dồn Ah/Wh khi CAN thực sự đang online (tránh cộng số ảo khi mất CAN)
  if (canOnline && dtHours > 0.0f && dtHours < 0.05f) {
    sessionAh += actualCurrent * dtHours;
    sessionWh += actualPower * dtHours;
  }

  bool jkFresh = jkConnected && (now - jkLastRxMs < 10000UL) && jkPackV > 1.0f;

  // ===== 1. BẢO VỆ AN TOÀN BẮT BUỘC (luôn hoạt động kể cả khi tắt Tự ngắt đầy) =====
  static uint8_t  ovCellHits   = 0;
  static uint8_t  otZxdHits    = 0;
  static uint8_t  otBmsHits    = 0;
  static uint32_t chgMosOffMs  = 0;

  // 1a. Mất kết nối CAN liên tục > 15 giây khi đang sạc
  if (!canOnline) {
    if (canLostSinceMs == 0) canLostSinceMs = now;
    else if (now - canLostSinceMs >= 15000UL) {
      stopCharging(false, "MAT TIN HIEU CAN (>15S)");
      return;
    }
  } else {
    canLostSinceMs = 0;
  }

  // 1b. Quá nhiệt module nguồn ZXD4000 (>= 75°C trong 3 chu kỳ liên tiếp)
  if (canOnline && actualTemp >= 75.0f && actualTemp < 150.0f) {
    if (++otZxdHits >= 3) { otZxdHits = 0; stopCharging(false, "QUA NHIET ZXD4000 (>=75C)"); return; }
  } else otZxdHits = 0;

  // 1c. Quá áp bất kỳ cell nào trên JK BMS
  if (jkFresh && jkMaxCell >= cellLimit) {
    if (++ovCellHits >= 3) { ovCellHits = 0; stopCharging(false, "BAO VE QUA AP CELL"); return; }
  } else ovCellHits = 0;

  // 1d. Quá nhiệt MOS hoặc đầu dò nhiệt pin trên JK BMS
  if (jkFresh) {
    float bt1 = (jkTemp1 > -30.0f && jkTemp1 < 125.0f) ? jkTemp1 : 25.0f;
    float bt2 = (jkTemp2 > -30.0f && jkTemp2 < 125.0f) ? jkTemp2 : 25.0f;
    float mT  = (jkMosTemp > -30.0f && jkMosTemp < 135.0f) ? jkMosTemp : 25.0f;
    if (mT >= 85.0f || max(bt1, bt2) >= packTempLimit) {
      if (++otBmsHits >= 3) { otBmsHits = 0; stopCharging(false, "QUA NHIET PIN / BMS"); return; }
    } else otBmsHits = 0;
  } else otBmsHits = 0;

  // 1e. JK BMS chủ động ngắt MOS sạc (ChgMOS = OFF liên tục 8 giây)
  if (jkFresh && !jkChgMos && sessionDuration >= 15) {
    if (chgMosOffMs == 0) chgMosOffMs = now;
    else if (now - chgMosOffMs >= 8000UL) {
      chgMosOffMs = 0;
      bool nearFull = (jkSoc >= min(targetSoc, 95));
      stopCharging(nearFull, nearFull ? "BMS NGAT MOS (PIN DAY)" : "BMS DONG MOS SAC");
      return;
    }
  } else chgMosOffMs = 0;

  // 1f. Giới hạn thời gian sạc tối đa
  uint32_t limitSec = (maxChargeHours > 0 ? (uint32_t)maxChargeHours : 14UL) * 3600UL;
  if (sessionDuration >= limitSec) {
    stopCharging(false, maxChargeHours > 0 ? "HET HEN GIO SAC" : "QUA GIO AN TOAN (14H)");
    return;
  }

  // ===== 2. NGẮT THEO MỨC SOC MỤC TIÊU (ví dụ 80% / 90%) =====
  if (targetSoc < 100 && jkFresh && sessionDuration >= 15) {
    if (jkSoc >= targetSoc) {
      if (socCutStartMs == 0) socCutStartMs = now;
      else if (now - socCutStartMs >= 10000UL) {
        stopCharging(true, "DAT SOC MUC TIEU");
        return;
      }
    } else socCutStartMs = 0;
  } else socCutStartMs = 0;

  // ===== 3. TỰ NGẮT KHI SẠC ĐẦY DÒNG CẮT HOẶC KHÔNG CÓ TẢI =====
  if (canOnline && actualCurrent < 0.2f && sessionAh < 0.03f && (!jkFresh || jkSoc < 95)) {
    if (noLoadStartMs == 0) noLoadStartMs = now;
    else if (now - noLoadStartMs >= 300000UL) { // 5 phút bật sạc nhưng chưa cắm giắc pin
      stopCharging(false, "CHUA CAM PIN / KHONG TAI");
      return;
    }
  } else noLoadStartMs = 0;

  if (autoCutoffEn && sessionDuration >= 30) {
    bool chargedEnough = (sessionAh >= 0.05f) || (jkFresh && jkSoc >= 95);
    bool byCan = (canOnline && chargedEnough && actualVoltage >= (setVoltage - 0.3f) && actualCurrent <= cutoffCurrent);
    bool byBms = (jkFresh && jkSoc >= 100 && fabs(jkPackI) <= cutoffCurrent);
    if (byCan || byBms) {
      if (lowCurrStartMs == 0) lowCurrStartMs = now;
      else if (now - lowCurrStartMs >= 30000UL) stopCharging(true, "SAC DAY - TU NGAT");
    } else {
      lowCurrStartMs = 0;
    }
  }
}

// ================= GIAO DIỆN 5 TAB MÀN HÌNH 2.8" (KHÔNG NHẤP NHÁY) =================
void setScreenPower(bool on) {
  screenAsleep = !on;
  digitalWrite(TFT_BL_PIN, on ? HIGH : LOW);
  if (on) lastActivityMs = millis();
}

void drawCrosshair(int cx, int cy, uint16_t color) {
  tft.drawFastHLine(cx - 12, cy, 25, color);
  tft.drawFastVLine(cx, cy - 12, 25, color);
  tft.drawCircle(cx, cy, 6, color);
}

bool waitRawTouch(int &rawX, int &rawY, uint32_t timeoutMs = 15000) {
  while (ts.touched()) delay(20);
  delay(150);
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    pumpCanRx();
    if (ts.tirqTouched() && ts.touched()) {
      long sx = 0, sy = 0;
      int n = 0;
      for (int i = 0; i < 6; i++) {
        if (ts.touched()) {
          TS_Point p = ts.getPoint();
          sx += p.x; sy += p.y; n++;
        }
        delay(15);
      }
      if (n > 0) {
        rawX = sx / n;
        rawY = sy / n;
        while (ts.touched()) delay(20);
        return true;
      }
    }
    delay(15);
  }
  return false;
}

void renderCurrentTab();

void runTouchCalibration() {
  setScreenPower(true);
  tft.fillScreen(TFT_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  tft.drawString("CAN CHINH CAM UNG (1/2)", 160, 105, 2);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawString("Cham vao dau + goc TREN-TRAI", 160, 130, 1);
  drawCrosshair(20, 20, TFT_RED);

  int rx1 = 0, ry1 = 0, rx2 = 0, ry2 = 0;
  if (!waitRawTouch(rx1, ry1)) { renderCurrentTab(); return; }

  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  tft.drawString("CAN CHINH CAM UNG (2/2)", 160, 105, 2);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawString("Cham vao dau + goc DUOI-PHAI", 160, 130, 1);
  drawCrosshair(300, 220, TFT_GREEN);

  if (!waitRawTouch(rx2, ry2)) { renderCurrentTab(); return; }

  float dx = (float)(rx2 - rx1) / 280.0f;
  float dy = (float)(ry2 - ry1) / 200.0f;
  if (fabs(dx) > 1.0f && fabs(dy) > 1.0f) {
    touchX1 = (int)(rx1 - 20.0f * dx);
    touchX2 = (int)(rx2 + 20.0f * dx);
    touchY1 = (int)(ry1 - 20.0f * dy);
    touchY2 = (int)(ry2 + 20.0f * dy);
    saveSettings();
    tft.fillScreen(TFT_BLACK);
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    tft.drawString("DA LUU CAN CHINH!", 160, 120, 2);
    delay(700);
  }
  lastActivityMs = millis();
  renderCurrentTab();
}

void drawBtn(int x, int y, int w, int h, uint16_t bg, const char* txt, uint8_t f = 2) {
  tft.fillRoundRect(x, y, w, h, 5, bg);
  tft.drawRoundRect(x, y, w, h, 5, TFT_WHITE);
  tft.setTextColor(TFT_WHITE, bg);
  tft.setTextDatum(MC_DATUM);
  tft.drawString(txt, x + w / 2, y + h / 2, f);
}

void drawHeaderAndTabs() {
  if (credUntilMs > millis()) return;
  tft.fillRect(0, 0, 320, 24, TFT_NAVY);
  // Dòng 1: Thông tin cửa hàng
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TFT_YELLOW, TFT_NAVY);
  tft.drawString(SHOP_INFO, 160, 6, 1);
  // Dòng 2: IP & trạng thái kết nối
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(TFT_WHITE, TFT_NAVY);
  String ipStr = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  tft.drawString((apMode ? "AP:" : "IP:") + ipStr, 4, 17, 1);

  char st[36];
  snprintf(st, sizeof(st), "4G:%s JK:%s %s:%s",
           mqttOnline ? "OK" : "--",
           jkConnected ? "OK" : (jkAutoConnectPaused ? "OFF" : "--"),
           canBaudLabels[canBaudIdx], canOnline ? "OK" : "--");
  tft.setTextDatum(MR_DATUM);
  tft.setTextColor((canOnline || jkConnected) ? TFT_GREEN : TFT_YELLOW, TFT_NAVY);
  tft.drawString(st, 316, 17, 1);

  drawBtn(2,   210, 61, 28, currentTab == TAB_MAIN     ? TFT_BLUE : 0x2104, "SAC",  2);
  drawBtn(66,  210, 61, 28, currentTab == TAB_BMS      ? TFT_BLUE : 0x2104, "BMS",  2);
  drawBtn(130, 210, 61, 28, currentTab == TAB_SETTINGS ? TFT_BLUE : 0x2104, "CAI",  2);
  drawBtn(194, 210, 61, 28, currentTab == TAB_HISTORY  ? TFT_BLUE : 0x2104, "CHU",  2);
  drawBtn(258, 210, 60, 28, currentTab == TAB_CAN      ? TFT_BLUE : 0x2104, "CAN",  2);
}

void drawMainDynamic() {
  char buf[56];
  tft.setTextDatum(MC_DATUM);
  tft.setTextPadding(72);

  tft.setTextColor(canOnline ? TFT_GREEN : TFT_DARKGREY, 0x18E3);
  snprintf(buf, sizeof(buf), "%.1fV", actualVoltage); tft.drawString(buf, 43,  53, 2);
  snprintf(buf, sizeof(buf), "%.1fA", actualCurrent); tft.drawString(buf, 121, 53, 2);
  tft.setTextColor(TFT_ORANGE, 0x18E3);
  snprintf(buf, sizeof(buf), "%.0fW", actualPower);   tft.drawString(buf, 199, 53, 2);
  tft.setTextColor(actualTemp >= 62 ? TFT_RED : TFT_WHITE, 0x18E3);
  snprintf(buf, sizeof(buf), "%.1fC", actualTemp);    tft.drawString(buf, 277, 53, 2);

  tft.setTextDatum(ML_DATUM);
  tft.setTextPadding(310);
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  if (jkConnected) {
    int eta = computeEtaMinutes();
    if (eta > 0) {
      snprintf(buf, sizeof(buf), "Pin:%d%%->%d%% (~%dp) | dV:%.0fmV | %.0fWh",
               jkSoc, targetSoc, eta, jkDeltaMv, sessionWh);
    } else {
      snprintf(buf, sizeof(buf), "Pin:%d%% (%.1fV dV:%.0fmV) | %.0fWh | Q:%d%%",
               jkSoc, jkPackV, jkDeltaMv, sessionWh, fanCurrentPct);
    }
  } else {
    snprintf(buf, sizeof(buf), "Nap:%.2fAh/%.0fWh  TG:%02lu:%02lu  Quat:%d%%",
             sessionAh, sessionWh, (unsigned long)(sessionDuration / 60),
             (unsigned long)(sessionDuration % 60), fanCurrentPct);
  }
  tft.drawString(buf, 6, 79, 1);

  if (mainUiDirty) {
    mainUiDirty = false;
    tft.setTextDatum(MC_DATUM);
    tft.setTextPadding(90);
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    snprintf(buf, sizeof(buf), "%.1fV", setVoltage);
    tft.drawString(buf, 110, 109, 4);

    tft.setTextColor(TFT_CYAN, TFT_BLACK);
    snprintf(buf, sizeof(buf), "%.1fA", setCurrent);
    tft.drawString(buf, 110, 149, 4);
    tft.setTextPadding(0);

    if (isCharging) drawBtn(218, 92, 96, 74, TFT_RED, "DUNG SAC", 2);
    else if (chargeCompleted) drawBtn(218, 92, 96, 74, TFT_DARKGREEN, "DA DAY!", 2);
    else drawBtn(218, 92, 96, 74, TFT_DARKGREEN, "BAT SAC", 2);
  }

  tft.setTextDatum(MC_DATUM);
  tft.setTextPadding(310);
  if (chargeCompleted) {
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    snprintf(buf, sizeof(buf), "HOAN TAT: %s", lastStopReason.c_str());
    tft.drawString(buf, 160, 187, 1);
  } else if (isCharging) {
    if (thermalDerating) {
      tft.setTextColor(TFT_ORANGE, TFT_BLACK);
      snprintf(buf, sizeof(buf), "GIAM DONG BAO VE NHIET -> %.1fA", activeCmdCurrent);
    } else {
      tft.setTextColor(TFT_YELLOW, TFT_BLACK);
      snprintf(buf, sizeof(buf), "DANG SAC (SOC:%d%% | Cat:%s %.1fA)",
               targetSoc, autoCutoffEn ? "ON" : "OFF", cutoffCurrent);
    }
    tft.drawString(buf, 160, 187, 1);
  } else if (lastStopReason.length() > 0) {
    tft.setTextColor(TFT_ORANGE, TFT_BLACK);
    tft.drawString("DUNG: " + lastStopReason, 160, 187, 1);
  } else {
    tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    tft.drawString("SAN SANG (Cham thanh tren cung xem Ma 4G)", 160, 187, 1);
  }
  tft.setTextPadding(0);
}

void drawBmsDynamic() {
  char buf[56];
  tft.fillRect(4, 58, 312, 148, TFT_BLACK);

  if (!jkConnected) {
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    if (bleConnectingNow || bleScanRunning) {
      tft.drawString("Dang quet / ket noi Bluetooth...", 160, 108, 2);
    } else if (jkAutoConnectPaused) {
      tft.drawString("Da tam ngat BLE (nhuong App ĐT)", 160, 108, 2);
    } else {
      tft.drawString("Chua ket noi JK BMS qua Bluetooth", 160, 108, 2);
    }
    tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    tft.drawString(jkLastErr.length() > 0 ? jkLastErr : "Bam 'QUET BLE' hoac chon pin da luu", 160, 136, 1);
    return;
  }

  tft.fillRoundRect(4, 58, 312, 42, 5, 0x18E3);
  tft.setTextDatum(ML_DATUM);
  uint16_t socCol = (jkSoc >= 50) ? TFT_GREEN : (jkSoc >= 20 ? TFT_YELLOW : TFT_RED);
  tft.setTextColor(socCol, 0x18E3);
  snprintf(buf, sizeof(buf), "%d%%", jkSoc);
  tft.drawString(buf, 8, 79, 4);

  tft.setTextColor(TFT_WHITE, 0x18E3);
  snprintf(buf, sizeof(buf), "%.2fV  %.1fA  dV:%.0fmV", jkPackV, jkPackI, jkDeltaMv);
  tft.drawString(buf, 84, 69, 2);

  tft.setTextColor(TFT_CYAN, 0x18E3);
  snprintf(buf, sizeof(buf), "MOS:%.0fC T:%.0f/%.0fC %s%s",
           jkMosTemp, jkTemp1, jkTemp2, jkChgMos ? "C+" : "C-", jkDisMos ? "D+" : "D-");
  tft.drawString(buf, 84, 89, 1);

  int showCells = min((int)jkCellCount, 32);
  int rowStep   = (showCells <= 16) ? 22 : ((showCells <= 24) ? 15 : 12);
  int startY    = (showCells <= 16) ? 110 : 107;
  for (int i = 0; i < showCells; i++) {
    int col = i % 4;
    int row = i / 4;
    int x = 6 + col * 78;
    int y = startY + row * rowStep;

    uint16_t cCol = TFT_WHITE;
    if (jkDeltaMv >= 2.0f) {
      if ((i + 1) == jkMaxPos) cCol = TFT_RED;
      else if ((i + 1) == jkMinPos) cCol = TFT_CYAN;
    }

    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(cCol, TFT_BLACK);
    snprintf(buf, sizeof(buf), "%02d:%.3f", jkCellNum[i], jkCells[i]);
    tft.drawString(buf, x, y, 1);
  }
  jkDataDirty = false;
}

void drawBmsTab() {
  tft.fillRect(0, 24, 320, 184, TFT_BLACK);
  drawBtn(4,   28, 78,  26, TFT_BLUE,   "QUET BLE", 1);
  char swLbl[24];
  if (savedBmsCount > 0 && activeBmsIdx >= 0 && activeBmsIdx < savedBmsCount) {
    snprintf(swLbl, sizeof(swLbl), "PIN %d/%d", activeBmsIdx + 1, savedBmsCount);
  } else {
    snprintf(swLbl, sizeof(swLbl), "DOI PIN(%d)", savedBmsCount);
  }
  drawBtn(86,  28, 86,  26, jkConnected ? TFT_DARKGREEN : 0x79E0, swLbl, 1);
  drawBtn(176, 28, 68,  26, jkAutoConnectPaused ? TFT_DARKGREY : TFT_RED, jkAutoConnectPaused ? "MO BLE" : "NHA BLE", 1);
  drawBtn(248, 28, 68,  26, TFT_PURPLE, jk32sMode ? "32S" : "24S", 1);
  drawBmsDynamic();
}

void drawSettingsTab() {
  tft.fillRect(0, 24, 320, 184, TFT_BLACK);
  char buf[36];

  // Hàng 1 (y=26..50): Preset nhanh (tự áp dụng giới hạn áp cell tương ứng)
  drawBtn(6,   26, 100, 24, 0x03EF, "13S 54.6V", 1);
  drawBtn(110, 26, 100, 24, 0x03EF, "14S 58.5V", 1);
  drawBtn(214, 26, 100, 24, 0x03EF, "16S LFP",   1);

  // Hàng 2 (y=53..77): Dòng cắt đầy
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  snprintf(buf, sizeof(buf), "Cat day: %.1fA", cutoffCurrent);
  tft.drawString(buf, 8, 65, 2);
  drawBtn(168, 53, 42, 24, TFT_DARKGREY, "-", 2);
  drawBtn(214, 53, 42, 24, TFT_DARKGREY, "+", 2);
  drawBtn(260, 53, 54, 24, autoCutoffEn ? TFT_DARKGREEN : TFT_RED, autoCutoffEn ? "ON" : "OFF", 1);

  // Hàng 3 (y=80..104): SOC mục tiêu & Hẹn giờ tối đa
  tft.setTextColor(TFT_GREEN, TFT_BLACK);
  snprintf(buf, sizeof(buf), "SOC dung: %d%%", targetSoc);
  tft.drawString(buf, 8, 92, 2);
  drawBtn(168, 80, 42, 24, TFT_DARKGREY, "-", 2);
  drawBtn(214, 80, 42, 24, TFT_DARKGREY, "+", 2);
  char tmrLbl[12];
  if (maxChargeHours == 0) snprintf(tmrLbl, sizeof(tmrLbl), "14h");
  else snprintf(tmrLbl, sizeof(tmrLbl), "%dh", maxChargeHours);
  drawBtn(260, 80, 54, 24, 0x03EF, tmrLbl, 1);

  // Hàng 4 (y=107..131): Tốc độ quạt
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  snprintf(buf, sizeof(buf), "Quat:%s %d%%", fanAutoMode ? "AUTO" : "TAY", fanCurrentPct);
  tft.drawString(buf, 8, 119, 2);
  drawBtn(168, 107, 42, 24, TFT_DARKGREY, "-", 2);
  drawBtn(214, 107, 42, 24, TFT_DARKGREY, "+", 2);
  drawBtn(260, 107, 54, 24, fanAutoMode ? TFT_BLUE : TFT_DARKGREY, fanAutoMode ? "AUTO" : "MAN", 1);

  // Hàng 5 (y=134..158): CAN Baud | Nghỉ màn | Cell Max
  char canBtn[16], slpBtn[16], clBtn[18];
  snprintf(canBtn, sizeof(canBtn), "CAN:%s", canBaudLabels[canBaudIdx]);
  snprintf(slpBtn, sizeof(slpBtn), "NGHI:%s", sleepLabels[sleepPresetIdx]);
  snprintf(clBtn,  sizeof(clBtn),  "CELL:%.2f", cellLimit);
  drawBtn(6,   134, 98,  24, TFT_PURPLE, canBtn, 1);
  drawBtn(108, 134, 98,  24, 0x79E0,     slpBtn, 1);
  drawBtn(210, 134, 104, 24, 0x8811,     clBtn,  1);

  // Hàng 6 (y=164..196): Cân cảm | Tắt màn | OTA | Lưu
  drawBtn(4,   164, 74, 32, TFT_BLUE,      "CAN CAM", 1);
  drawBtn(82,  164, 74, 32, TFT_RED,       "TAT MAN", 1);
  drawBtn(160, 164, 74, 32, TFT_ORANGE,    "OTA",     2);
  drawBtn(238, 164, 78, 32, TFT_DARKGREEN, "LUU",     2);
}

void drawHistoryTab() {
  tft.fillRect(0, 24, 320, 184, TFT_BLACK);
  char buf[56];
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  snprintf(buf, sizeof(buf), "Tong: %lu chu ky | %.2f kWh", (unsigned long)totalCycles, totalKwh);
  tft.drawString(buf, 8, 36, 2);
  tft.drawFastHLine(6, 50, 308, TFT_DARKGREY);

  if (historyCount == 0) {
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString("Chua co lich su chu ky sac", 160, 112, 2);
  } else {
    int showN = min(historyCount, 6);
    for (int i = 0; i < showN; i++) {
      int y = 60 + i * 18;
      snprintf(buf, sizeof(buf), "#%lu: %.1fAh %.0fWh %lup [%s]",
               (unsigned long)history[i].cycleNo, history[i].ah, history[i].wh,
               (unsigned long)(history[i].durationSec / 60),
               historyNote[i].substring(0, 12).c_str());
      tft.setTextColor(history[i].fullCutoff ? TFT_GREEN : TFT_LIGHTGREY, TFT_BLACK);
      tft.drawString(buf, 8, y, 1);
    }
  }
  drawBtn(210, 174, 102, 28, TFT_RED, "XOA LICH SU", 1);
}

void drawCanLogList() {
  tft.fillRect(4, 62, 312, 142, TFT_BLACK);
  if (canLogCount == 0) {
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    char info[56];
    snprintf(info, sizeof(info), "Cho CAN... (TXErr:%lu RXErr:%lu Rec:%lu)",
             (unsigned long)canTxErr, (unsigned long)canRxErr, (unsigned long)canBusOffCount);
    tft.drawString(info, 160, 128, 1);
    return;
  }
  tft.setTextDatum(ML_DATUM);
  char line[56];
  for (int i = 0; i < canLogCount; i++) {
    int y = 72 + i * 19;
    int pos = snprintf(line, sizeof(line), "%08lX:", (unsigned long)canLogs[i].id);
    for (int b = 0; b < canLogs[i].dlc; b++) pos += snprintf(line + pos, sizeof(line) - pos, " %02X", canLogs[i].data[b]);
    tft.setTextColor(i == 0 ? TFT_GREEN : TFT_LIGHTGREY, TFT_BLACK);
    tft.drawString(line, 6, y, 1);
  }
  canLogDirty = false;
}

void drawCanTab() {
  tft.fillRect(0, 24, 320, 184, TFT_BLACK);
  char bLbl[18];
  snprintf(bLbl, sizeof(bLbl), "BAUD: %s", canBaudLabels[canBaudIdx]);
  drawBtn(6,   28, 106, 28, TFT_PURPLE, bLbl, 1);
  drawBtn(118, 28, 96,  28, canLogPaused ? TFT_DARKGREEN : TFT_ORANGE, canLogPaused ? "TIEP TUC" : "TAM DUNG", 1);
  drawBtn(220, 28, 94,  28, TFT_RED, "XOA LOG", 1);
  tft.drawFastHLine(4, 60, 312, TFT_DARKGREY);
  drawCanLogList();
}

void renderCurrentTab() {
  mainUiDirty = true;
  drawHeaderAndTabs();
  if (currentTab == TAB_MAIN) {
    tft.fillRect(0, 24, 320, 184, TFT_BLACK);
    tft.fillRoundRect(4, 28, 312, 38, 5, 0x18E3);
    tft.setTextColor(TFT_LIGHTGREY, 0x18E3);
    tft.setTextDatum(MC_DATUM);
    tft.drawString("AP THUC",   43,  35, 1);
    tft.drawString("DONG THUC", 121, 35, 1);
    tft.drawString("CONG SUAT", 199, 35, 1);
    tft.drawString("NHIET DO",  277, 35, 1);
    drawBtn(8,   92, 50, 34, TFT_DARKGREY, "-0.5", 2);
    drawBtn(162, 92, 50, 34, TFT_DARKGREY, "+0.5", 2);
    drawBtn(8,   132, 50, 34, TFT_DARKGREY, "-1A", 2);
    drawBtn(162, 132, 50, 34, TFT_DARKGREY, "+1A", 2);
    drawMainDynamic();
  } else if (currentTab == TAB_BMS) {
    drawBmsTab();
  } else if (currentTab == TAB_SETTINGS) {
    drawSettingsTab();
  } else if (currentTab == TAB_HISTORY) {
    drawHistoryTab();
  } else {
    drawCanTab();
  }
}

// ================= CẢM ỨNG =================
void showCredentialsOverlay() {
  tft.fillRect(0, 0, 320, 24, 0x000F);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(TFT_YELLOW, 0x000F);
  tft.drawString("4G Key: " + mqttKey, 4, 7, 1);
  tft.setTextColor(TFT_CYAN, 0x000F);
  tft.drawString("Ma ky:  " + mqttSecret, 4, 17, 1);
  credUntilMs = millis() + 10000UL;
}

void handleTouch() {
  if (!ts.tirqTouched() || !ts.touched()) return;
  if (millis() - lastTouchTime < 220) return;
  lastTouchTime  = millis();
  lastActivityMs = millis();

  if (screenAsleep) {
    setScreenPower(true);
    renderCurrentTab();
    return;
  }

  TS_Point p = ts.getPoint();
  int x = constrain(map(p.x, touchX1, touchX2, 0, 320), 0, 319);
  int y = constrain(map(p.y, touchY1, touchY2, 0, 240), 0, 239);

  // Chạm thanh trên cùng để xem nhanh Mã thiết bị & Khóa ký 4G MQTT
  if (y < 24) {
    showCredentialsOverlay();
    return;
  }

  if (y >= 206) {
    ScreenTab nextTab = currentTab;
    if (x < 64) nextTab = TAB_MAIN;
    else if (x < 128) nextTab = TAB_BMS;
    else if (x < 192) nextTab = TAB_SETTINGS;
    else if (x < 256) nextTab = TAB_HISTORY;
    else nextTab = TAB_CAN;
    if (nextTab != currentTab) { currentTab = nextTab; renderCurrentTab(); }
    return;
  }

  if (currentTab == TAB_MAIN) {
    if (x >= 8 && x <= 58 && y >= 92 && y <= 126)        { setVoltage = max(42.0f, setVoltage - 0.5f); mainUiDirty = true; }
    else if (x >= 162 && x <= 212 && y >= 92 && y <= 126){ setVoltage = min(58.5f, setVoltage + 0.5f); mainUiDirty = true; }
    else if (x >= 8 && x <= 58 && y >= 132 && y <= 166)  { setCurrent = max(5.0f,  setCurrent - 1.0f); mainUiDirty = true; }
    else if (x >= 162 && x <= 212 && y >= 132 && y <= 166){setCurrent = min(75.0f, setCurrent + 1.0f); mainUiDirty = true; }
    else if (x >= 218 && x <= 314 && y >= 92 && y <= 166) {
      if (isCharging) stopCharging(false, "DUNG TREN MAN HINH");
      else startCharging();
    }
    if (isCharging) sendZteVoltageCurrent(setVoltage, computeEffectiveCurrent(), false);
    drawMainDynamic();
  }
  else if (currentTab == TAB_BMS) {
    if (y >= 28 && y <= 54) {
      if (x <= 82) {
        drawBtn(4, 28, 78, 26, TFT_ORANGE, "QUET...", 1);
        jkAutoConnectPaused = false;
        jkNeedScan = true;
      } else if (x <= 172) {
        if (savedBmsCount > 0) {
          int nextIdx = (activeBmsIdx + 1) % savedBmsCount;
          drawBtn(86, 28, 86, 26, TFT_ORANGE, "DANG NOI", 1);
          jkAutoConnectPaused = false;
          reqSwitchBms = nextIdx;
        }
      } else if (x <= 244) {
        if (jkAutoConnectPaused) {
          jkAutoConnectPaused = false;
          jkLastErr = "Dang ket noi lai BLE...";
          if (jkMac.length() >= 11) {
            reqConnectMac  = jkMac;
            reqConnectType = jkAddrType;
            reqConnectName = jkName;
            reqConnectBle  = true;
          }
        } else {
          disconnectJkBms(true);
        }
        drawHeaderAndTabs();
        drawBmsTab();
      } else {
        jk32sMode = !jk32sMode;
        if (activeBmsIdx >= 0 && activeBmsIdx < savedBmsCount) {
          savedBms[activeBmsIdx].is32s = jk32sMode;
          persistSavedBms();
        }
        saveSettings();
        drawBmsTab();
      }
    }
  }
  else if (currentTab == TAB_SETTINGS) {
    if (y >= 26 && y <= 50) {
      if (x <= 106)      { setVoltage = 54.6f; setCurrent = 15.0f; cellLimit = 4.25f; }
      else if (x <= 210) { setVoltage = 58.5f; setCurrent = 15.0f; cellLimit = 4.25f; }
      else               { setVoltage = 58.4f; setCurrent = 20.0f; cellLimit = 3.68f; }
      saveSettings();
      currentTab = TAB_MAIN;
      renderCurrentTab();
      return;
    }
    if (y >= 53 && y <= 77) {
      if (x >= 168 && x <= 210)      cutoffCurrent = max(0.5f, cutoffCurrent - 0.5f);
      else if (x >= 214 && x <= 256) cutoffCurrent = min(15.0f, cutoffCurrent + 0.5f);
      else if (x >= 260)             autoCutoffEn = !autoCutoffEn;
      drawSettingsTab();
    } else if (y >= 80 && y <= 104) {
      if (x >= 168 && x <= 210)      targetSoc = max(50, targetSoc - 5);
      else if (x >= 214 && x <= 256) targetSoc = min(100, targetSoc + 5);
      else if (x >= 260) {
        const int hSteps[5] = { 0, 3, 5, 8, 12 };
        int nxt = 0;
        for (int i = 0; i < 5; i++) if (maxChargeHours == hSteps[i]) { nxt = hSteps[(i + 1) % 5]; break; }
        maxChargeHours = nxt;
      }
      drawSettingsTab();
    } else if (y >= 107 && y <= 131) {
      if (x >= 168 && x <= 210)      { fanAutoMode = false; fanManualPct = max(0, fanManualPct - 10); }
      else if (x >= 214 && x <= 256) { fanAutoMode = false; fanManualPct = min(100, fanManualPct + 10); }
      else if (x >= 260)             fanAutoMode = !fanAutoMode;
      updateFanSpeed();
      drawSettingsTab();
    } else if (y >= 134 && y <= 158) {
      if (x <= 104) {
        initCAN((canBaudIdx + 1) % 3);
        saveSettings();
        drawHeaderAndTabs();
        drawSettingsTab();
      } else if (x <= 206) {
        sleepPresetIdx = (sleepPresetIdx + 1) % 5;
        saveSettings();
        drawSettingsTab();
      } else {
        const float clPresets[4] = { 3.65f, 3.70f, 4.20f, 4.25f };
        int ni = 3;
        for (int i = 0; i < 4; i++) if (fabs(cellLimit - clPresets[i]) < 0.03f) { ni = (i + 1) % 4; break; }
        cellLimit = clPresets[ni];
        saveSettings();
        drawSettingsTab();
      }
    } else if (y >= 164 && y <= 196) {
      if (x < 80) {
        runTouchCalibration();
      } else if (x < 158) {
        setScreenPower(false);
      } else if (x < 236) {
        if (WiFi.status() != WL_CONNECTED) {
          drawBtn(160, 164, 74, 32, TFT_RED, "NO WIFI", 1);
          delay(1000);
          drawSettingsTab();
        } else {
          drawBtn(160, 164, 74, 32, TFT_BLUE, "OTA...", 1);
          otaUrl = String(DEFAULT_OTA_URL);
          otaPending = true;
        }
      } else {
        saveSettings();
        drawBtn(238, 164, 78, 32, TFT_BLUE, "OK!", 2);
        delay(250);
        drawSettingsTab();
      }
    }
  }
  else if (currentTab == TAB_HISTORY) {
    if (x >= 210 && y >= 174 && y <= 202) { clearHistory(); drawHistoryTab(); }
  }
  else if (currentTab == TAB_CAN) {
    if (y >= 28 && y <= 56) {
      if (x <= 112) { initCAN((canBaudIdx + 1) % 3); saveSettings(); canLogCount = 0; drawHeaderAndTabs(); drawCanTab(); }
      else if (x <= 214) { canLogPaused = !canLogPaused; drawCanTab(); }
      else { canLogCount = 0; drawCanLogList(); }
    }
  }
}

// ================= WEB UI NỘI BỘ (LAN / AP) =================
const char WEB_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>ZXD4000 + JK BMS Smart Charger v3.0</title>
<style>
  *{box-sizing:border-box}
  body{font-family:system-ui,-apple-system,sans-serif;background:#0f172a;color:#f8fafc;margin:0;padding:12px;max-width:560px;margin-inline:auto}
  .card{background:#1e293b;border:1px solid #334155;border-radius:14px;padding:14px;margin-bottom:12px;box-shadow:0 6px 18px rgba(0,0,0,.25)}
  .grid{display:grid;grid-template-columns:1fr 1fr;gap:10px}
  .cells{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-top:8px;font-size:12px}
  .cell{background:#0f172a;border:1px solid #1e293b;padding:6px 4px;border-radius:7px;text-align:center}
  .val{font-size:21px;font-weight:700;color:#34d399}
  .lbl{font-size:12px;color:#94a3b8}
  button{padding:10px 12px;border:none;border-radius:9px;font-weight:600;cursor:pointer;color:#fff;background:#2563eb;transition:opacity .15s}
  button:active{opacity:.8}
  .btn-on{background:linear-gradient(135deg,#10b981,#059669);width:100%;font-size:16px;padding:13px}
  .btn-off{background:linear-gradient(135deg,#ef4444,#dc2626);width:100%;font-size:16px;padding:13px}
  input,select{width:100%;padding:8px 10px;border-radius:8px;border:1px solid #334155;background:#0f172a;color:#fff}
  .row{display:flex;gap:8px;align-items:center;margin-top:8px}
  .badge{font-size:11px;padding:3px 9px;border-radius:999px;background:#334155;font-weight:600}
  pre{background:#090d16;padding:10px;border-radius:8px;font-size:11px;color:#86efac;overflow-x:auto;margin:6px 0 0;min-height:64px}
  .alert{background:#451a03;border:1px solid #f59e0b;color:#fde68a;padding:8px 10px;border-radius:8px;font-size:12px;margin-top:8px;display:none}
</style>
</head>
<body>
  <div style="text-align:center;background:linear-gradient(90deg,#f59e0b,#ef4444);color:#fff;font-weight:700;font-size:16px;padding:9px;border-radius:10px;margin-bottom:10px">🛵 Bình Ebike Huế : <a href="tel:0869924488" style="color:#fff">0869924488</a></div>
  <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:10px">
    <div>
      <h3 style="margin:0;color:#38bdf8">⚡ ZXD4000 + JK BMS <small id="topVer" style="color:#94a3b8;font-size:12px">v3.0</small></h3>
      <div class="lbl" id="netInfo">Đang tải trạng thái...</div>
    </div>
    <span id="can" class="badge">CAN --</span>
  </div>

  <div class="card grid">
    <div><div class="lbl">NGUỒN ZXD4000</div><div class="val" id="v">0.0V · 0.0A</div></div>
    <div><div class="lbl">CÔNG SUẤT / NHIỆT</div><div class="val" style="color:#fbbf24" id="w">0W · 0°C</div></div>
    <div><div class="lbl">PHIÊN NÀY</div><div id="e" style="font-weight:600">0.00 Ah / 0 Wh</div></div>
    <div><div class="lbl">TỔNG TÍCH LŨY</div><div id="c" style="font-weight:600">0 chu kỳ</div></div>
  </div>

  <div class="card">
    <button id="pwrBtn" class="btn-on" onclick="toggleCharge()">⚡ BẬT SẠC</button>
    <div id="st" style="text-align:center;margin-top:7px;font-size:13px;color:#fbbf24"></div>
    <div id="derateBox" class="alert"></div>
  </div>

  <div class="card">
    <div style="display:flex;justify-content:space-between;align-items:center;gap:6px;flex-wrap:wrap">
      <strong>🔋 JK BMS (<span id="bmsSt">Chưa nối</span>)</strong>
      <div style="display:flex;gap:6px">
        <button id="btnBleOff" style="padding:6px 9px;font-size:12px;background:#475569" onclick="toggleBleHold()">Nhường App ĐT</button>
        <button id="btnScanBle" style="padding:6px 10px;font-size:12px" onclick="scanBms()">Quét BLE</button>
      </div>
    </div>
    <div id="savedBmsBox" style="margin-top:8px"></div>
    <div class="row">
      <input id="inBmsName" type="text" placeholder="Tên pin (vd: Pin Xe 1)" style="flex:1">
      <input id="inMac" type="text" placeholder="MAC (C8:47:8C:...)" style="flex:1.3">
      <button style="white-space:nowrap;background:#0284c7" onclick="connectManualMac()">Lưu &amp; Nối</button>
    </div>
    <div id="bleListBox" style="margin-top:8px"></div>
    <div class="grid" style="margin-top:8px">
      <div><div class="lbl">SOC / ÁP PIN / DÒNG</div><div class="val" style="color:#38bdf8;font-size:18px" id="bmsMain">--%</div></div>
      <div><div class="lbl">LỆCH ÁP / NHIỆT BMS</div><div class="val" style="color:#a78bfa;font-size:18px" id="bmsSub">-- mV</div></div>
    </div>
    <div class="lbl" id="bmsExtra" style="margin-top:4px"></div>
    <div class="cells" id="cellGrid"></div>
  </div>

  <div class="card">
    <strong>⚙️ Cài đặt sạc & Bảo vệ an toàn</strong>
    <div class="row">
      <div style="flex:1"><div class="lbl">Điện áp sạc (42–58.5V)</div><input id="inV" type="number" step="0.1" min="42" max="58.5" value="54.6"></div>
      <div style="flex:1"><div class="lbl">Dòng sạc (5–75A)</div><input id="inI" type="number" step="0.5" min="5" max="75" value="15"></div>
      <div style="flex:1"><div class="lbl">Tốc độ CAN</div><select id="inBaud"><option value="0">500 kbps</option><option value="1">125 kbps</option><option value="2">250 kbps</option></select></div>
    </div>
    <div class="row">
      <div style="flex:1"><div class="lbl">Mức SOC dừng (%)</div><input id="inSoc" type="number" step="5" min="50" max="100" value="100"></div>
      <div style="flex:1"><div class="lbl">Dòng cắt đầy (A)</div><input id="inCut" type="number" step="0.5" min="0.5" max="15" value="1.5"></div>
      <div style="flex:1"><div class="lbl">Hẹn giờ tối đa</div>
        <select id="inMaxH"><option value="0">Bảo vệ 14h</option><option value="2">2 giờ</option><option value="4">4 giờ</option><option value="6">6 giờ</option><option value="8">8 giờ</option><option value="10">10 giờ</option><option value="12">12 giờ</option></select>
      </div>
    </div>
    <div class="row">
      <div style="flex:1"><div class="lbl">Áp cell tối đa (V)</div><input id="inCl" type="number" step="0.01" min="3.40" max="4.35" value="4.25"></div>
      <div style="flex:1"><div class="lbl">Nhiệt pin tối đa (°C)</div><input id="inPtl" type="number" step="1" min="40" max="70" value="55"></div>
    </div>
    <div class="row">
      <div style="flex:1"><div class="lbl">Quạt tay: <b id="fLbl">50%</b></div><input id="inFan" type="range" min="0" max="100" value="50" oninput="fLbl.innerText=this.value+'%'"></div>
    </div>
    <div class="row">
      <label style="flex:1"><input type="checkbox" id="chkCut" checked style="width:auto"> Tự ngắt khi đầy</label>
      <label style="flex:1"><input type="checkbox" id="chkFan" checked style="width:auto"> Quạt tự động</label>
    </div>
    <div class="row">
      <div style="flex:1"><div class="lbl">Nghỉ màn hình</div><select id="inSlp"><option value="0">Luôn sáng</option><option value="1">30 giây</option><option value="2">1 phút</option><option value="3">2 phút</option><option value="4">5 phút</option></select></div>
      <div style="flex:1"><div class="lbl">Màn hình 2.8"</div><button style="width:100%;background:#6366f1" onclick="toggleScr()">BẬT / TẮT MÀN</button></div>
    </div>
    <div class="row"><button style="width:100%" onclick="applyCfg()">💾 ÁP DỤNG & LƯU FLASH</button></div>
    <div class="row">
      <button style="flex:1;background:#475569" onclick="preset(54.6,15,4.25)">13S Li-ion</button>
      <button style="flex:1;background:#475569" onclick="preset(58.5,15,4.25)">14S Li-ion</button>
      <button style="flex:1;background:#475569" onclick="preset(58.4,20,3.68)">16S LFP</button>
    </div>
    <div class="row">
      <button style="width:100%;background:#0f766e;font-size:12px" onclick="saveOfflineDef()">🛡️ Lưu V/A hiện tại làm mặc định Offline an toàn cho ZXD4000</button>
    </div>
  </div>

  <div class="card">
    <strong>🌐 Điều khiển 4G từ xa (Bảo mật chữ ký HMAC-SHA256)</strong>
    <div class="lbl" style="margin-top:4px">Mã thiết bị (Topic) & Khóa ký lệnh bí mật (không bao giờ phát lên MQTT công cộng):</div>
    <div class="row">
      <input id="inMkey" type="text" placeholder="Mã thiết bị">
      <button style="white-space:nowrap;background:#475569" onclick="regenMqtt()">Tạo mới</button>
    </div>
    <div class="row">
      <input id="inMsec" type="text" placeholder="Khóa bí mật ký lệnh (tối thiểu 6 ký tự)">
    </div>
    <div class="row">
      <button style="flex:1;background:#0284c7" onclick="saveMqtt()">Lưu Mã 4G</button>
      <button style="flex:1;background:#059669" onclick="openRemote4G()">📲 Mở trang 4G (Tự điền)</button>
    </div>
  </div>

  <div class="card">
    <div style="display:flex;justify-content:space-between;align-items:center">
      <strong>📊 Lịch sử chu kỳ sạc</strong>
      <button style="padding:5px 10px;font-size:12px;background:#475569" onclick="exportCsv()">Tải CSV</button>
    </div>
    <div id="hist" style="font-size:13px;margin-top:8px"></div>
  </div>

  <div class="card">
    <div class="lbl">Khung CAN ZXD4000 gần nhất</div>
    <pre id="canLog">Đang chờ tín hiệu CAN...</pre>
  </div>

  <div class="card">
    <strong>📶 Wi-Fi & Khóa bảo vệ Web LAN</strong>
    <div class="row"><input id="wSsid" type="text" placeholder="Tên Wi-Fi nhà"><input id="wPass" type="password" placeholder="Mật khẩu Wi-Fi"></div>
    <div class="row"><button style="width:100%;background:#059669" onclick="saveWifi()">LƯU WI-FI & KHỞI ĐỘNG LẠI</button></div>
    <div class="lbl" style="margin-top:10px">Mật khẩu khóa trang Web LAN (user: <b>admin</b>, để trống nếu muốn mở nhanh không hỏi mật khẩu):</div>
    <div class="row">
      <input id="inWebPw" type="password" placeholder="Mật khẩu Web LAN (tùy chọn)">
      <button style="white-space:nowrap;background:#475569" onclick="saveWebPw()">Lưu khóa</button>
    </div>
  </div>

  <div class="card">
    <div class="lbl">☁️ Cập nhật OTA — Bản <b id="fwVer">v3.0</b> · RAM trống: <b id="ramKb">--</b> KB · Phân vùng OTA: <b id="otaSt">--</b></div>
    <div class="row"><input id="otaIn" type="text" placeholder="Link firmware.bin"></div>
    <div class="row"><button style="width:100%;background:#d97706" onclick="startOta()">☁️ CẬP NHẬT ONLINE TỪ GITHUB</button></div>
    <div class="lbl" style="margin-top:10px">Hoặc nạp trực tiếp file <code>firmware.bin</code> từ máy:</div>
    <form method="POST" action="/api/upload_ota" enctype="multipart/form-data" class="row">
      <input type="file" name="update" accept=".bin" required>
      <button type="submit" style="white-space:nowrap;background:#7c3aed">Nạp .bin</button>
    </form>
  </div>

<script>
let charging = false, blePaused = false, firstLoad = true, histCache = [];
const REMOTE_BASE = 'https://vanbinh1810.github.io/-i-u-Khi-n-S-c-ZTE-4000-qua-esp32/remote.html';

function fmtDur(s){
  let h = Math.floor(s/3600), m = Math.floor((s%3600)/60), sec = s%60;
  return h > 0 ? `${h}h${String(m).padStart(2,'0')}p` : `${m}p${String(sec).padStart(2,'0')}s`;
}

async function poll(){
  try{
    let d = await (await fetch('/api/status')).json();
    topVer.innerText = d.ver;
    netInfo.innerText = (d.ap ? 'Chế độ phát AP: ' : 'Wi-Fi LAN: ') + d.ip + ' · 4G MQTT: ' + (d.mOk ? 'Online' : 'Offline');
    v.innerText = d.v.toFixed(1)+'V · '+d.i.toFixed(1)+'A';
    w.innerText = Math.round(d.w)+'W · '+d.t.toFixed(1)+'°C';
    e.innerText = d.ah.toFixed(2)+' Ah / '+Math.round(d.wh)+' Wh ('+fmtDur(d.dur)+')';
    c.innerText = d.cyc+' chu kỳ ('+d.kwh.toFixed(2)+' kWh)';
    can.innerText = (d.can ? '● CAN OK ' : '● MẤT CAN ') + d.baudLbl;
    can.style.background = d.can ? '#065f46' : '#7f1d1d';
    charging = d.chg;
    blePaused = d.bleOff;
    btnBleOff.innerText = blePaused ? 'Bật lại BLE' : 'Nhường App ĐT';
    btnBleOff.style.background = blePaused ? '#059669' : '#475569';
    pwrBtn.className = charging ? 'btn-off' : 'btn-on';
    pwrBtn.innerText = charging ? '🛑 DỪNG SẠC NGAY' : '⚡ BẬT SẠC';

    let etaTxt = (d.chg && d.eta > 0) ? ` · Dự kiến đầy ~${d.eta} phút` : '';
    st.innerText = d.full
      ? ('✅ HOÀN TẤT: ' + (d.why || 'ĐÃ ĐẦY & TỰ NGẮT'))
      : (charging ? ('Đang sạc (Lệnh: '+d.cmdI.toFixed(1)+'A · Mục tiêu '+d.socCut+'%)'+etaTxt)
                  : ('Đang chờ' + (d.why ? ' — ' + d.why : '')));

    if(d.chg && d.derate){
      derateBox.style.display = 'block';
      derateBox.innerText = `⚠️ Đang tự động giảm dòng xuống ${d.cmdI.toFixed(1)}A để bảo vệ nhiệt độ!`;
    } else {
      derateBox.style.display = 'none';
    }

    bmsSt.innerText = d.jk ? (`Đã nối · ${d.jk32s?'32S':'24S'}`) : (d.bleBusy ? 'Đang nối...' : (d.bleOff ? 'Tạm tắt BLE' : 'Chưa nối'));
    if(d.jk){
      bmsMain.innerText = d.soc+'% · '+d.bv.toFixed(2)+'V · '+d.bi.toFixed(1)+'A';
      bmsSub.innerText = Math.round(d.dv)+'mV · MOS '+d.bmt.toFixed(0)+'°C';
      bmsExtra.innerText = `Nhiệt pin: ${d.bt1.toFixed(1)}°C / ${d.bt2.toFixed(1)}°C · Còn lại: ${d.remAh.toFixed(1)}/${d.capAh.toFixed(0)}Ah · MOS Sạc:${d.cmos?'ON':'OFF'} Xả:${d.dmos?'ON':'OFF'}`;
      let minC = Math.min(...d.cells), maxC = Math.max(...d.cells), hi = (maxC - minC) >= 0.002, html='';
      d.cells.forEach((cv,idx)=>{
        let col = hi ? (cv===maxC ? '#f87171' : (cv===minC ? '#38bdf8' : '#f8fafc')) : '#f8fafc';
        html += `<div class="cell" style="color:${col}">C${idx+1}<br><b>${cv.toFixed(3)}V</b></div>`;
      });
      cellGrid.innerHTML = html;
    } else {
      bmsExtra.innerText = d.jkErr || '';
    }

    if(firstLoad){
      firstLoad = false;
      inV.value = d.setV; inI.value = d.setI; inCut.value = d.cutI;
      inSoc.value = d.socCut; inMaxH.value = d.maxH;
      inCl.value = d.cl.toFixed(2); inPtl.value = d.ptl.toFixed(0);
      inFan.value = d.fanMan; fLbl.innerText = d.fanMan+'%';
      chkCut.checked = d.autoCut; chkFan.checked = d.fanAuto;
      inBaud.value = d.baud; inSlp.value = d.slp;
      otaIn.value = d.otaUrl; fwVer.innerText = d.ver;
      inMkey.value = d.mKey; inMsec.value = d.mSec;
    }
    ramKb.innerText = d.ram;
    otaSt.innerText = d.otaOk ? 'Sẵn sàng' : 'Chưa có (Nạp USB 1 lần)';
    let txt = await (await fetch('/api/canlog')).text();
    if(txt.trim()) canLog.innerText = txt;
  }catch(err){}
}

async function toggleCharge(){ await fetch('/api/power?on='+(charging?0:1)); poll(); loadHist(); }
async function toggleScr(){ await fetch('/api/screen'); }
async function toggleBleHold(){
  await fetch('/api/bms_disconnect?resume='+(blePaused?1:0));
  setTimeout(()=>{ poll(); loadSavedBms(); }, 400);
}

async function scanBms(){
  btnScanBle.disabled = true;
  btnScanBle.innerText = 'Đang quét...';
  bleListBox.innerHTML = '<div class="lbl">Đang quét Bluetooth 5 giây...</div>';
  try{
    await fetch('/api/ble_scan');
    setTimeout(async () => {
      try{
        let r = await (await fetch('/api/ble_list')).json();
        if(!r.list || !r.list.length){
          bleListBox.innerHTML = '<div class="lbl" style="color:#f87171">Không tìm thấy BLE. Hãy tắt hẳn app JK trên điện thoại hoặc nhập MAC ở trên!</div>';
        } else {
          let h = '';
          r.list.forEach(d => {
            let tag = d.jk ? '<span style="color:#34d399;font-weight:bold">[JK BMS] </span>' : '';
            h += `<div style="display:flex;justify-content:space-between;align-items:center;background:#0f172a;padding:8px 10px;border-radius:8px;margin-top:6px;font-size:12px">
              <div>${tag}<b>${d.name}</b><br><span style="color:#9ca3af">${d.mac} · ${d.rssi} dBm</span></div>
              <button style="padding:6px 10px;font-size:12px;background:#10b981" onclick="connectBle('${d.mac}',${d.type},'${encodeURIComponent(d.name)}')">Kết nối</button>
            </div>`;
          });
          bleListBox.innerHTML = h;
        }
      }catch(e){ bleListBox.innerHTML = '<div class="lbl" style="color:#f87171">Lỗi tải danh sách BLE!</div>'; }
      btnScanBle.disabled = false;
      btnScanBle.innerText = 'Quét BLE';
    }, 5800);
  }catch(e){
    btnScanBle.disabled = false;
    btnScanBle.innerText = 'Quét BLE';
  }
}

function connectManualMac(){
  let m = inMac.value.trim().toUpperCase();
  let nm = inBmsName.value.trim() || ('Pin_' + m.slice(-5));
  if(m.length < 17) return alert('Nhập đúng định dạng MAC 17 ký tự, ví dụ: C8:47:8C:12:34:56');
  connectBle(m, 0, encodeURIComponent(nm));
}

async function waitBleResult(){
  for(let i=0;i<10;i++){
    await new Promise(r=>setTimeout(r,1000));
    let st = await (await fetch('/api/status')).json();
    if(st.jk){
      bleListBox.innerHTML = '<div class="lbl" style="color:#34d399">✅ Đã kết nối JK BMS thành công!</div>';
      loadSavedBms(); poll(); return;
    }
    if(!st.bleBusy && st.jkErr){
      bleListBox.innerHTML = '<div class="lbl" style="color:#f87171">' + st.jkErr + '</div>';
      loadSavedBms(); return;
    }
  }
}

async function loadSavedBms(){
  try{
    let r = await (await fetch('/api/bms_saved')).json();
    if(!r.items || !r.items.length){
      savedBmsBox.innerHTML = '<div class="lbl">Chưa lưu BMS nào — bấm Quét BLE hoặc nhập địa chỉ MAC.</div>';
      return;
    }
    let h = '<div class="lbl">Danh sách pin đã lưu:</div>';
    r.items.forEach((b, idx) => {
      let active = (idx === r.active && r.connected);
      h += `<div style="display:flex;justify-content:space-between;align-items:center;background:#0f172a;padding:7px 9px;border-radius:8px;margin-top:5px;font-size:12px;border:1px solid ${active?'#10b981':'#334155'}">
        <div><b>${b.name}</b> <span style="color:#94a3b8">(${b.is32s?'32S':'24S'})</span><br><span style="color:#9ca3af">${b.mac}</span></div>
        <div style="display:flex;gap:6px">
          <button style="padding:6px 10px;font-size:12px;background:${active?'#059669':'#2563eb'}" onclick="selectSavedBms(${idx})">${active?'Đang nối':'Kết nối'}</button>
          <button style="padding:6px 9px;font-size:12px;background:#dc2626" onclick="delSavedBms(${idx})">×</button>
        </div>
      </div>`;
    });
    savedBmsBox.innerHTML = h;
  }catch(e){}
}

async function selectSavedBms(idx){
  bleListBox.innerHTML = '<div class="lbl" style="color:#fbbf24">Đang kết nối sang BMS #' + (idx+1) + ' (không làm gián đoạn CAN)...</div>';
  await fetch('/api/bms_select?idx=' + idx);
  await waitBleResult();
}

async function delSavedBms(idx){
  if(!confirm('Xóa BMS này khỏi danh sách đã lưu?')) return;
  await fetch('/api/bms_del?idx=' + idx);
  loadSavedBms();
}

async function connectBle(mac, type, name){
  bleListBox.innerHTML = '<div class="lbl" style="color:#fbbf24">Đang kết nối tới ' + mac + '...</div>';
  await fetch(`/api/ble_connect?mac=${encodeURIComponent(mac)}&type=${type}&name=${name}`);
  await waitBleResult();
}

async function applyCfg(){
  let q = `v=${inV.value}&i=${inI.value}&cut=${inCut.value}&ac=${chkCut.checked?1:0}&fa=${chkFan.checked?1:0}&fp=${inFan.value}&b=${inBaud.value}&slp=${inSlp.value}&cl=${inCl.value}&soc=${inSoc.value}&mh=${inMaxH.value}&ptl=${inPtl.value}`;
  await fetch('/api/set?'+q);
  alert('Đã lưu cài đặt vào Flash!');
  poll();
}

function preset(vv,ii,cl){ inV.value=vv; inI.value=ii; if(cl) inCl.value=cl; applyCfg(); }

async function saveOfflineDef(){
  if(!confirm(`Ghi mức ${inV.value}V / ${inI.value}A vào EEPROM mặc định Offline của nguồn ZXD4000?`)) return;
  let r = await (await fetch(`/api/save_offline?v=${inV.value}&i=${inI.value}`)).text();
  alert(r === 'OK' ? 'Đã gửi khung lưu mặc định Offline (0x12780022) tới ZXD4000!' : r);
}

async function saveMqtt(){
  if(inMkey.value.trim().length < 6 || inMsec.value.trim().length < 6) return alert('Mã thiết bị >= 6 ký tự và Khóa bí mật >= 6 ký tự!');
  await fetch('/api/mqtt?k='+encodeURIComponent(inMkey.value.trim())+'&s='+encodeURIComponent(inMsec.value.trim()));
  alert('Đã lưu Mã thiết bị & Khóa bảo mật 4G!');
}

async function regenMqtt(){
  if(!confirm('Tạo ngẫu nhiên Mã thiết bị & Khóa ký 4G mới?')) return;
  let d = await (await fetch('/api/mqtt?regen=1')).json();
  inMkey.value = d.k; inMsec.value = d.s;
  alert('Đã tạo mã mới! Bấm "Mở trang 4G (Tự điền)" để lưu sang điện thoại.');
}

function openRemote4G(){
  let url = `${REMOTE_BASE}#key=${encodeURIComponent(inMkey.value.trim())}&sec=${encodeURIComponent(inMsec.value.trim())}`;
  window.open(url, '_blank');
}

async function saveWebPw(){
  await fetch('/api/webauth?pw='+encodeURIComponent(inWebPw.value));
  alert(inWebPw.value ? 'Đã bật khóa mật khẩu Web LAN (tài khoản: admin)!' : 'Đã tắt mật khẩu Web LAN!');
}

async function startOta(){
  if(!confirm('Tải firmware mới từ GitHub và tự khởi động lại?')) return;
  let r = await (await fetch('/api/ota?url='+encodeURIComponent(otaIn.value))).text();
  alert(r === 'OK' ? 'ESP32 đang tải & cập nhật (~30 giây). Vui lòng đợi mạch tự khởi động lại!' : r);
}

async function saveWifi(){
  if(!wSsid.value) return alert('Nhập tên Wi-Fi!');
  await fetch('/api/wifi?s='+encodeURIComponent(wSsid.value)+'&p='+encodeURIComponent(wPass.value));
  alert('Đã lưu Wi-Fi! ESP32 đang khởi động lại...');
}

async function loadHist(){
  try{
    let r = await (await fetch('/api/history')).json();
    histCache = r.items || [];
    if(!histCache.length){
      hist.innerHTML = `<span class="lbl">Chưa có chu kỳ sạc nào. Tổng tích lũy: ${r.total} chu kỳ / ${r.kwh} kWh</span>`;
      return;
    }
    hist.innerHTML = `<div class="lbl" style="margin-bottom:4px">Tổng ${r.total} chu kỳ · ${r.kwh} kWh</div>` + histCache.map(h =>
      `<div style="display:flex;justify-content:space-between;gap:6px;border-top:1px solid #334155;padding:5px 0;font-size:12px">
        <b>#${h.n}</b><span>${h.ah}Ah · ${h.wh}Wh</span><span>${h.min}p</span>
        <span style="color:${h.full?'#34d399':'#fbbf24'}">${h.note|| (h.full?'ĐẦY':'DỪNG')}</span>
      </div>`).join('');
  }catch(e){}
}

function exportCsv(){
  if(!histCache.length) return alert('Chưa có dữ liệu lịch sử!');
  let csv = 'Chu_ky,Ah,Wh,Phut,Trang_thai,Ghi_chu\n' + histCache.map(h => `${h.n},${h.ah},${h.wh},${h.min},${h.full?'DAY':'DUNG'},"${h.note||''}"`).join('\n');
  let a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([csv], {type:'text/csv;charset=utf-8'}));
  a.download = 'lich_su_sac_zxd4000.csv';
  a.click();
}

setInterval(poll, 1200); poll(); loadSavedBms(); loadHist(); setInterval(loadHist, 20000);
</script>
</body></html>
)rawliteral";

// ================= TẠO JSON TRẠNG THÁI (LAN & MQTT) =================
String buildStatusJson(bool forMqtt = false) {
  String cellsJson = "[";
  int n = min((int)jkCellCount, 32);
  for (int i = 0; i < n; i++) {
    if (i > 0) cellsJson += ",";
    cellsJson += String(jkCells[i], 3);
  }
  cellsJson += "]";

  String bmsNamesJson = "[";
  for (int i = 0; i < savedBmsCount; i++) {
    if (i > 0) bmsNamesJson += ",";
    bmsNamesJson += "\"" + jsonEsc(String(savedBms[i].name)) + "\"";
  }
  bmsNamesJson += "]";

  String ipStr = forMqtt ? "" : ((WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : WiFi.softAPIP().toString());
  String safeWhy = jsonEsc(lastStopReason);
  String safeErr = jsonEsc(jkLastErr);
  String safeKey = forMqtt ? "" : jsonEsc(mqttKey);
  String safeSec = forMqtt ? "" : jsonEsc(mqttSecret);
  const char* otaU = forMqtt ? "" : DEFAULT_OTA_URL;

  char head[1280];
  snprintf(head, sizeof(head),
    "{\"v\":%.1f,\"i\":%.1f,\"w\":%.1f,\"t\":%.1f,\"ah\":%.2f,\"wh\":%.1f,\"dur\":%lu,"
    "\"cyc\":%lu,\"kwh\":%.2f,\"can\":%s,\"busOff\":%lu,\"chg\":%s,\"full\":%s,\"why\":\"%s\","
    "\"setV\":%.1f,\"setI\":%.1f,\"cmdI\":%.1f,\"derate\":%s,\"cutI\":%.1f,\"autoCut\":%s,"
    "\"socCut\":%d,\"maxH\":%d,\"cl\":%.2f,\"ptl\":%.1f,"
    "\"fan\":%d,\"fanAuto\":%s,\"fanMan\":%d,\"baud\":%d,\"baudLbl\":\"%s\","
    "\"jk\":%s,\"jk32s\":%s,\"bleBusy\":%s,\"bleOff\":%s,\"jkErr\":\"%s\","
    "\"soc\":%d,\"bv\":%.2f,\"bi\":%.1f,\"dv\":%.0f,\"bmt\":%.1f,\"bt1\":%.1f,\"bt2\":%.1f,"
    "\"remAh\":%.1f,\"capAh\":%.1f,\"cmos\":%s,\"dmos\":%s,\"eta\":%d,"
    "\"slp\":%d,\"scr\":%s,\"ver\":\"%s\",\"ip\":\"%s\",\"ap\":%s,"
    "\"otaUrl\":\"%s\",\"mKey\":\"%s\",\"mSec\":\"%s\",\"mOk\":%s,\"seq\":%lu,"
    "\"ram\":%u,\"otaOk\":%s,\"bmsAct\":%d,\"bmsNames\":",
    actualVoltage, actualCurrent, actualPower, actualTemp, sessionAh, sessionWh, (unsigned long)sessionDuration,
    (unsigned long)totalCycles, totalKwh,
    canOnline ? "true" : "false", (unsigned long)canBusOffCount,
    isCharging ? "true" : "false", chargeCompleted ? "true" : "false", safeWhy.c_str(),
    setVoltage, setCurrent, isCharging ? activeCmdCurrent : setCurrent, thermalDerating ? "true" : "false",
    cutoffCurrent, autoCutoffEn ? "true" : "false",
    targetSoc, maxChargeHours, cellLimit, packTempLimit,
    fanCurrentPct, fanAutoMode ? "true" : "false", fanManualPct,
    canBaudIdx, canBaudLabels[canBaudIdx],
    jkConnected ? "true" : "false", jk32sMode ? "true" : "false",
    (bleScanRunning || bleConnectingNow || reqConnectBle || reqSwitchBms >= 0) ? "true" : "false",
    jkAutoConnectPaused ? "true" : "false", safeErr.c_str(),
    jkSoc, jkPackV, jkPackI, jkDeltaMv, jkMosTemp, jkTemp1, jkTemp2,
    jkRemAh, jkCapAh, jkChgMos ? "true" : "false", jkDisMos ? "true" : "false", computeEtaMinutes(),
    sleepPresetIdx, screenAsleep ? "false" : "true", FW_VERSION, ipStr.c_str(), apMode ? "true" : "false",
    otaU, safeKey.c_str(), safeSec.c_str(), mqttOnline ? "true" : "false", (unsigned long)mqttSeq,
    (unsigned)(ESP.getFreeHeap() / 1024),
    (esp_ota_get_next_update_partition(NULL) != NULL) ? "true" : "false",
    activeBmsIdx
  );

  String out;
  out.reserve(strlen(head) + bmsNamesJson.length() + cellsJson.length() + 16);
  out += head;
  out += bmsNamesJson;
  out += ",\"cells\":";
  out += cellsJson;
  out += "}";
  return out;
}

// ================= XÁC THỰC HMAC-SHA256 & MQTT CALLBACK =================
// Định dạng gói lệnh từ xa: "<lenh>|<seq>|<hmac_sha256_hex>"
// Riêng lệnh khẩn cấp "power=0" luôn được chấp nhận ngay để đảm bảo an toàn ngắt sạc.
static bool verifyMqttCommand(const String& cmd, uint32_t seq, String sig) {
  if (mqttSecret.length() < 6 || sig.length() != 64) return false;
  // Cửa sổ trượt chống phát lại: seq phải lớn hơn mqttSeq hiện tại (tối đa +64 bước)
  uint32_t delta = seq - mqttSeq;
  if (delta == 0 || delta > 64) return false;
  sig.toLowerCase();
  String expected = hmacSha256Hex(mqttSecret, cmd + "|" + String(seq));
  uint8_t diff = 0;
  for (int i = 0; i < 64; i++) diff |= (uint8_t)(expected[i] ^ sig[i]);
  if (diff != 0) return false;
  mqttSeq = seq;
  return true;
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  (void)topic;
  String raw;
  raw.reserve(length + 1);
  for (unsigned int i = 0; i < length; i++) raw += (char)payload[i];
  raw.trim();

  String cmd = raw, sig = "";
  uint32_t seq = 0;
  int p1 = raw.indexOf('|');
  if (p1 > 0) {
    cmd = raw.substring(0, p1);
    int p2 = raw.indexOf('|', p1 + 1);
    if (p2 > p1) {
      seq = (uint32_t)strtoul(raw.substring(p1 + 1, p2).c_str(), nullptr, 10);
      sig = raw.substring(p2 + 1);
    }
  }

  bool authed = verifyMqttCommand(cmd, seq, sig);
  if (!authed && cmd != "power=0") {
    forceMqttPub = true; // Gửi lại seq mới nhất để trình duyệt tự đồng bộ lại nếu lệch seq
    return;
  }

  if (cmd == "power=1") {
    startCharging();
    if (!screenAsleep) renderCurrentTab();
  } else if (cmd == "power=0") {
    stopCharging(false, authed ? "DUNG TU XA 4G" : "DUNG KHAN 4G");
    if (!screenAsleep) renderCurrentTab();
  } else if (cmd == "screen=toggle") {
    setScreenPower(screenAsleep);
    if (!screenAsleep) renderCurrentTab();
  } else if (cmd == "ble_scan") {
    jkAutoConnectPaused = false;
    jkNeedScan = true;
  } else if (cmd == "ble_off") {
    if (jkAutoConnectPaused) {
      jkAutoConnectPaused = false;
      if (jkMac.length() >= 11) {
        reqConnectMac = jkMac; reqConnectType = jkAddrType; reqConnectName = jkName;
        reqConnectBle = true;
      }
    } else {
      disconnectJkBms(true);
    }
    if (!screenAsleep && currentTab == TAB_BMS) drawBmsTab();
  } else if (cmd.startsWith("bms_sel=")) {
    int idx = cmd.substring(8).toInt();
    if (idx >= 0 && idx < savedBmsCount) {
      jkAutoConnectPaused = false;
      reqSwitchBms = idx;
    }
  } else if (cmd == "save_offline=1") {
    sendZteVoltageCurrent(setVoltage, setCurrent, true);
  } else if (cmd == "ota=1") {
    otaUrl = String(DEFAULT_OTA_URL);
    otaPending = true;
  } else if (cmd.startsWith("set=")) {
    // Hỗ trợ 6 tham số cũ hoặc 9 tham số mới: V,I,cutI,autoCut,fanAuto,fanMan[,socCut,maxH,cellLim]
    String s = cmd.substring(4);
    float vals[9] = {
      setVoltage, setCurrent, cutoffCurrent,
      autoCutoffEn ? 1.0f : 0.0f, fanAutoMode ? 1.0f : 0.0f, (float)fanManualPct,
      (float)targetSoc, (float)maxChargeHours, cellLimit
    };
    int idx = 0, start = 0;
    for (int i = 0; i <= (int)s.length() && idx < 9; i++) {
      if (i == (int)s.length() || s[i] == ',') {
        if (i > start) vals[idx] = s.substring(start, i).toFloat();
        idx++;
        start = i + 1;
      }
    }
    setVoltage     = constrain(vals[0], 42.0f, 58.5f);
    setCurrent     = constrain(vals[1], 5.0f, 75.0f);
    cutoffCurrent  = constrain(vals[2], 0.5f, 15.0f);
    autoCutoffEn   = (vals[3] >= 0.5f);
    fanAutoMode    = (vals[4] >= 0.5f);
    fanManualPct   = constrain((int)vals[5], 0, 100);
    targetSoc      = constrain((int)vals[6], 50, 100);
    maxChargeHours = constrain((int)vals[7], 0, 14);
    cellLimit      = constrain(vals[8], 3.40f, 4.35f);
    saveSettings();
    updateFanSpeed();
    mainUiDirty = true;
    if (isCharging) sendZteVoltageCurrent(setVoltage, computeEffectiveCurrent(), false);
    if (!screenAsleep) renderCurrentTab();
  }
  forceMqttPub = true;
}

void handleMqttLoop() {
  if (WiFi.status() != WL_CONNECTED || mqttHost.length() < 3 || mqttKey.length() < 6) {
    mqttOnline = false;
    return;
  }
  if (!mqttClient.connected()) {
    mqttOnline = false;
    if (millis() - lastMqttRetry >= 5000) {
      lastMqttRetry = millis();
      mqttClient.setServer(mqttHost.c_str(), mqttPort);
      mqttClient.setCallback(mqttCallback);
      String cid = "ZXD_" + String((uint32_t)ESP.getEfuseMac(), HEX) + "_" + String(millis() & 0xFFF, HEX);
      bool ok = (mqttUser.length() > 0)
        ? mqttClient.connect(cid.c_str(), mqttUser.c_str(), mqttPass.c_str())
        : mqttClient.connect(cid.c_str());
      if (ok) {
        mqttOnline = true;
        String cmdTopic = "zxd4000/" + mqttKey + "/cmd";
        mqttClient.subscribe(cmdTopic.c_str());
        forceMqttPub = true;
        if (!screenAsleep) drawHeaderAndTabs();
      }
    }
  } else {
    mqttOnline = true;
    mqttClient.loop();
    if (forceMqttPub || millis() - lastMqttPub >= 2000) {
      forceMqttPub = false;
      lastMqttPub  = millis();
      String stTopic = "zxd4000/" + mqttKey + "/status";
      String payload = buildStatusJson(true);
      mqttClient.publish(stTopic.c_str(), payload.c_str());
    }
  }
}

// ================= WEB SERVER & XÁC THỰC TÙY CHỌN =================
bool checkWebAuth() {
  if (webPw.length() == 0) return true;
  if (server.authenticate("admin", webPw.c_str())) return true;
  server.requestAuthentication(BASIC_AUTH, "ZXD4000 Smart Charger");
  return false;
}

void initWebServer() {
  WiFi.persistent(false);
  WiFi.setHostname("zxd4000-charger");

  if (wifiSsid.length() > 0) {
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 8000) delay(200);
  }
  if (WiFi.status() != WL_CONNECTED) {
    apMode = true;
    WiFi.mode(wifiSsid.length() > 0 ? WIFI_AP_STA : WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
  } else {
    apMode = false;
    MDNS.begin("zxd4000");
  }

  server.on("/", []() {
    if (!checkWebAuth()) return;
    server.send_P(200, "text/html", WEB_HTML);
  });

  server.on("/api/status", []() {
    if (!checkWebAuth()) return;
    server.send(200, "application/json", buildStatusJson(false));
  });

  server.on("/api/history", []() {
    if (!checkWebAuth()) return;
    String j = "{\"total\":" + String((unsigned long)totalCycles) + ",\"kwh\":" + String(totalKwh, 2) + ",\"items\":[";
    for (int i = 0; i < historyCount; i++) {
      if (i > 0) j += ",";
      j += "{\"n\":" + String((unsigned long)history[i].cycleNo) +
           ",\"ah\":" + String(history[i].ah, 2) +
           ",\"wh\":" + String(history[i].wh, 0) +
           ",\"min\":" + String((unsigned long)(history[i].durationSec / 60)) +
           ",\"full\":" + String(history[i].fullCutoff ? "true" : "false") +
           ",\"note\":\"" + jsonEsc(historyNote[i]) + "\"}";
    }
    j += "]}";
    server.send(200, "application/json", j);
  });

  server.on("/api/screen", []() {
    if (!checkWebAuth()) return;
    setScreenPower(screenAsleep);
    if (!screenAsleep) renderCurrentTab();
    server.send(200, "text/plain", screenAsleep ? "OFF" : "ON");
  });

  server.on("/api/ble_scan", []() {
    if (!checkWebAuth()) return;
    jkAutoConnectPaused = false;
    bleScanReqWeb = true;
    server.send(200, "text/plain", "STARTED");
  });

  server.on("/api/ble_list", []() {
    if (!checkWebAuth()) return;
    String json = "{\"running\":" + String(bleScanRunning ? "true" : "false") + ",\"list\":[";
    for (int i = 0; i < bleListCount; i++) {
      if (i > 0) json += ",";
      json += "{\"name\":\"" + jsonEsc(bleList[i].name) + "\",\"mac\":\"" + jsonEsc(bleList[i].mac) +
              "\",\"type\":" + String(bleList[i].addrType) +
              ",\"rssi\":" + String(bleList[i].rssi) +
              ",\"jk\":" + String(bleList[i].isJk ? "true" : "false") + "}";
    }
    json += "]}";
    server.send(200, "application/json", json);
  });

  server.on("/api/bms_saved", []() {
    if (!checkWebAuth()) return;
    String j = "{\"active\":" + String(activeBmsIdx) + ",\"connected\":" + String(jkConnected ? "true" : "false") + ",\"items\":[";
    for (int i = 0; i < savedBmsCount; i++) {
      if (i > 0) j += ",";
      j += "{\"name\":\"" + jsonEsc(String(savedBms[i].name)) + "\",\"mac\":\"" + jsonEsc(String(savedBms[i].mac)) +
           "\",\"type\":" + String(savedBms[i].addrType) +
           ",\"is32s\":" + String(savedBms[i].is32s ? "true" : "false") + "}";
    }
    j += "]}";
    server.send(200, "application/json", j);
  });

  // Bất đồng bộ: xếp hàng kết nối BLE trong loop(), không làm treo HTTP và CAN!
  server.on("/api/bms_select", []() {
    if (!checkWebAuth()) return;
    int idx = server.hasArg("idx") ? server.arg("idx").toInt() : -1;
    if (idx < 0 || idx >= savedBmsCount) { server.send(400, "text/plain", "FAIL: Sai vi tri BMS"); return; }
    jkAutoConnectPaused = false;
    reqSwitchBms = idx;
    server.send(200, "text/plain", "QUEUED");
  });

  server.on("/api/bms_disconnect", []() {
    if (!checkWebAuth()) return;
    if (server.hasArg("resume") && server.arg("resume") == "1") {
      jkAutoConnectPaused = false;
      if (jkMac.length() >= 11) {
        reqConnectMac = jkMac; reqConnectType = jkAddrType; reqConnectName = jkName;
        reqConnectBle = true;
      }
    } else {
      disconnectJkBms(true);
    }
    if (!screenAsleep) {
      drawHeaderAndTabs();
      if (currentTab == TAB_BMS) drawBmsTab();
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/bms_del", []() {
    if (!checkWebAuth()) return;
    int idx = server.hasArg("idx") ? server.arg("idx").toInt() : -1;
    deleteSavedBms(idx);
    if (!screenAsleep && currentTab == TAB_BMS) drawBmsTab();
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/ble_connect", []() {
    if (!checkWebAuth()) return;
    if (!server.hasArg("mac")) { server.send(400, "text/plain", "FAIL"); return; }
    jkMac      = server.arg("mac");
    jkAddrType = server.hasArg("type") ? (uint8_t)server.arg("type").toInt() : 0;
    jkName     = server.hasArg("name") ? server.arg("name") : jkMac;
    saveJkMac();
    upsertSavedBms(jkName, jkMac, jkAddrType, jk32sMode);
    jkAutoConnectPaused = false;
    reqConnectMac  = jkMac;
    reqConnectType = jkAddrType;
    reqConnectName = jkName;
    reqConnectBle  = true;
    server.send(200, "text/plain", "QUEUED");
  });

  server.on("/api/canlog", []() {
    if (!checkWebAuth()) return;
    String out = "";
    char hdr[72];
    snprintf(hdr, sizeof(hdr), "# State:%s | TXErr:%lu | RXErr:%lu | BusOffRec:%lu\n",
             canOnline ? "ONLINE" : "OFFLINE",
             (unsigned long)canTxErr, (unsigned long)canRxErr, (unsigned long)canBusOffCount);
    out += hdr;
    char line[64];
    for (int i = 0; i < canLogCount; i++) {
      int pos = snprintf(line, sizeof(line), "0x%08lX [%d]:", (unsigned long)canLogs[i].id, canLogs[i].dlc);
      for (int b = 0; b < canLogs[i].dlc; b++) pos += snprintf(line + pos, sizeof(line) - pos, " %02X", canLogs[i].data[b]);
      out += String(line) + "\n";
    }
    server.send(200, "text/plain", out);
  });

  server.on("/api/power", []() {
    if (!checkWebAuth()) return;
    if (server.arg("on") == "1") startCharging();
    else stopCharging(false, "DUNG TU WEB LAN");
    if (!screenAsleep) renderCurrentTab();
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/save_offline", []() {
    if (!checkWebAuth()) return;
    float v = server.hasArg("v") ? constrain(server.arg("v").toFloat(), 42.0f, 58.5f) : setVoltage;
    float i = server.hasArg("i") ? constrain(server.arg("i").toFloat(), 5.0f, 75.0f)  : setCurrent;
    sendZteVoltageCurrent(v, i, true);
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/set", []() {
    if (!checkWebAuth()) return;
    if (server.hasArg("v"))   setVoltage     = constrain(server.arg("v").toFloat(), 42.0f, 58.5f);
    if (server.hasArg("i"))   setCurrent     = constrain(server.arg("i").toFloat(), 5.0f, 75.0f);
    if (server.hasArg("cut")) cutoffCurrent  = constrain(server.arg("cut").toFloat(), 0.5f, 15.0f);
    if (server.hasArg("ac"))  autoCutoffEn   = (server.arg("ac") == "1");
    if (server.hasArg("fa"))  fanAutoMode    = (server.arg("fa") == "1");
    if (server.hasArg("fp"))  fanManualPct   = constrain(server.arg("fp").toInt(), 0, 100);
    if (server.hasArg("slp")) sleepPresetIdx = constrain(server.arg("slp").toInt(), 0, 4);
    if (server.hasArg("cl"))  cellLimit      = constrain(server.arg("cl").toFloat(), 3.40f, 4.35f);
    if (server.hasArg("soc")) targetSoc      = constrain(server.arg("soc").toInt(), 50, 100);
    if (server.hasArg("mh"))  maxChargeHours = constrain(server.arg("mh").toInt(), 0, 14);
    if (server.hasArg("ptl")) packTempLimit  = constrain(server.arg("ptl").toFloat(), 40.0f, 70.0f);
    if (server.hasArg("b")) {
      int nb = constrain(server.arg("b").toInt(), 0, 2);
      if (nb != canBaudIdx) { initCAN(nb); canLogCount = 0; }
    }
    saveSettings();
    updateFanSpeed();
    mainUiDirty  = true;
    forceMqttPub = true;
    if (isCharging) sendZteVoltageCurrent(setVoltage, computeEffectiveCurrent(), false);
    if (!screenAsleep) renderCurrentTab();
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/upload_ota", HTTP_POST, []() {
    if (!checkWebAuth()) return;
    bool ok = !Update.hasError() && Update.isFinished();
    server.send(200, "text/plain", ok ? "OK! Dang khoi dong lai ESP32..." : "LOI NAP FILE .BIN!");
    if (ok) { delay(500); ESP.restart(); }
  }, []() {
    static bool otaUploadAllowed = false;
    HTTPUpload& upload = server.upload();
    if (upload.status == UPLOAD_FILE_START) {
      otaUploadAllowed = (webPw.length() == 0 || server.authenticate("admin", webPw.c_str()));
      if (!otaUploadAllowed) return;
      if (isCharging) stopCharging(false, "NAP FIRMWARE");
      if (mqttClient.connected()) mqttClient.disconnect();
      disconnectJkBms(false);
      if (!Update.begin(UPDATE_SIZE_UNKNOWN)) otaUploadAllowed = false;
    } else if (upload.status == UPLOAD_FILE_WRITE) {
      if (otaUploadAllowed && Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
        otaUploadAllowed = false;
      }
    } else if (upload.status == UPLOAD_FILE_END) {
      if (otaUploadAllowed) {
        if (!Update.end(true)) otaUploadAllowed = false;
      } else {
        Update.abort();
      }
    }
  });

  server.on("/api/ota", []() {
    if (!checkWebAuth()) return;
    if (esp_ota_get_next_update_partition(NULL) == NULL) {
      server.send(200, "text/plain", "Loi: Mach dang dung phan vung cu (huge_app). Can nap qua Chrome USB 1 lan voi min_spiffs.csv!");
      return;
    }
    if (WiFi.status() != WL_CONNECTED) {
      server.send(200, "text/plain", "Loi: Hay ket noi ESP32 vao Wi-Fi nha co Internet truoc!");
      return;
    }
    otaUrl = server.hasArg("url") && server.arg("url").length() > 10 ? server.arg("url") : String(DEFAULT_OTA_URL);
    otaPending = true;
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/mqtt", []() {
    if (!checkWebAuth()) return;
    if (server.hasArg("regen")) {
      mqttKey    = "zxd_" + randomToken(10);
      mqttSecret = randomToken(14);
      prefs.begin("zxd4000", false);
      prefs.putString("mKey", mqttKey);
      prefs.putString("mSec", mqttSecret);
      prefs.end();
      if (mqttClient.connected()) mqttClient.disconnect();
      server.send(200, "application/json", "{\"k\":\"" + jsonEsc(mqttKey) + "\",\"s\":\"" + jsonEsc(mqttSecret) + "\"}");
      return;
    }
    if (server.hasArg("k") && server.arg("k").length() >= 6) {
      mqttKey = server.arg("k");
      prefs.begin("zxd4000", false);
      prefs.putString("mKey", mqttKey);
      if (server.hasArg("s") && server.arg("s").length() >= 6) {
        mqttSecret = server.arg("s");
        prefs.putString("mSec", mqttSecret);
      }
      prefs.end();
      if (mqttClient.connected()) mqttClient.disconnect();
      server.send(200, "text/plain", "OK");
    } else server.send(400, "text/plain", "ERR");
  });

  server.on("/api/webauth", []() {
    if (!checkWebAuth()) return;
    webPw = server.hasArg("pw") ? server.arg("pw") : "";
    webPw.trim();
    prefs.begin("zxd4000", false);
    prefs.putString("wPw", webPw);
    prefs.end();
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/wifi", []() {
    if (!checkWebAuth()) return;
    if (server.hasArg("s")) {
      prefs.begin("zxd4000", false);
      prefs.putString("wSsid", server.arg("s"));
      prefs.putString("wPass", server.arg("p"));
      prefs.end();
      server.send(200, "text/plain", "OK");
      delay(500);
      ESP.restart();
    } else server.send(400, "text/plain", "Missing SSID");
  });

  server.begin();
}

// ================= CẬP NHẬT FIRMWARE ONLINE (HTTPS OTA) =================
void performOnlineOta(const String& url) {
  if (WiFi.status() != WL_CONNECTED) return;

  if (isCharging) stopCharging(false, "CAP NHAT OTA");
  else sendZtePowerState(false);

  if (esp_ota_get_next_update_partition(NULL) == NULL) {
    setScreenPower(true);
    tft.fillScreen(TFT_BLACK);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.drawString("CHUA CO PHAN VUNG OTA!", 160, 95, 2);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString("Nap qua USB Chrome 1 lan (min_spiffs)", 160, 125, 1);
    delay(4000);
    renderCurrentTab();
    return;
  }

  if (mqttClient.connected()) mqttClient.disconnect();
  server.stop();
  disconnectJkBms(false);
  NimBLEDevice::deinit(true);
  delay(250);

  setScreenPower(true);
  tft.fillScreen(TFT_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  tft.drawString("DANG TAI FIRMWARE OTA...", 160, 95, 2);
  char ramBuf[36];
  snprintf(ramBuf, sizeof(ramBuf), "RAM trong: %u KB", (unsigned)(ESP.getFreeHeap() / 1024));
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.drawString(ramBuf, 160, 125, 1);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawString("Khong tat nguon ESP32!", 160, 145, 1);

  WiFiClientSecure client;
  client.setInsecure();
  client.setTimeout(15000);
  httpUpdate.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  httpUpdate.rebootOnUpdate(true);

  t_httpUpdate_return ret = httpUpdate.update(client, url);
  if (ret != HTTP_UPDATE_OK) {
    tft.fillScreen(TFT_BLACK);
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.drawString("CAP NHAT THAT BAI!", 160, 95, 2);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString(httpUpdate.getLastErrorString().c_str(), 160, 125, 1);
    delay(4000);
    ESP.restart();
  }
}

// ================= GIAO TIẾP SERIAL HỖ TRỢ KỸ THUẬT =================
void handleSerial() {
  if (!Serial.available()) return;
  String l = Serial.readStringUntil('\n');
  l.trim();
  if (l == "INFO?" || l == "WEBPW?") {
    Serial.println("FW=" + String(FW_VERSION));
    Serial.println("IP=" + (WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : WiFi.softAPIP().toString()));
    Serial.println("MQTTKEY=" + mqttKey);
    Serial.println("MQTTSECRET=" + mqttSecret);
    Serial.println("WEBPW=" + (webPw.length() ? webPw : "(open)"));
  } else if (l == "WEBPW CLEAR") {
    webPw = "";
    prefs.begin("zxd4000", false); prefs.putString("wPw", ""); prefs.end();
    Serial.println("WEBPW_CLEARED");
  }
}

// ================= SETUP & LOOP =================
void setup() {
  Serial.begin(115200);
  pinMode(TFT_BL_PIN, OUTPUT);
  pinMode(BOOT_BTN_PIN, INPUT_PULLUP);
  setScreenPower(true);

  mqttSeq = (esp_random() & 0x3FFFFFFFUL) + 1000UL;
  loadSettingsAndHistory();

  tft.init();
  tft.setRotation(1);
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  tft.drawString(SHOP_INFO, 160, 72, 2);
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.drawString("ZXD4000 + JK BMS Smart Charger " FW_VERSION, 160, 102, 2);
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  tft.drawString("Dang khoi dong Wi-Fi, CAN & BLE...", 160, 132, 1);

  touchSPI.begin(XPT2046_CLK, XPT2046_MISO, XPT2046_MOSI, XPT2046_CS);
  ts.begin(touchSPI);
  ts.setRotation(1);

  NimBLEDevice::init("ZXD4000_CYD");
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);
  NimBLEDevice::setMTU(517);

  initFanPWM();
  initCAN(canBaudIdx);
  mqttClient.setBufferSize(2048);
  initWebServer();

  updateFanSpeed();
  renderCurrentTab();
}

void loop() {
  handleSerial();
  server.handleClient();
  handleMqttLoop();
  if (otaPending) { otaPending = false; delay(250); performOnlineOta(otaUrl); }
  handleTouch();

  // Hết thời gian hiện mã 4G trên thanh đầu trang -> vẽ lại thanh trạng thái
  if (credUntilMs && millis() > credUntilMs) {
    credUntilMs = 0;
    if (!screenAsleep) drawHeaderAndTabs();
  }

  // Tự động nối lại Wi-Fi nhà khi đang ở chế độ AP dự phòng hoặc mất mạng tạm thời
  {
    static uint32_t lastWifiCheck = 0;
    static uint32_t wifiLostSince = 0;
    if (wifiSsid.length() > 0 && millis() - lastWifiCheck >= 5000UL) {
      lastWifiCheck = millis();
      if (WiFi.status() == WL_CONNECTED) {
        wifiLostSince = 0;
        if (apMode) {
          apMode = false;
          WiFi.softAPdisconnect(true);
          WiFi.mode(WIFI_STA);
          MDNS.begin("zxd4000");
          if (!screenAsleep) drawHeaderAndTabs();
        }
      } else {
        if (wifiLostSince == 0) wifiLostSince = millis();
        if (apMode) {
          if (millis() - wifiLostSince >= 60000UL && WiFi.softAPgetStationNum() == 0 && !bleScanRunning) {
            wifiLostSince = millis();
            WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
          }
        } else if (millis() - wifiLostSince >= 30000UL) {
          if (millis() - wifiLostSince >= 180000UL && !isCharging) {
            apMode = true;
            WiFi.mode(WIFI_AP_STA);
            WiFi.softAP(AP_SSID, AP_PASS);
            if (!screenAsleep) drawHeaderAndTabs();
          } else {
            WiFi.reconnect();
          }
        }
      }
    }
  }

  // Giữ nút BOOT (IO0) 3 giây để vào cân chỉnh cảm ứng bất cứ lúc nào
  if (digitalRead(BOOT_BTN_PIN) == LOW) {
    if (bootHoldStartMs == 0) bootHoldStartMs = millis();
    else if (millis() - bootHoldStartMs >= 3000) {
      bootHoldStartMs = 0;
      runTouchCalibration();
    }
  } else {
    bootHoldStartMs = 0;
  }

  // Tự động tắt đèn nền tiết kiệm điện
  if (!screenAsleep && sleepPresets[sleepPresetIdx] > 0) {
    if (millis() - lastActivityMs >= (uint32_t)sleepPresets[sleepPresetIdx] * 1000UL) {
      setScreenPower(false);
    }
  }

  // Xử lý yêu cầu quét BLE từ Web
  if (bleScanReqWeb) {
    bleScanReqWeb = false;
    scanBleDevicesToList();
  }

  // Xử lý yêu cầu kết nối BLE bất đồng bộ từ Web
  if (reqConnectBle) {
    reqConnectBle = false;
    connectJkBmsByMac(reqConnectMac, reqConnectType);
    if (!screenAsleep) {
      drawHeaderAndTabs();
      if (currentTab == TAB_BMS) drawBmsTab();
    }
  }

  // Xử lý yêu cầu chuyển sang BMS đã lưu (từ màn hình 2.8", Web hoặc 4G)
  if (reqSwitchBms >= 0 && reqSwitchBms < savedBmsCount) {
    int idx = reqSwitchBms;
    reqSwitchBms = -1;
    activeBmsIdx = idx;
    jkMac        = String(savedBms[idx].mac);
    jkAddrType   = savedBms[idx].addrType;
    jkName       = String(savedBms[idx].name);
    jk32sMode    = savedBms[idx].is32s;
    saveJkMac();
    persistSavedBms();
    connectJkBmsByMac(jkMac, jkAddrType);
    if (!screenAsleep) {
      drawHeaderAndTabs();
      if (currentTab == TAB_BMS) drawBmsTab();
    }
  }

  // Quét và nối tự động khi bấm QUET BLE trên màn hình hoặc từ xa
  if (jkNeedScan) {
    jkNeedScan = false;
    scanAndConnectJkBms();
    if (!screenAsleep) {
      drawHeaderAndTabs();
      if (currentTab == TAB_BMS) drawBmsTab();
    }
  }

  // Tự động kết nối lại JK BMS đã lưu với giãn cách lũy tiến (20s -> 320s)
  {
    static uint32_t jkRetryAt = 4500;
    static uint8_t  jkFails   = 0;
    if (jkConnected) {
      jkFails = 0;
    } else if (!jkAutoConnectPaused && jkMac.length() >= 11 &&
               !jkNeedScan && !bleScanRunning && !reqConnectBle && reqSwitchBms < 0 &&
               millis() > jkRetryAt) {
      bool ok = connectJkBmsByMac(jkMac, jkAddrType);
      if (ok) jkFails = 0;
      else if (jkFails < 4) jkFails++;
      jkRetryAt = millis() + 20000UL * (1UL << jkFails);
      if (!screenAsleep) {
        drawHeaderAndTabs();
        if (currentTab == TAB_BMS) drawBmsTab();
      }
    }
  }

  // Duy trì luồng dữ liệu JK BMS liên tục (gửi nhắc 0x96 nếu sau 4.5s chưa nhận khung mới)
  {
    static uint32_t lastJkKick = 0;
    uint32_t now = millis();
    if (jkConnected && ((jkPackV < 1.0f && now - lastJkKick >= 2500UL) ||
                        (now - jkLastRxMs >= 4500UL && now - lastJkKick >= 3000UL))) {
      lastJkKick = now;
      jkSendCmd(0x96);
    }
  }

  // Phát hiện mất kết nối JK BMS
  if (jkConnected && (!jkClient || !jkClient->isConnected() || millis() - jkLastRxMs > 15000UL)) {
    jkConnected = false;
    if (!screenAsleep) {
      drawHeaderAndTabs();
      if (currentTab == TAB_BMS) drawBmsTab();
    }
  }

  if (!screenAsleep && currentTab == TAB_BMS && jkDataDirty) {
    drawBmsDynamic();
  }

  // Nhận khung CAN ZXD4000 liên tục
  pumpCanRx();

  // Xóa thông số cũ khi mất CAN quá 3.5 giây để không hiển thị/tích lũy dòng ảo
  if (canOnline && millis() - lastRxTime > 3500UL) {
    canOnline     = false;
    actualVoltage = 0.0f;
    actualCurrent = 0.0f;
    actualPower   = 0.0f;
    if (!screenAsleep) drawHeaderAndTabs();
  }
  if (!screenAsleep && currentTab == TAB_CAN && canLogDirty) drawCanLogList();

  // Chu kỳ 1 giây: điều khiển CAN, bảo vệ sạc, quạt & cập nhật màn hình
  if (millis() - lastTxTime >= 1000UL) {
    lastTxTime = millis();
    checkCanHealth();
    if (!canOnline && actualTemp > 26.0f) actualTemp = max(25.0f, actualTemp - 0.5f);

    if (isCharging) {
      float effI = computeEffectiveCurrent();
      sendZteVoltageCurrent(setVoltage, effI, false);
      sendZtePowerState(true); // Gửi lặp mỗi giây phòng ZXD4000 mới cắm điện hoặc nhiễu CAN
    } else {
      sendZtePowerState(false);
    }
    pollZteTelemetry();
    updateChargingLogic();
    updateFanSpeed();
    if (!screenAsleep && currentTab == TAB_MAIN) drawMainDynamic();
  }
}
