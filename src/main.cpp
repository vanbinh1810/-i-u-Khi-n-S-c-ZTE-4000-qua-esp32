/*
 * ============================================================================
 * BỘ ĐIỀU KHIỂN SẠC ZTE ZXD4000 + GIÁM SÁT PIN JK BMS (BLE) v2.0
 * Màn hình cảm ứng ESP32 2.8 inch (ESP32-2432S028R / CYD)
 * ============================================================================
 * Tính năng v2.0:
 *  - Kết nối Bluetooth BLE trực tiếp với mạch bảo vệ JK BMS (không cần dây)
 *  - Xem SOC %, áp pin, dòng pin, lệch áp cell (mV), Min/Max cell, nhiệt độ
 *    và bảng điện áp 16 cell trực tiếp trên màn hình 2.8" & giao diện Web
 *  - Tự ngắt sạc ZXD4000 khi pin đầy dòng cắt HOẶC khi JK BMS báo SOC = 100%
 *  - Giữ nguyên toàn bộ tính năng: Chỉnh V/A, Quạt PWM (GPIO 26), Wi-Fi Web,
 *    Lưu lịch sử chu kỳ sạc, Đổi tốc độ CAN 500K/125K/250K, Xem CAN Log
 * ============================================================================
 */

#include <Arduino.h>
#include <SPI.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <NimBLEDevice.h>
#include "driver/twai.h"
#include <WiFiClientSecure.h>
#include <HTTPUpdate.h>
#include <Update.h>
#include "esp_ota_ops.h"
#include <PubSubClient.h>

// ================= CẤU HÌNH MQTT CLOUD (ĐIỀU KHIỂN TỪ XA QUA 4G) =================
WiFiClient   mqttNetClient;
PubSubClient mqttClient(mqttNetClient);
String mqttHost   = "broker.emqx.io";
int    mqttPort   = 1883;
String mqttKey    = "zxd4000_vanbinh1810"; // Mã bí mật thiết bị (đổi trong Web LAN)
String mqttUser   = "";
String mqttPass   = "";
bool   mqttOnline = false;
uint32_t lastMqttRetry = 0;
uint32_t lastMqttPub   = 0;


// ================= CẤU HÌNH UPDATE ONLINE (OTA TỪ GITHUB) =================
#define FW_VERSION "v2.8"
#ifdef ST7789_DRIVER
  const char* DEFAULT_OTA_URL = "https://vanbinh1810.github.io/-i-u-Khi-n-S-c-ZTE-4000-qua-esp32/firmware/st7789/firmware.bin";
#else
  const char* DEFAULT_OTA_URL = "https://vanbinh1810.github.io/-i-u-Khi-n-S-c-ZTE-4000-qua-esp32/firmware/ili9341/firmware.bin";
#endif
bool   otaPending = false;
String otaUrl     = "";


// ================= WI-FI DỰ PHÒNG (AP) =================
const char* AP_SSID = "ZXD4000_Charger";
const char* AP_PASS = "12345678";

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

// ================= BIẾN CAN & SẠC =================
int canBaudIdx = 0;
const char* canBaudLabels[3] = { "500K", "125K", "250K" };
bool canInstalled = false;

String wifiSsid = "";
String wifiPass = "";

float setVoltage    = 54.6f;
float setCurrent    = 15.0f;
float cutoffCurrent = 1.5f;
bool  autoCutoffEn  = true;
bool  fanAutoMode   = true;
int   fanManualPct  = 50;
int   fanCurrentPct = 50;

bool     isCharging      = false;
bool     chargeCompleted = false;
bool     canOnline       = false;
uint8_t  moduleAddr      = 0x00;

float actualVoltage = 0.0f;
float actualCurrent = 0.0f;
float actualPower   = 0.0f;
float actualTemp    = 0.0f;

float    sessionAh       = 0.0f;
float    sessionWh       = 0.0f;
uint32_t sessionStartMs  = 0;
uint32_t sessionDuration = 0;
uint32_t lowCurrStartMs  = 0;

// Lịch sử chu kỳ sạc
#define MAX_HISTORY 5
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

String  jkMac        = "";
uint8_t jkAddrType   = 0;
String  jkName       = "Chua ket noi";
String  jkLastErr    = "";
bool    jkConnected  = false;
bool    jk32sMode    = true;  // true = JK02_32S (đời mới v11+), false = JK02_24S (đời cũ)
bool    jkNeedScan   = false;
bool    jkDataDirty  = false;

#define MAX_BLE_LIST 12
struct BleDevInfo {
  String  name;
  String  mac;
  uint8_t addrType;
  int     rssi;
  bool    isJk;
};
BleDevInfo bleList[MAX_BLE_LIST];
int        bleListCount = 0;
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
int      reqSwitchBms  = -1; // >=0: yêu cầu đổi kết nối sang BMS chỉ định trong loop()



uint8_t  jkBuf[340];
uint16_t jkBufLen    = 0;
uint32_t jkLastRxMs  = 0;

float    jkCells[24] = {0};
uint8_t  jkCellCount = 0;
float    jkMinCell   = 0.0f;
float    jkMaxCell   = 0.0f;
uint8_t  jkMinIdx    = 0;
uint8_t  jkMaxIdx    = 0;
float    jkDeltaMv   = 0.0f;
float    jkPackV     = 0.0f;
float    jkPackI     = 0.0f;
int      jkSoc       = 0;
float    jkRemAh     = 0.0f;
float    jkMosTemp   = 0.0f;
float    jkTemp1     = 0.0f;
float    jkBalI      = 0.0f;
bool     jkChgMos    = false;
bool     jkDisMos    = false;

uint32_t lastRxTime    = 0;
uint32_t lastTxTime    = 0;
uint32_t lastEnergyMs  = 0;
uint32_t lastTouchTime = 0;

// ================= CÂN CHỈNH CẢM ỨNG & TIẾT KIỆM MÀN HÌNH =================
int touchX1 = 200,  touchX2 = 3700;
int touchY1 = 240,  touchY2 = 3800;
const int sleepPresets[5] = { 0, 30, 60, 120, 300 }; // giây (0 = Luôn sáng)
const char* sleepLabels[5] = { "OFF", "30s", "1p", "2p", "5p" };
int      sleepPresetIdx  = 3; // Mặc định 2 phút tự tắt màn hình
bool     screenAsleep    = false;
uint32_t lastActivityMs  = 0;
uint32_t bootHoldStartMs = 0;


// ================= NVS FLASH =================
void loadSettingsAndHistory() {
  prefs.begin("zxd4000", false);
  wifiSsid      = prefs.getString("wSsid", "");
  wifiPass      = prefs.getString("wPass", "");
  mqttHost      = prefs.getString("mHost", "broker.emqx.io");
  mqttPort      = prefs.getInt("mPort", 1883);
  mqttKey       = prefs.getString("mKey", "zxd4000_vanbinh1810");
  mqttUser      = prefs.getString("mUser", "");
  mqttPass      = prefs.getString("mPass", "");
  jkMac         = prefs.getString("jkMac", "");
  jkAddrType    = prefs.getUChar("jkType", 0);
  jk32sMode     = prefs.getBool("jk32s", true);
  canBaudIdx    = constrain(prefs.getInt("canBaud", 0), 0, 2);
  touchX1       = prefs.getInt("tX1", 200);
  touchX2       = prefs.getInt("tX2", 3700);
  touchY1       = prefs.getInt("tY1", 240);
  touchY2       = prefs.getInt("tY2", 3800);
  sleepPresetIdx= constrain(prefs.getInt("slpIdx", 3), 0, 4);
  setVoltage    = prefs.getFloat("setV", 54.6f);
  setCurrent    = prefs.getFloat("setI", 15.0f);
  cutoffCurrent = prefs.getFloat("cutI", 1.5f);
  autoCutoffEn  = prefs.getBool("autoCut", true);
  fanAutoMode   = prefs.getBool("fanAuto", true);
  fanManualPct  = prefs.getInt("fanPct", 50);
  totalCycles   = prefs.getUInt("cycles", 0);
  totalKwh      = prefs.getFloat("totKwh", 0.0f);
  historyCount  = constrain(prefs.getInt("hCount", 0), 0, MAX_HISTORY);
  savedBmsCount = constrain(prefs.getInt("bmsCnt", 0), 0, MAX_SAVED_BMS);
  activeBmsIdx  = prefs.getInt("bmsIdx", -1);
  for (int i = 0; i < savedBmsCount; i++) {
    char k[12]; snprintf(k, sizeof(k), "bms_%d", i);
    prefs.getBytes(k, &savedBms[i], sizeof(SavedBms));
  }

  for (int i = 0; i < historyCount; i++) {
    char key[12];
    snprintf(key, sizeof(key), "rec_%d", i);
    prefs.getBytes(key, &history[i], sizeof(ChargeRecord));
  }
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
  String finalName = name.length() > 0 ? name : ("JK_" + macUp.substring(macUp.length() - 5));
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

void saveChargeCycle(bool reachedFull) {
  if (sessionDuration < 10 && sessionWh < 1.0f) return;
  totalCycles++;
  totalKwh += (sessionWh / 1000.0f);
  for (int i = MAX_HISTORY - 1; i > 0; i--) history[i] = history[i - 1];
  history[0] = { totalCycles, sessionAh, sessionWh, sessionDuration, reachedFull };
  if (historyCount < MAX_HISTORY) historyCount++;

  prefs.begin("zxd4000", false);
  prefs.putUInt("cycles", totalCycles);
  prefs.putFloat("totKwh", totalKwh);
  prefs.putInt("hCount", historyCount);
  for (int i = 0; i < historyCount; i++) {
    char key[12];
    snprintf(key, sizeof(key), "rec_%d", i);
    prefs.putBytes(key, &history[i], sizeof(ChargeRecord));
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

// ================= JK BMS BLE DECODER (JK02_24S & JK02_32S) =================
static uint16_t jkU16(const uint8_t* d, int i) { return (uint16_t)d[i] | ((uint16_t)d[i + 1] << 8); }
static uint32_t jkU32(const uint8_t* d, int i) { return (uint32_t)jkU16(d, i) | ((uint32_t)jkU16(d, i + 2) << 16); }

void decodeJkCellInfo(const uint8_t* d) {
  int maxCells = jk32sMode ? 32 : 24;
  int off      = jk32sMode ? 32 : 0;

  uint8_t cnt = 0;
  float minV = 99.0f, maxV = 0.0f;
  uint8_t minI = 0, maxI = 0;

  for (int i = 0; i < maxCells; i++) {
    float cv = jkU16(d, 6 + i * 2) * 0.001f;
    if (i < 24) jkCells[i] = cv;
    if (cv > 0.5f && cv < 5.0f) {
      cnt++;
      if (cv < minV) { minV = cv; minI = i + 1; }
      if (cv > maxV) { maxV = cv; maxI = i + 1; }
    }
  }
  jkCellCount = cnt;
  jkMinCell   = (cnt > 0) ? minV : 0.0f;
  jkMaxCell   = (cnt > 0) ? maxV : 0.0f;
  jkMinIdx    = minI;
  jkMaxIdx    = maxI;
  jkDeltaMv   = (cnt > 0) ? (maxV - minV) * 1000.0f : 0.0f;

  jkPackV   = jkU32(d, 118 + off) * 0.001f;
  jkPackI   = (int32_t)jkU32(d, 126 + off) * 0.001f;
  jkTemp1   = (int16_t)jkU16(d, 130 + off) * 0.1f;
  jkMosTemp = (int16_t)jkU16(d, jk32sMode ? (112 + off) : (134 + off)) * 0.1f;
  jkBalI    = (int16_t)jkU16(d, 138 + off) * 0.001f;
  jkSoc     = d[141 + off];
  jkRemAh   = jkU32(d, 142 + off) * 0.001f;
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

bool connectJkBmsByMac(const String& mac, uint8_t addrType) {
  jkLastErr = "";
  if (mqttClient.connected()) mqttClient.disconnect();
  if (mac.length() < 11) { jkLastErr = "MAC khong hop le"; return false; }
  if (jkClient && jkClient->isConnected()) {
    jkClient->disconnect();
    delay(150);
  }
  if (!jkClient) {
    jkClient = NimBLEDevice::createClient();
    jkClient->setConnectTimeout(6);
  }
  NimBLEAddress addr(mac.c_str(), addrType);
  if (!jkClient->connect(addr)) {
    // Thử lại với addrType ngược lại (Public <-> Random) phòng trường hợp khác chuẩn
    NimBLEAddress addrAlt(mac.c_str(), addrType == 0 ? 1 : 0);
    if (!jkClient->connect(addrAlt)) {
      jkConnected = false;
      jkLastErr = "Khong ket noi duoc BLE (kiem tra da tat app JK BMS chua)";
      return false;
    }
  }

  NimBLERemoteService* pSvc = jkClient->getService(NimBLEUUID((uint16_t)0xFFE0));
  if (!pSvc) pSvc = jkClient->getService(NimBLEUUID((uint16_t)0xFF00));
  if (!pSvc) {
    jkClient->disconnect();
    jkConnected = false;
    jkLastErr = "Thiet bi nay khong co dich vu JK BMS (0xFFE0)";
    return false;
  }

  jkWriteChar  = nullptr;
  jkNotifyChar = nullptr;
  NimBLEUUID uuidFFE1((uint16_t)0xFFE1);
  auto* chars = pSvc->getCharacteristics(true);

  // Ưu tiên đúng chuẩn 0xFFE1 (tránh dính 0xFFE2 trên module BLE JK đời cũ)
  for (auto* c : *chars) {
    if (c->getUUID().equals(uuidFFE1)) {
      if (c->canNotify() && !jkNotifyChar) jkNotifyChar = c;
      if ((c->canWriteNoResponse() || c->canWrite()) && !jkWriteChar) jkWriteChar = c;
    }
  }
  // Dự phòng nếu bản mạch dùng UUID khác trong service 0xFFE0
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
    return false;
  }

  jkBufLen = 0;
  jkNotifyChar->subscribe(true, jkNotifyCallback);
  delay(250);
  jkSendCmd(0x97); // Device info
  delay(250);
  jkSendCmd(0x96); // Cell info stream
  jkConnected = true;
  jkLastRxMs  = millis();
  return true;
}


void scanBleDevicesToList() {
  bleScanRunning = true;
  if (mqttClient.connected()) mqttClient.disconnect();
  if (jkClient && jkClient->isConnected()) {
    jkClient->disconnect();
    jkConnected = false;
    delay(150);
  }
  bleListCount = 0;
  NimBLEScan* pScan = NimBLEDevice::getScan();
  pScan->stop();
  pScan->clearResults();
  pScan->setActiveScan(true);
  // Thông số thân thiện khi chạy song song Wi-Fi + BLE trên cùng 1 ăng-ten 2.4GHz
  pScan->setInterval(160);
  pScan->setWindow(50);
  pScan->setDuplicateFilter(true);
  NimBLEScanResults results = pScan->start(5, false);

  for (int i = 0; i < results.getCount() && bleListCount < MAX_BLE_LIST; i++) {
    NimBLEAdvertisedDevice dev = results.getDevice(i);
    String name = dev.getName().c_str();
    String mac  = dev.getAddress().toString().c_str();
    bool matchSvc  = dev.isAdvertisingService(NimBLEUUID((uint16_t)0xFFE0));
    bool matchName = (name.startsWith("JK") || name.indexOf("JK-") >= 0 || name.indexOf("JK_") >= 0);
    bool isJk = matchSvc || matchName;

    // Ưu tiên đẩy thiết bị JK BMS lên đầu danh sách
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
  if (jkClient && jkClient->isConnected()) {
    jkClient->disconnect();
    jkConnected = false;
  }
  NimBLEScan* pScan = NimBLEDevice::getScan();
  pScan->setActiveScan(true);
  pScan->setInterval(160);
  pScan->setWindow(50);
  NimBLEScanResults results = pScan->start(5, false);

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
    if (!isCharging && actualTemp < 35.0f) fanCurrentPct = 0;
    else if (actualTemp <= 35.0f) fanCurrentPct = 30;
    else if (actualTemp >= 60.0f) fanCurrentPct = 100;
    else fanCurrentPct = (int)(30 + (actualTemp - 35.0f) * (70.0f / 25.0f));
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

// ================= CAN BUS ZTE ZXD4000 =================
void initCAN(int baudIndex) {
  if (canInstalled) {
    twai_stop();
    twai_driver_uninstall();
    canInstalled = false;
  }
  canBaudIdx = constrain(baudIndex, 0, 2);
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t  t_config = TWAI_TIMING_CONFIG_500KBITS();
  if (canBaudIdx == 1) t_config = TWAI_TIMING_CONFIG_125KBITS();
  else if (canBaudIdx == 2) t_config = TWAI_TIMING_CONFIG_250KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK && twai_start() == ESP_OK) {
    canInstalled = true;
  }
  canOnline = false;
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
  uint16_t vRaw = (uint16_t)(voltage * 10.0f);
  uint16_t iRaw = (uint16_t)(current * 10.0f);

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
  twai_transmit(&txMsg, pdMS_TO_TICKS(50));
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
  twai_transmit(&txMsg, pdMS_TO_TICKS(50));
}

void pollZteTelemetry() {
  if (!canInstalled) return;
  twai_message_t txMsg = {};
  txMsg.identifier = 0x1A780012 | ((uint32_t)moduleAddr << 8);
  txMsg.extd = 1;
  txMsg.data_length_code = 8;
  txMsg.data[0] = 0x78;
  txMsg.data[1] = 0x10;
  twai_transmit(&txMsg, pdMS_TO_TICKS(50));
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

// ================= LOGIC SẠC & TỰ NGẮT =================
void startCharging() {
  isCharging = true; chargeCompleted = false;
  sessionAh = 0.0f; sessionWh = 0.0f; sessionDuration = 0;
  sessionStartMs = millis(); lastEnergyMs = millis(); lowCurrStartMs = 0;
  sendZteVoltageCurrent(setVoltage, setCurrent, false);
  sendZtePowerState(true);
}

void stopCharging(bool reachedFull) {
  if (isCharging) saveChargeCycle(reachedFull);
  isCharging = false; chargeCompleted = reachedFull; lowCurrStartMs = 0;
  sendZtePowerState(false);
}

void updateChargingLogic() {
  if (!isCharging) return;
  uint32_t now = millis();
  float dtHours = (now - lastEnergyMs) / 3600000.0f;
  lastEnergyMs = now;
  sessionDuration = (now - sessionStartMs) / 1000;
  sessionAh += actualCurrent * dtHours;
  sessionWh += actualPower * dtHours;

  if (autoCutoffEn && sessionDuration >= 30) {
    bool byCan = (canOnline && actualVoltage >= (setVoltage - 0.3f) && actualCurrent <= cutoffCurrent);
    bool byBms = (jkConnected && jkSoc >= 100 && fabs(jkPackI) <= cutoffCurrent);
    if (byCan || byBms) {
      if (lowCurrStartMs == 0) lowCurrStartMs = now;
      else if (now - lowCurrStartMs >= 30000) stopCharging(true);
    } else {
      lowCurrStartMs = 0;
    }
  }
}

// ================= GIAO DIỆN 5 TAB MÀN HÌNH 2.8" =================

void setScreenPower(bool on) {
  screenAsleep = !on;
  digitalWrite(TFT_BL_PIN, on ? HIGH : LOW);
  if (on) {
    lastActivityMs = millis();
  }
}

void drawCrosshair(int cx, int cy, uint16_t color) {
  tft.drawFastHLine(cx - 12, cy, 25, color);
  tft.drawFastVLine(cx, cy - 12, 25, color);
  tft.drawCircle(cx, cy, 6, color);
}

bool waitRawTouch(int &rawX, int &rawY, uint32_t timeoutMs = 15000) {
  // Đợi nhả tay trước
  while (ts.touched()) delay(20);
  delay(150);
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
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

  // Ngoại suy từ điểm (20,20) và (300,220) ra biên (0..320) và (0..240)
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
  tft.fillRect(0, 0, 320, 24, TFT_NAVY);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(TFT_WHITE, TFT_NAVY);
  String ipStr = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  tft.drawString("IP:" + ipStr, 4, 12, 1);

  char st[32];
  snprintf(st, sizeof(st), "JK:%s  %s:%s",
           jkConnected ? "OK" : "--", canBaudLabels[canBaudIdx], canOnline ? "OK" : "--");
  tft.setTextDatum(MR_DATUM);
  tft.setTextColor((canOnline || jkConnected) ? TFT_GREEN : TFT_RED, TFT_NAVY);
  tft.drawString(st, 316, 12, 1);

  // 5 Tab dưới cùng (61px mỗi tab)
  drawBtn(2,   210, 61, 28, currentTab == TAB_MAIN     ? TFT_BLUE : 0x2104, "SAC",  2);
  drawBtn(66,  210, 61, 28, currentTab == TAB_BMS      ? TFT_BLUE : 0x2104, "BMS",  2);
  drawBtn(130, 210, 61, 28, currentTab == TAB_SETTINGS ? TFT_BLUE : 0x2104, "CAI",  2);
  drawBtn(194, 210, 61, 28, currentTab == TAB_HISTORY  ? TFT_BLUE : 0x2104, "CHU",  2);
  drawBtn(258, 210, 60, 28, currentTab == TAB_CAN      ? TFT_BLUE : 0x2104, "CAN",  2);
}

void drawMainDynamic() {
  char buf[48];
  tft.setTextDatum(MC_DATUM);

  tft.fillRect(6,   42, 74, 22, 0x18E3);
  tft.fillRect(84,  42, 74, 22, 0x18E3);
  tft.fillRect(162, 42, 74, 22, 0x18E3);
  tft.fillRect(240, 42, 74, 22, 0x18E3);

  tft.setTextColor(TFT_GREEN, 0x18E3);
  snprintf(buf, sizeof(buf), "%.1fV", actualVoltage); tft.drawString(buf, 43,  53, 2);
  snprintf(buf, sizeof(buf), "%.1fA", actualCurrent); tft.drawString(buf, 121, 53, 2);
  tft.setTextColor(TFT_ORANGE, 0x18E3);
  snprintf(buf, sizeof(buf), "%.0fW", actualPower);   tft.drawString(buf, 199, 53, 2);
  tft.setTextColor(actualTemp >= 60 ? TFT_RED : TFT_WHITE, 0x18E3);
  snprintf(buf, sizeof(buf), "%.1fC", actualTemp);    tft.drawString(buf, 277, 53, 2);

  tft.fillRect(4, 70, 312, 18, TFT_BLACK);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  if (jkConnected) {
    snprintf(buf, sizeof(buf), "Pin:%d%% (%.1fV dV:%.0fmV) | %.0fWh | Q:%d%%",
             jkSoc, jkPackV, jkDeltaMv, sessionWh, fanCurrentPct);
  } else {
    snprintf(buf, sizeof(buf), "Nap:%.2fAh/%.0fWh  TG:%02lu:%02lu  Quat:%d%%",
             sessionAh, sessionWh, (unsigned long)(sessionDuration / 60),
             (unsigned long)(sessionDuration % 60), fanCurrentPct);
  }
  tft.drawString(buf, 6, 79, 1);

  tft.setTextDatum(MC_DATUM);
  tft.fillRect(64, 92, 92, 34, TFT_BLACK);
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  snprintf(buf, sizeof(buf), "%.1fV", setVoltage);
  tft.drawString(buf, 110, 109, 4);

  tft.fillRect(64, 132, 92, 34, TFT_BLACK);
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  snprintf(buf, sizeof(buf), "%.1fA", setCurrent);
  tft.drawString(buf, 110, 149, 4);

  if (isCharging) drawBtn(218, 92, 96, 74, TFT_RED, "DUNG SAC", 2);
  else if (chargeCompleted) drawBtn(218, 92, 96, 74, TFT_DARKGREEN, "DA DAY!", 2);
  else drawBtn(218, 92, 96, 74, TFT_DARKGREEN, "BAT SAC", 2);

  tft.fillRect(4, 174, 312, 26, TFT_BLACK);
  tft.setTextDatum(MC_DATUM);
  if (chargeCompleted) {
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    tft.drawString("SAC DAY - DA TU DONG NGAT NGO RA", 160, 187, 2);
  } else if (isCharging) {
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    snprintf(buf, sizeof(buf), "DANG SAC (Tu ngat: %s %.1fA)", autoCutoffEn ? "ON" : "OFF", cutoffCurrent);
    tft.drawString(buf, 160, 187, 1);
  } else {
    tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    tft.drawString("SAN SANG - BAM 'BAT SAC' DE CHAY", 160, 187, 1);
  }
}

void drawBmsDynamic() {
  char buf[52];
  tft.fillRect(4, 58, 312, 148, TFT_BLACK);

  if (!jkConnected) {
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.drawString("Chua ket noi JK BMS qua Bluetooth", 160, 112, 2);
    tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    tft.drawString("Bam nut 'QUET BLE' o tren de tim pin", 160, 138, 1);
    return;
  }

  // Hàng tổng quan pin: SOC, Áp, Dòng, Lệch áp
  tft.fillRoundRect(4, 60, 312, 42, 5, 0x18E3);
  tft.setTextDatum(ML_DATUM);
  uint16_t socCol = (jkSoc >= 50) ? TFT_GREEN : (jkSoc >= 20 ? TFT_YELLOW : TFT_RED);
  tft.setTextColor(socCol, 0x18E3);
  snprintf(buf, sizeof(buf), "%d%%", jkSoc);
  tft.drawString(buf, 10, 81, 4);

  tft.setTextColor(TFT_WHITE, 0x18E3);
  snprintf(buf, sizeof(buf), "%.2fV  %.1fA  dV:%.0fmV", jkPackV, jkPackI, jkDeltaMv);
  tft.drawString(buf, 86, 71, 2);

  tft.setTextColor(TFT_CYAN, 0x18E3);
  snprintf(buf, sizeof(buf), "MOS:%.0fC T1:%.0fC Bal:%.1fA %s%s",
           jkMosTemp, jkTemp1, jkBalI, jkChgMos ? "C+" : "C-", jkDisMos ? "D+" : "D-");
  tft.drawString(buf, 86, 91, 1);

  // Lưới điện áp tối đa 16 cell (4 cột x 4 hàng)
  int showCells = min((int)jkCellCount, 16);
  for (int i = 0; i < showCells; i++) {
    int col = i % 4;
    int row = i / 4;
    int x = 6 + col * 78;
    int y = 112 + row * 22;

    uint16_t cCol = TFT_WHITE;
    if ((i + 1) == jkMaxIdx) cCol = TFT_RED;
    else if ((i + 1) == jkMinIdx) cCol = TFT_CYAN;

    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(cCol, TFT_BLACK);
    snprintf(buf, sizeof(buf), "%02d:%.3f", i + 1, jkCells[i]);
    tft.drawString(buf, x, y, 1);
  }
  jkDataDirty = false;
}

void drawBmsTab() {
  tft.fillRect(0, 24, 320, 184, TFT_BLACK);
  drawBtn(4,   28, 86,  26, TFT_BLUE,   "QUET BLE", 1);
  char swLbl[24];
  if (savedBmsCount > 0 && activeBmsIdx >= 0 && activeBmsIdx < savedBmsCount) {
    snprintf(swLbl, sizeof(swLbl), "PIN %d/%d", activeBmsIdx + 1, savedBmsCount);
  } else {
    snprintf(swLbl, sizeof(swLbl), "DOI BMS (%d)", savedBmsCount);
  }
  drawBtn(94,  28, 128, 26, jkConnected ? TFT_DARKGREEN : 0x79E0, swLbl, 1);
  drawBtn(226, 28, 90,  26, TFT_PURPLE, jk32sMode ? "MOD:32S" : "MOD:24S", 1);
  drawBmsDynamic();
}

void drawSettingsTab() {
  tft.fillRect(0, 24, 320, 184, TFT_BLACK);
  char buf[32];

  // Hàng 1: Preset pin nhanh
  drawBtn(6,   28, 100, 26, 0x03EF, "13S 54.6V", 1);
  drawBtn(110, 28, 100, 26, 0x03EF, "14S 58.5V", 1);
  drawBtn(214, 28, 100, 26, 0x03EF, "16S 58.4V", 1);

  // Hàng 2: Dòng cắt tự ngắt
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  snprintf(buf, sizeof(buf), "Cat day: %.1fA", cutoffCurrent);
  tft.drawString(buf, 8, 72, 2);
  drawBtn(168, 59, 42, 26, TFT_DARKGREY, "-", 2);
  drawBtn(214, 59, 42, 26, TFT_DARKGREY, "+", 2);
  drawBtn(260, 59, 54, 26, autoCutoffEn ? TFT_DARKGREEN : TFT_RED, autoCutoffEn ? "ON" : "OFF", 2);

  // Hàng 3: Tốc độ quạt
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  snprintf(buf, sizeof(buf), "Quat:%s %d%%", fanAutoMode ? "AUTO" : "TAY", fanCurrentPct);
  tft.drawString(buf, 8, 104, 2);
  drawBtn(168, 91, 42, 26, TFT_DARKGREY, "-", 2);
  drawBtn(214, 91, 42, 26, TFT_DARKGREY, "+", 2);
  drawBtn(260, 91, 54, 26, fanAutoMode ? TFT_BLUE : TFT_DARKGREY, fanAutoMode ? "AUTO" : "MAN", 1);

  // Hàng 4: Đổi Baud CAN & Hẹn giờ nghỉ màn hình
  char canBtn[16], slpBtn[16];
  snprintf(canBtn, sizeof(canBtn), "CAN: %s", canBaudLabels[canBaudIdx]);
  snprintf(slpBtn, sizeof(slpBtn), "NGHI: %s", sleepLabels[sleepPresetIdx]);
  drawBtn(6,   125, 150, 28, TFT_PURPLE, canBtn, 2);
  drawBtn(164, 125, 150, 28, 0x79E0,     slpBtn, 2);

  // Hàng 5: Cân cảm ứng | Tắt màn | Update OTA | Lưu Flash
  drawBtn(4,   164, 74, 32, TFT_BLUE,      "CAN CAM", 1);
  drawBtn(82,  164, 74, 32, TFT_RED,       "TAT MAN", 1);
  drawBtn(160, 164, 74, 32, TFT_ORANGE,    "OTA",     2);
  drawBtn(238, 164, 78, 32, TFT_DARKGREEN, "LUU",     2);
}

void drawHistoryTab() {
  tft.fillRect(0, 24, 320, 184, TFT_BLACK);
  char buf[48];
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  snprintf(buf, sizeof(buf), "Tong chu ky: %lu   Tong: %.2f kWh", (unsigned long)totalCycles, totalKwh);
  tft.drawString(buf, 8, 38, 2);
  tft.drawFastHLine(6, 54, 308, TFT_DARKGREY);

  if (historyCount == 0) {
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString("Chua co lich su chu ky sac", 160, 112, 2);
  } else {
    for (int i = 0; i < historyCount; i++) {
      int y = 66 + i * 20;
      snprintf(buf, sizeof(buf), "#%lu: %.1fAh | %.0fWh | %lup | %s",
               (unsigned long)history[i].cycleNo, history[i].ah, history[i].wh,
               (unsigned long)(history[i].durationSec / 60),
               history[i].fullCutoff ? "DAY" : "DUNG");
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
    tft.drawString("Dang cho khung CAN... (thu DOI BAUD)", 160, 128, 1);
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
void handleTouch() {
  if (!ts.tirqTouched() || !ts.touched()) return;
  if (millis() - lastTouchTime < 220) return;
  lastTouchTime = millis();
  lastActivityMs = millis();

  // Nếu màn hình đang tắt nghỉ -> chạm lần đầu chỉ bật sáng lại, không bấm nhầm nút
  if (screenAsleep) {
    setScreenPower(true);
    renderCurrentTab();
    return;
  }

  TS_Point p = ts.getPoint();
  int x = constrain(map(p.x, touchX1, touchX2, 0, 320), 0, 319);
  int y = constrain(map(p.y, touchY1, touchY2, 0, 240), 0, 239);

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
    if (x >= 8 && x <= 58 && y >= 92 && y <= 126)       setVoltage = max(42.0f, setVoltage - 0.5f);
    else if (x >= 162 && x <= 212 && y >= 92 && y <= 126) setVoltage = min(58.5f, setVoltage + 0.5f);
    else if (x >= 8 && x <= 58 && y >= 132 && y <= 166)   setCurrent = max(5.0f,  setCurrent - 1.0f);
    else if (x >= 162 && x <= 212 && y >= 132 && y <= 166)setCurrent = min(75.0f, setCurrent + 1.0f);
    else if (x >= 218 && x <= 314 && y >= 92 && y <= 166) {
      if (isCharging) stopCharging(false);
      else startCharging();
    }
    if (isCharging) sendZteVoltageCurrent(setVoltage, setCurrent, false);
    drawMainDynamic();
  }
  else if (currentTab == TAB_BMS) {
    if (y >= 28 && y <= 54) {
      if (x <= 90) {
        drawBtn(4, 28, 86, 26, TFT_ORANGE, "DANG QUET...", 1);
        jkNeedScan = true;
      } else if (x <= 222) {
        if (savedBmsCount > 0) {
          int nextIdx = (activeBmsIdx + 1) % savedBmsCount;
          drawBtn(94, 28, 128, 26, TFT_ORANGE, "DANG KET NOI...", 1);
          reqSwitchBms = nextIdx;
        }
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
    if (y >= 28 && y <= 54) {
      if (x <= 106)      { setVoltage = 54.6f; setCurrent = 15.0f; }
      else if (x <= 210) { setVoltage = 58.5f; setCurrent = 15.0f; }
      else               { setVoltage = 58.4f; setCurrent = 20.0f; }
      saveSettings();
      currentTab = TAB_MAIN;
      renderCurrentTab();
      return;
    }
    if (y >= 59 && y <= 85) {
      if (x >= 168 && x <= 210)      cutoffCurrent = max(0.5f, cutoffCurrent - 0.5f);
      else if (x >= 214 && x <= 256) cutoffCurrent = min(10.0f, cutoffCurrent + 0.5f);
      else if (x >= 260)             autoCutoffEn = !autoCutoffEn;
      drawSettingsTab();
    } else if (y >= 91 && y <= 117) {
      if (x >= 168 && x <= 210)      { fanAutoMode = false; fanManualPct = max(0, fanManualPct - 10); }
      else if (x >= 214 && x <= 256) { fanAutoMode = false; fanManualPct = min(100, fanManualPct + 10); }
      else if (x >= 260)             fanAutoMode = !fanAutoMode;
      updateFanSpeed();
      drawSettingsTab();
    } else if (y >= 125 && y <= 153) {
      if (x <= 158) {
        initCAN((canBaudIdx + 1) % 3);
        saveSettings();
        drawHeaderAndTabs();
        drawSettingsTab();
      } else {
        sleepPresetIdx = (sleepPresetIdx + 1) % 5;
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
          delay(1200);
          drawSettingsTab();
        } else {
          drawBtn(160, 164, 74, 32, TFT_BLUE, "OTA...", 1);
          otaUrl = String(DEFAULT_OTA_URL);
          otaPending = true;
        }
      } else {
        saveSettings();
        drawBtn(238, 164, 78, 32, TFT_BLUE, "OK!", 2);
        delay(300);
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

// ================= WEB UI (SẠC + JK BMS + CAN LOG) =================
const char WEB_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>ZXD4000 + JK BMS Smart Charger</title>
<style>
  body{font-family:sans-serif;background:#111827;color:#f3f4f6;margin:0;padding:12px;max-width:520px;margin:auto}
  .card{background:#1f2937;border-radius:12px;padding:14px;margin-bottom:12px}
  .grid{display:grid;grid-template-columns:1fr 1fr;gap:10px}
  .cells{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-top:8px;font-size:12px}
  .cell{background:#0f172a;padding:6px;border-radius:6px;text-align:center}
  .val{font-size:21px;font-weight:bold;color:#34d399}
  .lbl{font-size:12px;color:#9ca3af}
  button{padding:10px 12px;border:none;border-radius:8px;font-weight:bold;cursor:pointer;color:#fff;background:#2563eb}
  .btn-on{background:#10b981;width:100%;font-size:16px} .btn-off{background:#ef4444;width:100%;font-size:16px}
  input,select{width:100%;padding:8px;border-radius:6px;border:1px solid #374151;background:#111827;color:#fff;box-sizing:border-box}
  .row{display:flex;gap:8px;align-items:center;margin-top:8px}
  pre{background:#0b1120;padding:10px;border-radius:8px;font-size:11px;color:#86efac;overflow-x:auto;margin:6px 0 0;min-height:70px}
</style>
</head>
<body>
  <h3 style="margin:0 0 10px">ZXD4000 + JK BMS <span id="can" style="font-size:12px"></span></h3>
  <div class="card grid">
    <div><div class="lbl">NGUỒN ZXD4000</div><div class="val" id="v">0.0V · 0.0A</div></div>
    <div><div class="lbl">CÔNG SUẤT / NHIỆT</div><div class="val" style="color:#fbbf24" id="w">0W · 0°C</div></div>
    <div><div class="lbl">ĐÃ NẠP PHIÊN NÀY</div><div id="e">0.00 Ah / 0 Wh</div></div>
    <div><div class="lbl">TỔNG CHU KỲ</div><div id="c">0 chu kỳ</div></div>
  </div>
  <div class="card">
    <div style="display:flex;justify-content:space-between;align-items:center">
      <strong>JK BMS Bluetooth (<span id="bmsSt">Chưa nối</span>)</strong>
      <button id="btnScanBle" style="padding:6px 10px;font-size:12px" onclick="scanBms()">Quét tìm BLE</button>
    </div>
    <div id="savedBmsBox" style="margin-top:8px"></div>
    <div class="row"><input id="inBmsName" type="text" placeholder="Tên pin (vd: Pin 1)" style="flex:1"><input id="inMac" type="text" placeholder="MAC (C8:47:8C:...)" style="flex:1.4"><button style="white-space:nowrap;background:#0284c7" onclick="connectManualMac()">Lưu &amp; Nối</button></div>
    <div id="bleListBox" style="margin-top:8px"></div>
    <div class="grid" style="margin-top:8px">
      <div><div class="lbl">PIN (SOC / ÁP / DÒNG)</div><div class="val" style="color:#38bdf8" id="bmsMain">--%</div></div>
      <div><div class="lbl">LỆCH ÁP / MOS TEMP</div><div class="val" style="color:#a78bfa" id="bmsSub">-- mV</div></div>
    </div>
    <div class="cells" id="cellGrid"></div>
  </div>
  <div class="card">
    <button id="pwrBtn" class="btn-on" onclick="toggleCharge()">BẬT SẠC</button>
    <div id="st" style="text-align:center;margin-top:6px;font-size:13px;color:#fbbf24"></div>
  </div>
  <div class="card">
    <div class="lbl">Điện áp (42–58.5V), Dòng (5–75A) & Tốc độ CAN</div>
    <div class="row">
      <input id="inV" type="number" step="0.1" min="42" max="58.5" value="54.6">
      <input id="inI" type="number" step="0.5" min="5" max="75" value="15">
      <select id="inBaud"><option value="0">500 kbps</option><option value="1">125 kbps</option><option value="2">250 kbps</option></select>
    </div>
    <div class="row">
      <div style="flex:1"><div class="lbl">Dòng cắt đầy (A)</div><input id="inCut" type="number" step="0.5" min="0.5" max="10" value="1.5"></div>
      <div style="flex:1"><div class="lbl">Quạt tay (%) <span id="fLbl">50%</span></div><input id="inFan" type="range" min="0" max="100" value="50" oninput="fLbl.innerText=this.value+'%'"></div>
    </div>
    <div class="row">
      <label><input type="checkbox" id="chkCut" checked> Tự ngắt đầy</label>
      <label><input type="checkbox" id="chkFan" checked> Quạt Auto</label>
    </div>
    <div class="row">
      <div style="flex:1"><div class="lbl">Tự tắt màn hình</div><select id="inSlp"><option value="0">Luôn sáng</option><option value="1">30 giây</option><option value="2">1 phút</option><option value="3">2 phút</option><option value="4">5 phút</option></select></div>
      <div style="flex:1"><div class="lbl">Màn hình 2.8"</div><button style="width:100%;background:#6366f1" onclick="toggleScr()">BẬT / TẮT MÀN</button></div>
    </div>
    <div class="row"><button style="width:100%" onclick="applyCfg()">ÁP DỤNG & LƯU FLASH</button></div>
    <div class="row">
      <button style="flex:1;background:#4b5563" onclick="preset(54.6,15)">13S (54.6V)</button>
      <button style="flex:1;background:#4b5563" onclick="preset(58.5,15)">14S (58.5V)</button>
      <button style="flex:1;background:#4b5563" onclick="preset(58.4,20)">16S LFP</button>
    </div>
  </div>
  <div class="card">
    <div class="lbl">Khung CAN thô gần nhất</div>
    <pre id="canLog">Đang chờ tín hiệu CAN...</pre>
  </div>
  <div class="card">
    <div class="lbl">Điều khiển từ xa qua 4G (MQTT Cloud)</div>
    <div class="row"><input id="inMkey" type="text" placeholder="Mã bí mật thiết bị (vd: zxd4000_vanbinh1810)"></div>
    <div class="row"><button style="width:100%;background:#0284c7" onclick="saveMqtt()">LƯU MÃ TỪ XA</button></div>
  </div>
  <div class="card">
    <div class="lbl">Cấu hình Wi-Fi nhà (tự lưu Flash)</div>
    <div class="row"><input id="wSsid" type="text" placeholder="Tên Wi-Fi"><input id="wPass" type="password" placeholder="Mật khẩu"></div>
    <div class="row"><button style="width:100%;background:#059669" onclick="saveWifi()">LƯU WI-FI & KHỞI ĐỘNG LẠI</button></div>
  </div>
  <div class="card">
    <div class="lbl">Cập nhật OTA — Bản <b id="fwVer">v2.7</b> · RAM trống: <b id="ramKb">--</b> KB · Phân vùng OTA: <b id="otaSt">--</b></div>
    <div class="row"><input id="otaIn" type="text" placeholder="Link firmware.bin"></div>
    <div class="row"><button style="width:100%;background:#d97706" onclick="startOta()">☁️ CẬP NHẬT ONLINE TỪ GITHUB</button></div>
    <div class="lbl" style="margin-top:10px">Hoặc nạp trực tiếp file firmware.bin từ máy (không cần HTTPS):</div>
    <form method="POST" action="/api/upload_ota" enctype="multipart/form-data" class="row">
      <input type="file" name="update" accept=".bin" required>
      <button type="submit" style="white-space:nowrap;background:#7c3aed">Nạp .bin</button>
    </form>
  </div>
<script>
let charging = false, firstLoad = true;
async function poll(){
  try{
    let d = await (await fetch('/api/status')).json();
    v.innerText = d.v.toFixed(1)+'V · '+d.i.toFixed(1)+'A';
    w.innerText = Math.round(d.w)+'W · '+d.t.toFixed(1)+'°C';
    e.innerText = d.ah.toFixed(2)+' Ah / '+Math.round(d.wh)+' Wh';
    c.innerText = d.cyc+' chu kỳ ('+d.kwh.toFixed(2)+' kWh)';
    can.innerText = (d.can ? '● CAN OK ' : '● MẤT CAN ') + '(' + d.baudLbl + ')';
    can.style.color = d.can ? '#34d399' : '#ef4444';
    charging = d.chg;
    pwrBtn.className = charging ? 'btn-off' : 'btn-on';
    pwrBtn.innerText = charging ? 'DỪNG SẠC' : 'BẬT SẠC';
    st.innerText = d.full ? 'ĐÃ SẠC ĐẦY & TỰ NGẮT!' : (charging ? 'Đang sạc...' : 'Đang tạm dừng');
    bmsSt.innerText = d.jk ? 'Đã kết nối' : 'Chưa nối';
    if(d.jk){
      bmsMain.innerText = d.soc+'% · '+d.bv.toFixed(2)+'V · '+d.bi.toFixed(1)+'A';
      bmsSub.innerText = Math.round(d.dv)+'mV · '+d.bmt.toFixed(0)+'°C';
      let html='';
      d.cells.forEach((cv,idx)=>{ html += `<div class="cell">C${idx+1}<br><b>${cv.toFixed(3)}V</b></div>`; });
      cellGrid.innerHTML = html;
    }
    if(firstLoad){
      firstLoad = false;
      inV.value = d.setV; inI.value = d.setI; inCut.value = d.cutI;
      inFan.value = d.fanMan; fLbl.innerText = d.fanMan+'%';
      chkCut.checked = d.autoCut; chkFan.checked = d.fanAuto;
      inBaud.value = d.baud;
      inSlp.value = d.slp;
      otaIn.value = d.otaUrl;
      fwVer.innerText = d.ver;
      inMkey.value = d.mKey;
    }
    ramKb.innerText = d.ram;
    otaSt.innerText = d.otaOk ? 'OK' : 'CHUA CO (Nap USB 1 lan)';
    let txt = await (await fetch('/api/canlog')).text();
    if(txt.trim()) canLog.innerText = txt;
  }catch(err){}
}
async function toggleCharge(){ await fetch('/api/power?on='+(charging?0:1)); poll(); }
async function toggleScr(){ await fetch('/api/screen'); }
async function scanBms(){
  btnScanBle.disabled = true;
  btnScanBle.innerText = 'Đang quét...';
  bleListBox.innerHTML = '<div class="lbl">Đang quét Bluetooth 5 giây (không bị ngắt Wi-Fi)...</div>';
  try{
    await fetch('/api/ble_scan');
    setTimeout(async () => {
      try{
        let r = await (await fetch('/api/ble_list')).json();
        if(!r.list || !r.list.length){
          bleListBox.innerHTML = '<div class="lbl" style="color:#f87171">Chưa thấy thiết bị BLE nào. Hãy tắt hẳn app JK trên điện thoại hoặc nhập tay địa chỉ MAC ở ô trên!</div>';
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
      btnScanBle.innerText = 'Quét tìm BLE';
    }, 6200);
  }catch(e){
    bleListBox.innerHTML = '<div class="lbl" style="color:#f87171">Lỗi gửi lệnh quét!</div>';
    btnScanBle.disabled = false;
    btnScanBle.innerText = 'Quét tìm BLE';
  }
}
function connectManualMac(){
  let m = inMac.value.trim().toUpperCase();
  let nm = inBmsName.value.trim() || ('Pin_' + m.slice(-5));
  if(m.length < 17) return alert('Nhập đúng định dạng MAC 17 ký tự, ví dụ: C8:47:8C:12:34:56');
  connectBle(m, 0, encodeURIComponent(nm));
}
async function loadSavedBms(){
  try{
    let r = await (await fetch('/api/bms_saved')).json();
    if(!r.items || !r.items.length){
      savedBmsBox.innerHTML = '<div class="lbl">Chưa lưu BMS nào — hãy Quét tìm BLE hoặc nhập MAC bên dưới.</div>';
      return;
    }
    let h = '<div class="lbl">Chọn từng BMS đã lưu để kết nối:</div>';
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
  bleListBox.innerHTML = '<div class="lbl" style="color:#fbbf24">Đang chuyển kết nối sang BMS #' + (idx+1) + '...</div>';
  let res = await (await fetch('/api/bms_select?idx=' + idx)).text();
  bleListBox.innerHTML = '<div class="lbl" style="color:' + (res==='OK'?'#34d399':'#f87171') + '">' + (res==='OK'?'Đã chuyển kết nối thành công!':res) + '</div>';
  loadSavedBms(); poll();
}
async function delSavedBms(idx){
  if(!confirm('Xóa BMS này khỏi danh sách đã lưu?')) return;
  await fetch('/api/bms_del?idx=' + idx);
  loadSavedBms();
}
async function connectBle(mac, type, name){
  bleListBox.innerHTML = '<div class="lbl" style="color:#fbbf24">Đang kết nối tới ' + mac + '...</div>';
  let res = await (await fetch(`/api/ble_connect?mac=${encodeURIComponent(mac)}&type=${type}&name=${name}`)).text();
  if(res === 'OK'){
    bleListBox.innerHTML = '<div class="lbl" style="color:#34d399">Đã kết nối thành công & lưu MAC vào Flash!</div>';
    loadSavedBms(); poll();
  } else {
    bleListBox.innerHTML = '<div class="lbl" style="color:#f87171">' + res + '</div>';
  }
}
async function applyCfg(){
  let q = `v=${inV.value}&i=${inI.value}&cut=${inCut.value}&ac=${chkCut.checked?1:0}&fa=${chkFan.checked?1:0}&fp=${inFan.value}&b=${inBaud.value}&slp=${inSlp.value}`;
  await fetch('/api/set?'+q); alert('Đã lưu cài đặt!'); poll();
}
function preset(vv,ii){ inV.value=vv; inI.value=ii; applyCfg(); }
async function startOta(){
  if(!confirm('Bắt đầu tải firmware mới từ GitHub và tự khởi động lại? (Yêu cầu ESP32 đã kết nối Wi-Fi nhà có Internet)')) return;
  let r = await (await fetch('/api/ota?url='+encodeURIComponent(otaIn.value))).text();
  alert(r === 'OK' ? 'ESP32 đang tải & cập nhật (mất ~30 giây). Vui lòng đợi tự khởi động lại!' : r);
}
async function saveMqtt(){
  if(!inMkey.value) return alert('Nhập mã thiết bị!');
  await fetch('/api/mqtt?k='+encodeURIComponent(inMkey.value));
  alert('Đã lưu mã điều khiển từ xa!');
}
async function saveWifi(){
  if(!wSsid.value) return alert('Nhập tên Wi-Fi!');
  await fetch('/api/wifi?s='+encodeURIComponent(wSsid.value)+'&p='+encodeURIComponent(wPass.value));
  alert('Đã lưu Wi-Fi! ESP32 đang khởi động lại...');
}
setInterval(poll, 1200); poll(); loadSavedBms();
</script>
</body></html>
)rawliteral";


String buildStatusJson() {
  String cellsJson = "[";
  int n = min((int)jkCellCount, 16);
  for (int i = 0; i < n; i++) {
    if (i > 0) cellsJson += ",";
    cellsJson += String(jkCells[i], 3);
  }
  cellsJson += "]";

  char head[660];
  snprintf(head, sizeof(head),
    "{\"v\":%.1f,\"i\":%.1f,\"w\":%.1f,\"t\":%.1f,\"ah\":%.2f,\"wh\":%.1f,"
    "\"cyc\":%lu,\"kwh\":%.2f,\"can\":%s,\"chg\":%s,\"full\":%s,"
    "\"setV\":%.1f,\"setI\":%.1f,\"cutI\":%.1f,\"autoCut\":%s,"
    "\"fan\":%d,\"fanAuto\":%s,\"fanMan\":%d,\"baud\":%d,\"baudLbl\":\"%s\","
    "\"jk\":%s,\"soc\":%d,\"bv\":%.2f,\"bi\":%.1f,\"dv\":%.0f,\"bmt\":%.1f,"
    "\"slp\":%d,\"ver\":\"%s\",\"otaUrl\":\"%s\",\"mKey\":\"%s\",\"mOk\":%s,\"cells\":",
    actualVoltage, actualCurrent, actualPower, actualTemp, sessionAh, sessionWh,
    (unsigned long)totalCycles, totalKwh,
    canOnline ? "true" : "false", isCharging ? "true" : "false",
    chargeCompleted ? "true" : "false",
    setVoltage, setCurrent, cutoffCurrent, autoCutoffEn ? "true" : "false",
    fanCurrentPct, fanAutoMode ? "true" : "false", fanManualPct,
    canBaudIdx, canBaudLabels[canBaudIdx],
    jkConnected ? "true" : "false", jkSoc, jkPackV, jkPackI, jkDeltaMv, jkMosTemp,
    sleepPresetIdx, FW_VERSION, DEFAULT_OTA_URL, mqttKey.c_str(), mqttOnline ? "true" : "false", (unsigned)(ESP.getFreeHeap() / 1024), (esp_ota_get_next_update_partition(NULL) != NULL) ? "true" : "false"
  );
  return String(head) + cellsJson + "}";
}

// ================= MQTT CALLBACK & RECONNECT =================
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String msg;
  msg.reserve(length + 1);
  for (unsigned int i = 0; i < length; i++) msg += (char)payload[i];
  msg.trim();

  if (msg == "power=1") {
    startCharging();
    if (!screenAsleep) renderCurrentTab();
  } else if (msg == "power=0") {
    stopCharging(false);
    if (!screenAsleep) renderCurrentTab();
  } else if (msg == "screen=toggle") {
    setScreenPower(screenAsleep);
    if (!screenAsleep) renderCurrentTab();
  } else if (msg == "ble_scan") {
    jkNeedScan = true;
  } else if (msg == "ota=1") {
    otaUrl = String(DEFAULT_OTA_URL);
    otaPending = true;
  } else if (msg.startsWith("set=")) {
    // Format: set=V,I,cutI,autoCut,fanAuto,fanMan
    String s = msg.substring(4);
    float vals[6] = { setVoltage, setCurrent, cutoffCurrent, autoCutoffEn ? 1.0f : 0.0f, fanAutoMode ? 1.0f : 0.0f, (float)fanManualPct };
    int idx = 0, start = 0;
    for (int i = 0; i <= (int)s.length() && idx < 6; i++) {
      if (i == (int)s.length() || s[i] == ',') {
        vals[idx++] = s.substring(start, i).toFloat();
        start = i + 1;
      }
    }
    setVoltage    = constrain(vals[0], 42.0f, 58.5f);
    setCurrent    = constrain(vals[1], 5.0f, 75.0f);
    cutoffCurrent = constrain(vals[2], 0.5f, 10.0f);
    autoCutoffEn  = (vals[3] >= 0.5f);
    fanAutoMode   = (vals[4] >= 0.5f);
    fanManualPct  = constrain((int)vals[5], 0, 100);
    saveSettings();
    updateFanSpeed();
    if (isCharging) sendZteVoltageCurrent(setVoltage, setCurrent, false);
    if (!screenAsleep) renderCurrentTab();
  }
}

void handleMqttLoop() {
  if (WiFi.status() != WL_CONNECTED || mqttHost.length() < 3 || mqttKey.length() < 3) {
    mqttOnline = false;
    return;
  }
  if (!mqttClient.connected()) {
    mqttOnline = false;
    if (millis() - lastMqttRetry >= 5000) {
      lastMqttRetry = millis();
      mqttClient.setServer(mqttHost.c_str(), mqttPort);
      mqttClient.setCallback(mqttCallback);
      String cid = "ZXD4000_" + String((uint32_t)ESP.getEfuseMac(), HEX);
      bool ok = (mqttUser.length() > 0)
        ? mqttClient.connect(cid.c_str(), mqttUser.c_str(), mqttPass.c_str())
        : mqttClient.connect(cid.c_str());
      if (ok) {
        mqttOnline = true;
        String cmdTopic = "zxd4000/" + mqttKey + "/cmd";
        mqttClient.subscribe(cmdTopic.c_str());
      }
    }
  } else {
    mqttOnline = true;
    mqttClient.loop();
    if (millis() - lastMqttPub >= 2000) {
      lastMqttPub = millis();
      String stTopic = "zxd4000/" + mqttKey + "/status";
      String payload = buildStatusJson();
      mqttClient.publish(stTopic.c_str(), payload.c_str());
    }
  }
}

void initWebServer() {
  if (wifiSsid.length() > 0) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 8000) delay(250);
  }
  if (WiFi.status() != WL_CONNECTED) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
  }

  server.on("/", []() { server.send_P(200, "text/html", WEB_HTML); });

  server.on("/api/status", []() {
    server.send(200, "application/json", buildStatusJson());
  });

  server.on("/api/screen", []() {
    setScreenPower(screenAsleep);
    if (!screenAsleep) renderCurrentTab();
    server.send(200, "text/plain", screenAsleep ? "OFF" : "ON");
  });

  server.on("/api/ble_scan", []() {
    bleScanReqWeb = true;
    server.send(200, "text/plain", "STARTED");
  });

  server.on("/api/ble_list", []() {
    String json = "{\"running\":" + String(bleScanRunning ? "true" : "false") + ",\"list\":[";
    for (int i = 0; i < bleListCount; i++) {
      if (i > 0) json += ",";
      String safeName = bleList[i].name;
      safeName.replace("\"", "");
      safeName.replace("\\", "");
      json += "{\"name\":\"" + safeName + "\",\"mac\":\"" + bleList[i].mac +
              "\",\"type\":" + String(bleList[i].addrType) +
              ",\"rssi\":" + String(bleList[i].rssi) +
              ",\"jk\":" + String(bleList[i].isJk ? "true" : "false") + "}";
    }
    json += "]}";
    server.send(200, "application/json", json);
  });

  server.on("/api/bms_saved", []() {
    String j = "{\"active\":" + String(activeBmsIdx) + ",\"connected\":" + String(jkConnected ? "true" : "false") + ",\"items\":[";
    for (int i = 0; i < savedBmsCount; i++) {
      if (i > 0) j += ",";
      String sn = String(savedBms[i].name); sn.replace("\"", "");
      j += "{\"name\":\"" + sn + "\",\"mac\":\"" + String(savedBms[i].mac) +
           "\",\"type\":" + String(savedBms[i].addrType) +
           ",\"is32s\":" + String(savedBms[i].is32s ? "true" : "false") + "}";
    }
    j += "]}";
    server.send(200, "application/json", j);
  });

  server.on("/api/bms_select", []() {
    int idx = server.hasArg("idx") ? server.arg("idx").toInt() : -1;
    if (idx < 0 || idx >= savedBmsCount) { server.send(400, "text/plain", "FAIL: Sai vi tri BMS"); return; }
    activeBmsIdx = idx;
    jkMac        = String(savedBms[idx].mac);
    jkAddrType   = savedBms[idx].addrType;
    jkName       = String(savedBms[idx].name);
    jk32sMode    = savedBms[idx].is32s;
    saveJkMac();
    persistSavedBms();
    bool ok = connectJkBmsByMac(jkMac, jkAddrType);
    drawHeaderAndTabs();
    if (!screenAsleep && currentTab == TAB_BMS) drawBmsTab();
    server.send(200, "text/plain", ok ? "OK" : ("FAIL: " + jkLastErr));
  });

  server.on("/api/bms_del", []() {
    int idx = server.hasArg("idx") ? server.arg("idx").toInt() : -1;
    deleteSavedBms(idx);
    if (!screenAsleep && currentTab == TAB_BMS) drawBmsTab();
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/ble_connect", []() {
    if (!server.hasArg("mac")) { server.send(400, "text/plain", "FAIL"); return; }
    jkMac      = server.arg("mac");
    jkAddrType = server.hasArg("type") ? (uint8_t)server.arg("type").toInt() : 0;
    jkName     = server.hasArg("name") ? server.arg("name") : jkMac;
    saveJkMac();
    upsertSavedBms(jkName, jkMac, jkAddrType, jk32sMode);
    bool ok = connectJkBmsByMac(jkMac, jkAddrType);
    drawHeaderAndTabs();
    if (!screenAsleep && currentTab == TAB_BMS) drawBmsTab();
    server.send(200, "text/plain", ok ? "OK" : ("FAIL: " + jkLastErr));
  });

  server.on("/api/canlog", []() {
    String out = "";
    char line[60];
    for (int i = 0; i < canLogCount; i++) {
      int pos = snprintf(line, sizeof(line), "0x%08lX [%d]:", (unsigned long)canLogs[i].id, canLogs[i].dlc);
      for (int b = 0; b < canLogs[i].dlc; b++) pos += snprintf(line + pos, sizeof(line) - pos, " %02X", canLogs[i].data[b]);
      out += String(line) + "\n";
    }
    server.send(200, "text/plain", out);
  });

  server.on("/api/power", []() {
    if (server.arg("on") == "1") startCharging();
    else stopCharging(false);
    renderCurrentTab();
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/set", []() {
    if (server.hasArg("v"))   setVoltage    = constrain(server.arg("v").toFloat(), 42.0f, 58.5f);
    if (server.hasArg("i"))   setCurrent    = constrain(server.arg("i").toFloat(), 5.0f, 75.0f);
    if (server.hasArg("cut")) cutoffCurrent = constrain(server.arg("cut").toFloat(), 0.5f, 10.0f);
    if (server.hasArg("ac"))  autoCutoffEn  = (server.arg("ac") == "1");
    if (server.hasArg("fa"))  fanAutoMode   = (server.arg("fa") == "1");
    if (server.hasArg("fp"))  fanManualPct  = constrain(server.arg("fp").toInt(), 0, 100);
    if (server.hasArg("slp")) sleepPresetIdx = constrain(server.arg("slp").toInt(), 0, 4);
    if (server.hasArg("b")) {
      int nb = constrain(server.arg("b").toInt(), 0, 2);
      if (nb != canBaudIdx) { initCAN(nb); canLogCount = 0; }
    }
    saveSettings();
    updateFanSpeed();
    if (isCharging) sendZteVoltageCurrent(setVoltage, setCurrent, false);
    renderCurrentTab();
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/upload_ota", HTTP_POST, []() {
    bool ok = !Update.hasError();
    server.send(200, "text/plain", ok ? "OK! Dang khoi dong lai ESP32..." : "LOI NAP FILE .BIN!");
    if (ok) { delay(500); ESP.restart(); }
  }, []() {
    HTTPUpload& upload = server.upload();
    if (upload.status == UPLOAD_FILE_START) {
      if (isCharging) stopCharging(false);
      if (mqttClient.connected()) mqttClient.disconnect();
      if (jkClient && jkClient->isConnected()) jkClient->disconnect();
      Update.begin(UPDATE_SIZE_UNKNOWN);
    } else if (upload.status == UPLOAD_FILE_WRITE) {
      Update.write(upload.buf, upload.currentSize);
    } else if (upload.status == UPLOAD_FILE_END) {
      Update.end(true);
    }
  });

  server.on("/api/ota", []() {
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
    if (server.hasArg("k")) {
      mqttKey = server.arg("k");
      prefs.begin("zxd4000", false);
      prefs.putString("mKey", mqttKey);
      prefs.end();
      if (mqttClient.connected()) mqttClient.disconnect();
      server.send(200, "text/plain", "OK");
    } else server.send(400, "text/plain", "ERR");
  });

  server.on("/api/wifi", []() {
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

  if (isCharging) stopCharging(false);
  else sendZtePowerState(false);

  // Kiểm tra xem mạch đã có phân vùng OTA (min_spiffs.csv) chưa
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

  // Giải phóng tối đa RAM trước khi mở HTTPS SSL tới GitHub
  if (mqttClient.connected()) mqttClient.disconnect();
  server.stop();
  if (jkClient && jkClient->isConnected()) jkClient->disconnect();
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

// ================= SETUP & LOOP =================
void setup() {
  Serial.begin(115200);
  pinMode(TFT_BL_PIN, OUTPUT);
  pinMode(BOOT_BTN_PIN, INPUT_PULLUP);
  setScreenPower(true);

  loadSettingsAndHistory();

  tft.init();
  tft.setRotation(1);
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.drawString("Dang khoi dong Wi-Fi & BLE...", 160, 120, 2);

  touchSPI.begin(XPT2046_CLK, XPT2046_MISO, XPT2046_MOSI, XPT2046_CS);
  ts.begin(touchSPI);
  ts.setRotation(1);

  NimBLEDevice::init("ZXD4000_CYD");
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);
  NimBLEDevice::setMTU(517);

  initFanPWM();
  initCAN(canBaudIdx);
  mqttClient.setBufferSize(1024);
  initWebServer();

  // Không chặn setup() khi kết nối JK BMS; sẽ tự nối lại sau 4 giây trong loop()

  updateFanSpeed();
  renderCurrentTab();
}

void loop() {
  server.handleClient();
  handleMqttLoop();
  if (otaPending) { otaPending = false; delay(300); performOnlineOta(otaUrl); }
  handleTouch();

  // Giữ nút BOOT (IO0) trên mạch 3 giây để vào cân chỉnh cảm ứng bất cứ lúc nào
  if (digitalRead(BOOT_BTN_PIN) == LOW) {
    if (bootHoldStartMs == 0) bootHoldStartMs = millis();
    else if (millis() - bootHoldStartMs >= 3000) {
      bootHoldStartMs = 0;
      runTouchCalibration();
    }
  } else {
    bootHoldStartMs = 0;
  }

  // Tự động tắt đèn nền màn hình tiết kiệm điện khi hết thời gian nghỉ
  if (!screenAsleep && sleepPresets[sleepPresetIdx] > 0) {
    if (millis() - lastActivityMs >= (uint32_t)sleepPresets[sleepPresetIdx] * 1000UL) {
      setScreenPower(false);
    }
  }


  // Tự động kết nối lại JK BMS đã lưu 1 lần sau khi khởi động ổn định 4 giây
  static bool jkAutoTried = false;
  if (!jkAutoTried && millis() > 4000) {
    jkAutoTried = true;
    if (jkMac.length() >= 11 && !jkConnected) {
      connectJkBmsByMac(jkMac, jkAddrType);
      drawHeaderAndTabs();
      if (!screenAsleep && currentTab == TAB_BMS) drawBmsTab();
    }
  }

  // Thực hiện quét danh sách BLE từ Web UI (chạy trong loop, không làm treo HTTP)
  if (bleScanReqWeb) {
    bleScanReqWeb = false;
    scanBleDevicesToList();
  }

  // Chuyển kết nối sang BMS đã lưu khi bấm nút DOI BMS trên màn 2.8"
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
    drawHeaderAndTabs();
    if (!screenAsleep && currentTab == TAB_BMS) drawBmsTab();
  }

  // Thực hiện quét BLE khi người dùng bấm nút QUET BLE
  if (jkNeedScan) {
    jkNeedScan = false;
    scanAndConnectJkBms();
    drawHeaderAndTabs();
    if (currentTab == TAB_BMS) drawBmsTab();
  }

  // Gửi nhắc lệnh 0x96 nếu đã nối BLE nhưng quá 3 giây chưa thấy gói tin cell
  static uint32_t lastJkKick = 0;
  if (jkConnected && jkPackV < 1.0f && millis() - lastJkKick >= 3000) {
    lastJkKick = millis();
    jkSendCmd(0x96);
  }

  // Kiểm tra trạng thái kết nối JK BMS
  if (jkConnected && (!jkClient || !jkClient->isConnected() || millis() - jkLastRxMs > 15000)) {
    jkConnected = false;
    drawHeaderAndTabs();
    if (currentTab == TAB_BMS) drawBmsTab();
  }

  // Cập nhật giao diện BMS khi có dữ liệu mới
  if (!screenAsleep && currentTab == TAB_BMS && jkDataDirty) {
    drawBmsDynamic();
  }

  // Nhận khung CAN ZXD4000
  twai_message_t rxMsg;
  while (canInstalled && twai_receive(&rxMsg, pdMS_TO_TICKS(5)) == ESP_OK) {
    lastRxTime = millis();
    if (!canOnline) { canOnline = true; drawHeaderAndTabs(); }
    pushCanLog(rxMsg);
    decodeZteFrame(rxMsg);
  }
  if (canOnline && millis() - lastRxTime > 3000) { canOnline = false; drawHeaderAndTabs(); }
  if (!screenAsleep && currentTab == TAB_CAN && canLogDirty) drawCanLogList();

  // Chu kỳ 1 giây
  if (millis() - lastTxTime >= 1000) {
    lastTxTime = millis();
    if (isCharging) sendZteVoltageCurrent(setVoltage, setCurrent, false);
    else sendZtePowerState(false);
    pollZteTelemetry();
    updateChargingLogic();
    updateFanSpeed();
    if (!screenAsleep && currentTab == TAB_MAIN) drawMainDynamic();
  }
}