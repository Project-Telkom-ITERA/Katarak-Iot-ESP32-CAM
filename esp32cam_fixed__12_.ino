/*
 * ESP32-CAM — Sistem Kamera dengan Sensor Lingkungan
 * ===================================================
 * Wiring:
 *  I2C  : SDA=GPIO15, SCL=GPIO14
 *  Touch: GPIO2
 *  Flash: GPIO4
 *  LCD  : I2C addr 0x27
 *  BH1750: I2C addr 0x23
 *  RTC  : I2C addr 0x68
 */

#include "esp_camera.h"
#include <Wire.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <LiquidCrystal_I2C.h>
#include <BH1750.h>
#include <RTClib.h>

// ─── PIN I2C & TOUCH ──────────────────────────────────────────
#define I2C_SDA      15
#define I2C_SCL      14
#define TOUCH_PIN    13   // Pindah dari GPIO2 (strapping pin, bermasalah saat boot)
#define FLASH_PIN     4
#define FLASH_FREQ 5000
#define FLASH_RES     8
#define FLASH_BRIGHT 15

// ─── PIN KAMERA AI THINKER ────────────────────────────────────
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// ─── CREDENTIALS ──────────────────────────────────────────────
const char* WIFI_SSID     = "POCO F4";
const char* WIFI_PASSWORD = "12345678";
const char* ML_SERVER_URL = "https://web-production-08f648.up.railway.app/predict";

// ─── OBJECTS ──────────────────────────────────────────────────
LiquidCrystal_I2C lcd(0x27, 16, 2);
BH1750 lightMeter;
RTC_DS3231 rtc;

// ─── STATE ────────────────────────────────────────────────────
bool cameraReady             = false;
bool captureSuccess          = false;
unsigned long lastLCDUpdate  = 0;
unsigned long lastTouchTime  = 0;
const unsigned long DEBOUNCE_MS = 2000;

// ─────────────────────────────────────────────────────────────
// LCD HELPER
// ─────────────────────────────────────────────────────────────
void updateLCD(String line1, String line2) {
  lcd.clear();
  lcd.setCursor(0, 0);
  if (line1.length() > 16) line1 = line1.substring(0, 16);
  lcd.print(line1);
  lcd.setCursor(0, 1);
  if (line2.length() > 16) line2 = line2.substring(0, 16);
  lcd.print(line2);
}

// ─────────────────────────────────────────────────────────────
// TAMPILKAN JAM
// ─────────────────────────────────────────────────────────────
void showClock() {
  DateTime now = rtc.now();
  char timeStr[17];
  char dateStr[17];
  sprintf(timeStr, "Jam: %02d:%02d:%02d", now.hour(), now.minute(), now.second());
  sprintf(dateStr, "%02d/%02d/%04d", now.day(), now.month(), now.year());
  updateLCD(String(timeStr), String(dateStr));
}

// ─────────────────────────────────────────────────────────────
// RECONNECT WIFI
// ─────────────────────────────────────────────────────────────
bool ensureWiFi() {
  if (WiFi.status() == WL_CONNECTED) return true;
  Serial.println("WiFi terputus, reconnect...");
  updateLCD("Reconnect WiFi", "...");
  WiFi.disconnect();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  int retry = 0;
  while (WiFi.status() != WL_CONNECTED && retry < 20) {
    delay(500);
    retry++;
  }
  return WiFi.status() == WL_CONNECTED;
}

// ─────────────────────────────────────────────────────────────
// INIT KAMERA
// ─────────────────────────────────────────────────────────────
bool initCamera() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;
  config.fb_location  = CAMERA_FB_IN_PSRAM;
  config.frame_size   = FRAMESIZE_UXGA;
  config.jpeg_quality = 12;
  config.fb_count     = 1;

  if (psramFound()) {
    Serial.println("PSRAM ditemukan!");
    config.jpeg_quality = 10;
    config.fb_count     = 2;
    config.grab_mode    = CAMERA_GRAB_LATEST;
  } else {
    Serial.println("PSRAM tidak ada, pakai DRAM");
    config.frame_size  = FRAMESIZE_SVGA;
    config.fb_location = CAMERA_FB_IN_DRAM;
  }

  updateLCD("Init cam...", "");
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    char errHex[17];
    sprintf(errHex, "Err:0x%x", (int)err);
    Serial.printf("Camera init gagal: 0x%x\n", err);
    updateLCD("Cam GAGAL!", String(errHex));
    delay(3000);
    return false;
  }
  Serial.println("Camera init OK");

  delay(500);

  sensor_t* s = esp_camera_sensor_get();
  s->set_framesize(s, FRAMESIZE_QVGA);
  s->set_brightness(s, 0);
  s->set_contrast(s, 1);
  s->set_saturation(s, 0);
  s->set_whitebal(s, 1);
  s->set_awb_gain(s, 1);
  s->set_exposure_ctrl(s, 1);
  s->set_gain_ctrl(s, 1);
  s->set_sharpness(s, 2);

  // Test stream
  Serial.println("Test stream...");
  updateLCD("Test stream...", "");
  for (int i = 0; i < 10; i++) {
    camera_fb_t* test = esp_camera_fb_get();
    if (test && test->len > 0) {
      Serial.printf("Stream OK: %d bytes\n", test->len);
      esp_camera_fb_return(test);
      updateLCD("Kamera OK!", "");
      delay(500);
      return true;
    }
    if (test) esp_camera_fb_return(test);
    Serial.printf("Stream test %d/10 null\n", i + 1);
    delay(300);
  }

  Serial.println("Stream gagal!");
  updateLCD("Stream GAGAL!", "Cek kabel cam");
  delay(3000);
  return false;
}

// ─────────────────────────────────────────────────────────────
// AMBIL FOTO & KIRIM KE SERVER
// ─────────────────────────────────────────────────────────────
bool captureAndSend() {
  Serial.println("=== Mulai capture ===");
  captureSuccess = false;

  // Flash ON
  ledcWrite(FLASH_PIN, FLASH_BRIGHT);
  delay(100);

  // Ambil foto dengan retry
  camera_fb_t* fb = nullptr;
  for (int i = 0; i < 3; i++) {
    fb = esp_camera_fb_get();
    if (fb && fb->len > 0) break;
    if (fb) esp_camera_fb_return(fb);
    fb = nullptr;
    Serial.printf("fb_get retry %d/3\n", i + 1);
    delay(300);
  }
  ledcWrite(FLASH_PIN, 0);

  if (!fb) {
    Serial.println("GAGAL: fb null setelah 3x retry");
    updateLCD("Foto GAGAL!", "Coba lagi");
    delay(2000);
    return false;
  }
  Serial.printf("Foto OK: %d bytes\n", fb->len);
  updateLCD("Foto diambil", String(fb->len) + "B");
  delay(300);

  // Cek WiFi
  if (!ensureWiFi()) {
    updateLCD("WiFi GAGAL", "Cek koneksi");
    esp_camera_fb_return(fb);
    return false;
  }

  // Baca sensor
  float lux = lightMeter.readLightLevel();
  DateTime now = rtc.now();
  char timestamp[25];
  sprintf(timestamp, "%04d-%02d-%02d %02d:%02d:%02d",
    now.year(), now.month(), now.day(),
    now.hour(), now.minute(), now.second());

  // Build multipart
  String boundary  = "----ESP32CAMBoundary";
  String partHead  = "--" + boundary + "\r\n";
  partHead += "Content-Disposition: form-data; name=\"image\"; filename=\"capture.jpg\"\r\n";
  partHead += "Content-Type: image/jpeg\r\n\r\n";

  StaticJsonDocument<256> doc;
  doc["timestamp"] = timestamp;
  doc["lux"]       = lux;
  String metaJson;
  serializeJson(doc, metaJson);

  String metaPart  = "\r\n--" + boundary + "\r\n";
  metaPart += "Content-Disposition: form-data; name=\"metadata\"\r\n\r\n";
  metaPart += metaJson;

  String bodyEnd   = "\r\n--" + boundary + "--\r\n";

  size_t totalLen  = partHead.length() + fb->len + metaPart.length() + bodyEnd.length();
  Serial.printf("Total: %d bytes | Heap: %d bytes\n", totalLen, ESP.getFreeHeap());

  if (ESP.getFreeHeap() < totalLen + 10000) {
    Serial.println("Heap tidak cukup!");
    updateLCD("Memori kurang!", "");
    esp_camera_fb_return(fb);
    return false;
  }

  uint8_t* buf = (uint8_t*)malloc(totalLen);
  if (!buf) {
    Serial.println("malloc gagal!");
    updateLCD("Malloc ERROR!", "");
    esp_camera_fb_return(fb);
    return false;
  }

  size_t offset = 0;
  memcpy(buf + offset, partHead.c_str(), partHead.length()); offset += partHead.length();
  memcpy(buf + offset, fb->buf, fb->len);                    offset += fb->len;
  memcpy(buf + offset, metaPart.c_str(), metaPart.length()); offset += metaPart.length();
  memcpy(buf + offset, bodyEnd.c_str(), bodyEnd.length());

  esp_camera_fb_return(fb);

  // Kirim HTTPS
  WiFiClientSecure secureClient;
  secureClient.setInsecure();
  HTTPClient http;
  http.begin(secureClient, ML_SERVER_URL);
  http.setTimeout(20000);
  http.addHeader("Content-Type", "multipart/form-data; boundary=" + boundary);

  updateLCD("Mengirim...", String(totalLen / 1024) + "KB");
  int httpCode = http.POST(buf, totalLen);
  free(buf);

  Serial.printf("HTTP Code: %d\n", httpCode);

  if (httpCode > 0) {
    String resp = http.getString();
    Serial.println("Response: " + resp);
    if (httpCode == 200 || httpCode == 201) {
      captureSuccess = true;
    } else {
      updateLCD("Server Error", "HTTP " + String(httpCode));
      delay(2000);
    }
  } else {
    String errMsg;
    switch (httpCode) {
      case -1:  errMsg = "Koneksi gagal"; break;
      case -4:  errMsg = "Timeout";       break;
      case -11: errMsg = "Read timeout";  break;
      default:  errMsg = "Err:" + String(httpCode);
    }
    Serial.println("HTTP gagal: " + errMsg);
    updateLCD("Kirim GAGAL", errMsg);
    delay(2000);
  }

  http.end();
  return captureSuccess;
}

// ─────────────────────────────────────────────────────────────
// SETUP
// ─────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  Serial.println("\n=== ESP32-CAM Boot ===");

  pinMode(TOUCH_PIN, INPUT); // INPUT biasa
  ledcAttach(FLASH_PIN, FLASH_FREQ, FLASH_RES);
  ledcWrite(FLASH_PIN, 0);

  Wire.begin(I2C_SDA, I2C_SCL);
  delay(100);

  lcd.init();
  lcd.backlight();
  updateLCD("Booting...", "Please wait");
  delay(800);

  // RTC
  if (!rtc.begin()) {
    Serial.println("RTC tidak ditemukan!");
    updateLCD("WARN: No RTC", "Lanjut...");
    delay(1500);
  } else {
    // Set waktu manual — sesuaikan dengan waktu WIB sekarang
    // Format: DateTime(tahun, bulan, tanggal, jam, menit, detik)
    // HAPUS baris ini setelah waktu sudah benar!
    
    Serial.println("RTC OK");
  }

  // BH1750
  if (!lightMeter.begin(BH1750::CONTINUOUS_HIGH_RES_MODE)) {
    Serial.println("BH1750 tidak ditemukan!");
    updateLCD("WARN: No BH1750", "Lanjut...");
    delay(1500);
  } else {
    Serial.println("BH1750 OK");
  }

  // Kamera
  updateLCD("Init kamera...", "");
  cameraReady = initCamera();
  if (!cameraReady) {
    updateLCD("Cam ERROR!", "Cek kabel/wiring");
    delay(3000);
  }

  // WiFi
  updateLCD("Connect WiFi...", WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  int wifiRetry = 0;
  while (WiFi.status() != WL_CONNECTED && wifiRetry < 20) {
    delay(500);
    Serial.print(".");
    wifiRetry++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi OK: " + WiFi.localIP().toString());
    updateLCD("WiFi OK", WiFi.localIP().toString());
  } else {
    Serial.println("WiFi gagal");
    updateLCD("WiFi GAGAL", "Mode offline");
  }
  delay(1500);

  updateLCD("READY", "Tunggu sentuhan");
  Serial.println("=== System siap ===");
  Serial.printf("Free heap: %d bytes\n", ESP.getFreeHeap());

  // Tunggu 3 detik setelah boot sebelum baca touch
  // supaya tidak auto-trigger saat startup
  lastTouchTime = millis();
}

// ─────────────────────────────────────────────────────────────
// LOOP
// ─────────────────────────────────────────────────────────────
void loop() {
  unsigned long nowMs = millis();
  int touchVal        = digitalRead(TOUCH_PIN);
  bool touchPressed   = (touchVal == HIGH); // TTP223 output HIGH saat disentuh

  if (!touchPressed) {
    if (nowMs - lastLCDUpdate > 1000) {
      lastLCDUpdate = nowMs;
      showClock();
    }
    return;
  }

  if (nowMs - lastTouchTime < DEBOUNCE_MS) return;
  lastTouchTime = nowMs;

  Serial.println("Touch terdeteksi!");

  if (!cameraReady) {
    updateLCD("Cam ERROR!", "Restart device");
    delay(2000);
    return;
  }

  float lux = lightMeter.readLightLevel();
  updateLCD("Mengambil foto", "Lux:" + String(lux, 0));
  delay(300);

  bool result = captureAndSend();

  if (result) {
    updateLCD("Berhasil!", "Gambar terkirim");
    for (int i = 0; i < 3; i++) {
      ledcWrite(FLASH_PIN, 30); delay(150);
      ledcWrite(FLASH_PIN, 0);  delay(150);
    }
  } else {
    ledcWrite(FLASH_PIN, 30); delay(800);
    ledcWrite(FLASH_PIN, 0);
  }

  delay(2000);
  captureSuccess = false;
  updateLCD("READY", "Tunggu sentuhan");
  while (digitalRead(TOUCH_PIN) == HIGH) delay(50); // Tunggu jari dilepas
}
