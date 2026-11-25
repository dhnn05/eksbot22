/*********
  Rui Santos
  Complete project details at https://RandomNerdTutorials.com/esp32-cam-video-streaming-web-server-camera-home-assistant/

  Permission is hereby granted, free of charge, to any person obtaining a copy
  of this software and associated documentation files.

  The above copyright notice and this permission notice shall be included in all
  copies or substantial portions of the Software.
*********/
/* Adaptasi untuk robot: STREAM ONLY, AI Thinker ESP32-CAM / OV2640.
   Target Arduino-ESP32 3.x.
   Endpoint / dan /stream sama-sama mengirim MJPEG.
   Satu pembaca stream pada satu waktu. Tutup browser sebelum calibrate.py.
   Tidak ada deteksi di board atau pengiriman koordinat UDP.
   Tidak ada pembatas 20 FPS; FPS aktual bergantung kamera dan jaringan.
*/
#include <Arduino.h>
#include <WiFi.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "lwip/sockets.h"
#include "lwip/tcp.h"

const char* ssid = "iPhone";
const char* password = "1234567899";

// QVGA = 320x240. Angka quality lebih kecil = detail/data lebih besar.
const framesize_t STREAM_SIZE = FRAMESIZE_QVGA;
const int JPEG_QUALITY = 12;
#define PART_BOUNDARY "123456789000000000000987654321"
static const char* STREAM_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char* BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
httpd_handle_t stream_httpd = nullptr;

static esp_err_t stream_handler(httpd_req_t *req) {
  esp_err_t result = httpd_resp_set_type(req, STREAM_TYPE);
  if (result != ESP_OK) return result;
  httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  int noDelay = 1;
  setsockopt(httpd_req_to_sockfd(req), IPPROTO_TCP, TCP_NODELAY, &noDelay, sizeof(noDelay));
  Serial.println("Stream tersambung.");
  while (WiFi.status() == WL_CONNECTED) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) {
      Serial.println("Camera capture failed");
      return ESP_FAIL;
    }
    // Kamera sudah menghasilkan JPEG; berlaku juga untuk lebar <= 400 px.
    if (fb->format != PIXFORMAT_JPEG) {
      esp_camera_fb_return(fb);
      Serial.println("Format kamera bukan JPEG");
      return ESP_FAIL;
    }
    char header[96];
    int len = snprintf(header, sizeof(header),
                       "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                       (unsigned int)fb->len);
    // Boundary harus mendahului header setiap frame, termasuk frame pertama.
    result = httpd_resp_send_chunk(req, BOUNDARY, strlen(BOUNDARY));
    if (result == ESP_OK) result = httpd_resp_send_chunk(req, header, len);
    if (result == ESP_OK) result = httpd_resp_send_chunk(req, (const char*)fb->buf, fb->len);
    esp_camera_fb_return(fb);  // Selalu kembalikan buffer meskipun kirim gagal.
    if (result != ESP_OK) {
      Serial.println("Pembaca stream terputus.");
      return result;
    }
    delay(1);  // Yield untuk task lain, bukan pembatas FPS tertentu.
  }
  return ESP_FAIL;  // Tutup socket jika Wi-Fi putus.
}

bool startCameraServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 80;
  config.stack_size = 6144;
  config.max_uri_handlers = 2;
  config.max_open_sockets = 2;
  config.send_wait_timeout = 2;
  config.recv_wait_timeout = 2;
  config.lru_purge_enable = false;
  if (httpd_start(&stream_httpd, &config) != ESP_OK) return false;
  httpd_uri_t root = {};
  root.uri = "/";
  root.method = HTTP_GET;
  root.handler = stream_handler;
  httpd_uri_t stream = {};
  stream.uri = "/stream";
  stream.method = HTTP_GET;
  stream.handler = stream_handler;
  return httpd_register_uri_handler(stream_httpd, &root) == ESP_OK &&
         httpd_register_uri_handler(stream_httpd, &stream) == ESP_OK;
}

void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(false);
  // Proteksi brownout tetap aktif; masalah suplai diperbaiki pada kelistrikan.
  pinMode(4, OUTPUT);
  digitalWrite(4, LOW);  // Lampu flash OFF.
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  // Pin AI Thinker ESP32-CAM.
  config.pin_d0 = 5;  config.pin_d1 = 18;
  config.pin_d2 = 19; config.pin_d3 = 21;
  config.pin_d4 = 36; config.pin_d5 = 39;
  config.pin_d6 = 34; config.pin_d7 = 35;
  config.pin_xclk = 0;
  config.pin_pclk = 22;
  config.pin_vsync = 25;
  config.pin_href = 23;
  config.pin_sccb_sda = 26;
  config.pin_sccb_scl = 27;
  config.pin_pwdn = 32;
  config.pin_reset = -1;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.jpeg_quality = JPEG_QUALITY;
  bool hasPSRAM = psramFound();
  config.frame_size = hasPSRAM ? STREAM_SIZE : FRAMESIZE_QQVGA;
  config.fb_count = hasPSRAM ? 2 : 1;
  config.fb_location = hasPSRAM ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  config.grab_mode = hasPSRAM ? CAMERA_GRAB_LATEST : CAMERA_GRAB_WHEN_EMPTY;
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", err);
    while (true) delay(1000);
  }
  Serial.println(hasPSRAM ? "PSRAM OK; stream JPEG siap." : "PSRAM tidak terdeteksi; fallback 160x120.");
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(ssid, password);
  WiFi.setSleep(false);
  if (!startCameraServer()) {
    Serial.println("Gagal memulai server HTTP.");
    while (true) delay(1000);
  }
  Serial.println("Menunggu hotspot...");
}

void loop() {
  static bool wasConnected = false;
  static uint32_t lastRetry = 0;
  static String lastIP;
  bool connected = WiFi.status() == WL_CONNECTED;
  if (connected) {
    String ip = WiFi.localIP().toString();
    if (!wasConnected || ip != lastIP) {
      WiFi.setSleep(false);
      Serial.printf("Stream: http://%s/stream\n", ip.c_str());
      Serial.printf("Alias : http://%s/\n", ip.c_str());
      lastIP = ip;
    }
  } else if (millis() - lastRetry >= 15000) {
    lastRetry = millis();
    Serial.println("Mencoba menyambungkan hotspot kembali...");
    WiFi.reconnect();
  }
  wasConnected = connected;
  delay(200);
}
