#include "esp_camera.h"
#include <WiFi.h>
#include <WiFiUdp.h>

// ===================
// Chon model AI-THINKER
// ===================
#define CAMERA_MODEL_AI_THINKER

#include "camera_pins.h"

// ==========================================
// Ten va mat khau WiFi do chinh ESP32-CAM tu phat
// (Mat khau bat buoc dai >= 8 ky tu)
// ==========================================
const char *ap_ssid = "HEXAPOD_CAM";
const char *ap_pass = "12345678";

// UDP nhan lenh dieu khien + gui HC-SR04 & frame anh ve MATLAB
WiFiUDP udp;
const int UDP_PORT = 4210;

// Web server thuan Arduino (khong phu thuoc app_httpd.cpp)
WiFiServer httpServer(80);
WiFiServer streamServer(81);
WiFiClient streamClient;
unsigned long lastStreamMs = 0;

IPAddress matlabIP;
uint16_t matlabPort = 0;
bool hasMatlabClient = false;

bool camInitOk = false;
esp_err_t camInitErr = ESP_OK;

uint8_t uartRx[4];
uint8_t uartIdx = 0;

uint8_t udpFrameId = 0;
const uint16_t UDP_CHUNK_SIZE = 1000;

static void sendCameraErrorUdp() {
  if (!hasMatlabClient) return;
  uint8_t errCode = (uint8_t)(camInitOk ? 0x02 : 0x01);
  uint8_t pkt[4] = {0xCD, errCode, 0x00, errCode};
  udp.beginPacket(matlabIP, matlabPort);
  udp.write(pkt, 4);
  udp.endPacket();
}

static void processIncomingUdp();

static void sendFrameOverUdp() {
  if (!hasMatlabClient) return;
  if (!camInitOk) {
    sendCameraErrorUdp();
    return;
  }

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    sendCameraErrorUdp();
    return;
  }

  if (fb->len > 0 && fb->len <= 65000) {
    uint8_t totalChunks = (uint8_t)((fb->len + UDP_CHUNK_SIZE - 1) / UDP_CHUNK_SIZE);
    udpFrameId++;

    uint8_t pktBuf[6 + 1000];
    for (uint8_t c = 0; c < totalChunks; c++) {
      size_t offset = (size_t)c * UDP_CHUNK_SIZE;
      size_t rem = fb->len - offset;
      uint16_t chunkLen = (uint16_t)((rem > UDP_CHUNK_SIZE) ? UDP_CHUNK_SIZE : rem);

      pktBuf[0] = 0xCC;
      pktBuf[1] = udpFrameId;
      pktBuf[2] = c;
      pktBuf[3] = totalChunks;
      pktBuf[4] = (uint8_t)((chunkLen >> 8) & 0xFF);
      pktBuf[5] = (uint8_t)(chunkLen & 0xFF);
      memcpy(pktBuf + 6, fb->buf + offset, chunkLen);

      udp.beginPacket(matlabIP, matlabPort);
      udp.write(pktBuf, 6 + chunkLen);
      udp.endPacket();

      delay(1); // Nhuong Wi-Fi TX queue de khong nghen goi lenh dieu khien
    }
  }

  esp_camera_fb_return(fb);
}

static void sendStreamHeader(WiFiClient &client) {
  client.print(
    "HTTP/1.1 200 OK\r\n"
    "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
    "Access-Control-Allow-Origin: *\r\n"
    "Cache-Control: no-cache\r\n\r\n"
  );
}

static void handleHttpClient(WiFiClient &client) {
  String reqLine = client.readStringUntil('\r');
  client.readStringUntil('\n');

  unsigned long t0 = millis();
  while (client.connected() && (millis() - t0 < 200)) {
    String line = client.readStringUntil('\n');
    if (line.length() <= 1 || line == "\r") break;
  }

  if (reqLine.indexOf("GET /capture") >= 0) {
    if (!camInitOk) {
      client.print("HTTP/1.1 500 Internal Server Error\r\nConnection: close\r\n\r\nCamera init failed");
      client.stop();
      return;
    }
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      client.print("HTTP/1.1 500 Internal Server Error\r\nConnection: close\r\n\r\nCapture failed");
      client.stop();
      return;
    }
    client.printf(
      "HTTP/1.1 200 OK\r\n"
      "Content-Type: image/jpeg\r\n"
      "Content-Length: %u\r\n"
      "Access-Control-Allow-Origin: *\r\n"
      "Connection: close\r\n\r\n",
      (unsigned int)fb->len
    );
    client.write(fb->buf, fb->len);
    esp_camera_fb_return(fb);
    client.stop();
  } else if (reqLine.indexOf("GET /status") >= 0) {
    client.printf(
      "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\n\r\n"
      "{\"cam_ok\":%s,\"err\":%d,\"ip\":\"%s\"}",
      camInitOk ? "true" : "false",
      (int)camInitErr,
      WiFi.softAPIP().toString().c_str()
    );
    client.stop();
  } else if (reqLine.indexOf("GET /stream") >= 0) {
    if (streamClient && streamClient.connected()) {
      streamClient.stop();
    }
    streamClient = client;
    sendStreamHeader(streamClient);
    lastStreamMs = 0;
  } else {
    client.print(
      "HTTP/1.1 200 OK\r\nContent-Type: text/html\r\nConnection: close\r\n\r\n"
      "<!DOCTYPE html><html><body style='margin:0;background:#111;color:#fff;font-family:sans-serif;text-align:center;'>"
      "<h3>ESP32-CAM Hexapod</h3>"
      "<img src='/stream' style='max-width:100%;height:auto;' />"
      "</body></html>"
    );
    client.stop();
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(false);
  Serial.println();

  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.frame_size = FRAMESIZE_QVGA; // 320x240
  config.pixel_format = PIXFORMAT_JPEG;
  config.jpeg_quality = 26;           // Nen ~3-4.5 KB/frame de khong nghen Wi-Fi UDP

  if (psramFound()) {
    config.fb_count = 2;
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.grab_mode = CAMERA_GRAB_LATEST;
  } else {
    config.fb_count = 1;
    config.fb_location = CAMERA_FB_IN_DRAM;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  }

  camInitErr = esp_camera_init(&config);
  camInitOk = (camInitErr == ESP_OK);
  if (!camInitOk) {
    Serial.printf("Camera init failed with error 0x%x\n", camInitErr);
  }

  // Bat WiFi AP co dinh 192.168.4.1
  WiFi.mode(WIFI_AP);
  WiFi.softAP(ap_ssid, ap_pass);
  WiFi.setSleep(false);
  delay(200);

  // Khoi dong HTTP port 80, Stream port 81 va UDP port 4210
  httpServer.begin();
  streamServer.begin();
  udp.begin(UDP_PORT);

  Serial.print("AP Ready! WiFi: ");
  Serial.print(ap_ssid);
  Serial.print(" | IP: http://");
  Serial.println(WiFi.softAPIP());
}

void processIncomingUdp() {
  bool wantFrame = false;
  int packetSize;
  while ((packetSize = udp.parsePacket()) > 0) {
    if (packetSize >= 4) {
      uint8_t packet[4];
      udp.read(packet, 4);

      if (packet[0] == 0xAA && packet[3] == (uint8_t)((packet[1] + packet[2]) & 0xFF)) {
        matlabIP = udp.remoteIP();
        matlabPort = udp.remotePort();
        hasMatlabClient = true;

        if (packet[1] == 0x10) {
          wantFrame = true;
        } else if (packet[1] <= 4) {
          // Uu tien chuyen ngay lenh dieu khien sang STM32 truoc khi gui video
          Serial.write(packet, 4);
        }
      }
    }
    while (udp.available() > 0) {
      udp.read();
    }
  }

  if (wantFrame) {
    sendFrameOverUdp();
  }
}

void loop() {
  // 1. Nhan goi tin UDP tu MATLAB (uu tien lenh dieu khien truoc video)
  processIncomingUdp();

  // 2. Nhan goi tin 4 byte HC-SR04 [0xBB, hi, lo, chk] tu STM32 (chan U0R) -> UDP ve MATLAB
  while (Serial.available() > 0) {
    uint8_t b = (uint8_t)Serial.read();

    if (uartIdx == 0) {
      if (b == 0xBB) {
        uartRx[uartIdx++] = b;
      }
    } else {
      uartRx[uartIdx++] = b;
      if (uartIdx == 4) {
        uint8_t chk = (uint8_t)((uartRx[1] + uartRx[2]) & 0xFF);
        if (chk == uartRx[3]) {
          if (hasMatlabClient) {
            udp.beginPacket(matlabIP, matlabPort);
            udp.write(uartRx, 4);
            udp.endPacket();
          }
          uartIdx = 0;
        } else {
          uint8_t shift = 4;
          for (uint8_t i = 1; i < 4; i++) {
            if (uartRx[i] == 0xBB) {
              shift = i;
              break;
            }
          }
          if (shift < 4) {
            uint8_t rem = 4 - shift;
            for (uint8_t i = 0; i < rem; i++) {
              uartRx[i] = uartRx[shift + i];
            }
            uartIdx = rem;
          } else {
            uartIdx = 0;
          }
        }
      }
    }
  }

  // 3. Xu ly HTTP port 80 (/capture, /status, /stream, /)
  WiFiClient client = httpServer.available();
  if (client) {
    handleHttpClient(client);
  }

  // 4. Xu ly client ket noi stream port 81
  WiFiClient newStream = streamServer.available();
  if (newStream) {
    newStream.readStringUntil('\r');
    newStream.readStringUntil('\n');
    unsigned long t0 = millis();
    while (newStream.connected() && (millis() - t0 < 150)) {
      String line = newStream.readStringUntil('\n');
      if (line.length() <= 1 || line == "\r") break;
    }
    if (streamClient && streamClient.connected()) {
      streamClient.stop();
    }
    streamClient = newStream;
    sendStreamHeader(streamClient);
    lastStreamMs = 0;
  }

  if (streamClient && streamClient.connected() && camInitOk) {
    unsigned long nowMs = millis();
    if (nowMs - lastStreamMs >= 40) {
      lastStreamMs = nowMs;
      camera_fb_t *fb = esp_camera_fb_get();
      if (fb) {
        streamClient.printf("--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", (unsigned int)fb->len);
        streamClient.write(fb->buf, fb->len);
        streamClient.print("\r\n");
        esp_camera_fb_return(fb);
      }
    }
  } else if (streamClient) {
    streamClient.stop();
  }

  delay(1);
}
