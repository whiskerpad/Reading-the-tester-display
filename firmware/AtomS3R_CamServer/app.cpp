/*
 * 本体コードは app.cpp（Arduino の .ino 前処理による関数プロトタイプ自動生成を避けるため）
 *
 * AtomS3R-CAM (GC0308) 静止画/ストリーム カメラサーバー
 * 目的: HIOKI 3244-60 の LCD 表示を撮影し、PC 経由で解析側へ渡す
 *
 * 対象  : M5Stack AtomS3R-CAM (C126-CAM, GC0308, ESP32-S3-PICO-1-N8R8)
 * 環境  : Arduino IDE / M5Stack ボードマネージャ (公式サンプルの動作確認版 v2.1.4)
 *         ボード "M5AtomS3R"、PSRAM 有効
 *
 * GC0308 の制約と対策（既知事例から）
 *  - GC0308 は JPEG を出力できない → PIXFORMAT_RGB565 で取得し、ESP32 側で BMP/JPEG に変換
 *  - GPIO18(POWER_N) を LOW にしないとカメラが起動しない → 初期化前に LOW + 500ms 待ち
 *  - XCLK は 20MHz（公式サンプル値）。旧 esp32-camera は S3 で XCLK=16MHz のとき
 *    PSRAM 直接 DMA モードになり、非 JPEG フレームが無警告で破損する事例がある
 *  - 非 JPEG ではフレームバッファが初期化時のサイズで確保されるため、
 *    実行中の解像度変更はしない（NVS に保存して再起動で反映）
 *  - GC0308 ドライバは sensor_t の関数を一部しか実装していない → 呼ぶ前に NULL チェック
 *  - 取得フレームは len == width*height*2 を検証し、不一致は破棄
 *
 * エンドポイント（ポート80）
 *   /                 プレビュー/操作ページ
 *   /capture.bmp      無劣化 24bit BMP（解析用。?fresh=0 で直前フレーム）
 *   /capture.jpg      JPEG（?q=1-100、既定90）
 *   /capture.raw      RGB565 生データ（ヘッダ X-Width/X-Height）
 *   /status           JSON
 *   /control?var=&val=   vflip/hmirror/contrast/brightness/saturation/colorbar/framesize
 *   /reg?addr=0xNN[&val=0xNN]  センサレジスタ読み書き（調整用）
 *   /reboot
 * ポート81
 *   /stream           MJPEG（ピント・位置合わせ用）
 */

#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "img_converters.h"
#include "camera_pins.h"
#include "config.h"

static Preferences prefs;
static httpd_handle_t httpMain   = NULL;
static httpd_handle_t httpStream = NULL;

static framesize_t g_framesize = FRAMESIZE_QVGA;
static volatile bool g_rebootRequested = false;
static volatile uint32_t g_framesOk = 0;
static volatile uint32_t g_framesBad = 0;
static bool g_apMode = false;

// ---------------------------------------------------------------- 設定(NVS)
struct FsName { const char* name; framesize_t fs; };
static const FsName kFrameSizes[] = {
  {"qqvga", FRAMESIZE_QQVGA},  // 160x120
  {"qvga",  FRAMESIZE_QVGA},   // 320x240
  {"cif",   FRAMESIZE_CIF},    // 400x296
  {"hvga",  FRAMESIZE_HVGA},   // 480x320
  {"vga",   FRAMESIZE_VGA},    // 640x480 (GC0308 最大)
};

static const char* framesizeName(framesize_t fs) {
  for (auto& f : kFrameSizes) if (f.fs == fs) return f.name;
  return "unknown";
}

static bool framesizeFromName(const char* name, framesize_t* out) {
  for (auto& f : kFrameSizes) {
    if (strcasecmp(f.name, name) == 0) { *out = f.fs; return true; }
  }
  return false;
}

// ---------------------------------------------------------------- カメラ
static void cameraPower(bool on) {
  pinMode(POWER_GPIO_NUM, OUTPUT);
  digitalWrite(POWER_GPIO_NUM, on ? LOW : HIGH);  // LOW = ON
}

static bool initCamera(framesize_t fs) {
  camera_config_t c = {};
  c.pin_pwdn     = PWDN_GPIO_NUM;
  c.pin_reset    = RESET_GPIO_NUM;
  c.pin_xclk     = XCLK_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM;
  c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_d7       = Y9_GPIO_NUM;
  c.pin_d6       = Y8_GPIO_NUM;
  c.pin_d5       = Y7_GPIO_NUM;
  c.pin_d4       = Y6_GPIO_NUM;
  c.pin_d3       = Y5_GPIO_NUM;
  c.pin_d2       = Y4_GPIO_NUM;
  c.pin_d1       = Y3_GPIO_NUM;
  c.pin_d0       = Y2_GPIO_NUM;
  c.pin_vsync    = VSYNC_GPIO_NUM;
  c.pin_href     = HREF_GPIO_NUM;
  c.pin_pclk     = PCLK_GPIO_NUM;
  c.xclk_freq_hz = 20000000;            // 16MHz にしないこと（上記コメント参照）
  c.ledc_timer   = LEDC_TIMER_0;
  c.ledc_channel = LEDC_CHANNEL_0;
  c.pixel_format = PIXFORMAT_RGB565;    // GC0308 は JPEG 不可
  c.frame_size   = fs;
  c.jpeg_quality = 12;                  // RGB565 では未使用
  c.fb_count     = 2;
  c.fb_location  = CAMERA_FB_IN_PSRAM;
  c.grab_mode    = CAMERA_GRAB_LATEST;
  c.sccb_i2c_port = 0;

  for (int attempt = 1; attempt <= 3; attempt++) {
    cameraPower(true);
    delay(500);
    esp_err_t err = esp_camera_init(&c);
    if (err == ESP_OK) return true;
    Serial.printf("[CAM] init failed (attempt %d): 0x%x\n", attempt, err);
    esp_camera_deinit();
    cameraPower(false);   // 電源を切って再投入
    delay(200);
  }
  return false;
}

static void applySavedSensorSettings() {
  sensor_t* s = esp_camera_sensor_get();
  if (!s) return;
  if (s->set_vflip)   s->set_vflip(s,   prefs.getInt("vflip", 0));
  if (s->set_hmirror) s->set_hmirror(s, prefs.getInt("hmirror", 0));
  if (s->set_contrast && prefs.isKey("contrast"))
    s->set_contrast(s, prefs.getInt("contrast", 0));
  if (s->set_brightness && prefs.isKey("brightness"))
    s->set_brightness(s, prefs.getInt("brightness", 0));
  if (s->set_saturation && prefs.isKey("saturation"))
    s->set_saturation(s, prefs.getInt("saturation", 0));
}

// 完全性を確認したフレームを返す。fresh=true なら古い1枚を捨てて次を取る
static camera_fb_t* grabFrame(bool fresh) {
  for (int i = 0; i < 3; i++) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb && fresh) {
      esp_camera_fb_return(fb);
      fb = esp_camera_fb_get();
    }
    if (!fb) { g_framesBad++; continue; }
    if (fb->format == PIXFORMAT_RGB565 &&
        fb->len == (size_t)fb->width * fb->height * 2) {
      g_framesOk++;
      return fb;
    }
    Serial.printf("[CAM] bad frame: fmt=%d len=%u w=%u h=%u\n",
                  fb->format, (unsigned)fb->len, fb->width, fb->height);
    g_framesBad++;
    esp_camera_fb_return(fb);
  }
  return NULL;
}

// ---------------------------------------------------------------- HTTP 共通
static int queryInt(httpd_req_t* req, const char* key, int def) {
  char q[128], v[32];
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK) return def;
  if (httpd_query_key_value(q, key, v, sizeof(v)) != ESP_OK) return def;
  return (int)strtol(v, NULL, 0);   // 0x 表記可
}

static bool queryStr(httpd_req_t* req, const char* key, char* out, size_t n) {
  char q[128];
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK) return false;
  return httpd_query_key_value(q, key, out, n) == ESP_OK;
}

static esp_err_t sendText(httpd_req_t* req, const char* status, const char* msg) {
  httpd_resp_set_status(req, status);
  httpd_resp_set_type(req, "text/plain");
  return httpd_resp_sendstr(req, msg);
}

static void noCache(httpd_req_t* req) {
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
}

// ---------------------------------------------------------------- ハンドラ
static esp_err_t captureBmpHandler(httpd_req_t* req) {
  camera_fb_t* fb = grabFrame(queryInt(req, "fresh", 1) != 0);
  if (!fb) return sendText(req, "503 Service Unavailable", "capture failed");

  uint8_t* bmp = NULL;
  size_t bmpLen = 0;
  bool ok = frame2bmp(fb, &bmp, &bmpLen);
  esp_camera_fb_return(fb);
  if (!ok || !bmp) return sendText(req, "500 Internal Server Error", "bmp convert failed");

  noCache(req);
  httpd_resp_set_type(req, "image/bmp");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=capture.bmp");
  esp_err_t r = httpd_resp_send(req, (const char*)bmp, bmpLen);
  free(bmp);
  return r;
}

static esp_err_t captureJpgHandler(httpd_req_t* req) {
  int q = constrain(queryInt(req, "q", 90), 1, 100);
  camera_fb_t* fb = grabFrame(queryInt(req, "fresh", 1) != 0);
  if (!fb) return sendText(req, "503 Service Unavailable", "capture failed");

  uint8_t* jpg = NULL;
  size_t jpgLen = 0;
  bool ok = frame2jpg(fb, q, &jpg, &jpgLen);
  esp_camera_fb_return(fb);
  if (!ok || !jpg) return sendText(req, "500 Internal Server Error", "jpeg convert failed");

  noCache(req);
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=capture.jpg");
  esp_err_t r = httpd_resp_send(req, (const char*)jpg, jpgLen);
  free(jpg);
  return r;
}

static esp_err_t captureRawHandler(httpd_req_t* req) {
  camera_fb_t* fb = grabFrame(queryInt(req, "fresh", 1) != 0);
  if (!fb) return sendText(req, "503 Service Unavailable", "capture failed");
  char w[8], h[8];
  snprintf(w, sizeof(w), "%u", fb->width);
  snprintf(h, sizeof(h), "%u", fb->height);
  noCache(req);
  httpd_resp_set_type(req, "application/octet-stream");
  httpd_resp_set_hdr(req, "X-Width", w);
  httpd_resp_set_hdr(req, "X-Height", h);
  httpd_resp_set_hdr(req, "X-Format", "RGB565");
  esp_err_t r = httpd_resp_send(req, (const char*)fb->buf, fb->len);
  esp_camera_fb_return(fb);
  return r;
}

static esp_err_t statusHandler(httpd_req_t* req) {
  sensor_t* s = esp_camera_sensor_get();
  char buf[640];
  snprintf(buf, sizeof(buf),
    "{\"sensor_pid\":\"0x%02x\",\"framesize\":\"%s\",\"vflip\":%d,\"hmirror\":%d,"
    "\"frames_ok\":%u,\"frames_bad\":%u,\"heap_free\":%u,\"psram_free\":%u,"
    "\"wifi_mode\":\"%s\",\"ip\":\"%s\",\"rssi\":%d,\"uptime_s\":%lu}",
    s ? s->id.PID : 0, framesizeName(g_framesize),
    s ? s->status.vflip : -1, s ? s->status.hmirror : -1,
    (unsigned)g_framesOk, (unsigned)g_framesBad,
    (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getFreePsram(),
    g_apMode ? "AP" : "STA",
    g_apMode ? WiFi.softAPIP().toString().c_str() : WiFi.localIP().toString().c_str(),
    g_apMode ? 0 : WiFi.RSSI(), (unsigned long)(millis() / 1000));
  noCache(req);
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_sendstr(req, buf);
}

static esp_err_t controlHandler(httpd_req_t* req) {
  char var[24], val[16];
  if (!queryStr(req, "var", var, sizeof(var)) || !queryStr(req, "val", val, sizeof(val)))
    return sendText(req, "400 Bad Request", "need var & val");

  if (strcmp(var, "framesize") == 0) {
    framesize_t fs;
    if (!framesizeFromName(val, &fs))
      return sendText(req, "400 Bad Request", "framesize: qqvga|qvga|cif|hvga|vga");
    prefs.putInt("framesize", (int)fs);
    g_rebootRequested = true;   // 解像度変更は再起動で反映
    return sendText(req, "200 OK", "saved, rebooting");
  }

  sensor_t* s = esp_camera_sensor_get();
  if (!s) return sendText(req, "500 Internal Server Error", "no sensor");
  int v = (int)strtol(val, NULL, 0);
  int (*fn)(sensor_t*, int) = NULL;
  bool persist = true;

  if      (strcmp(var, "vflip") == 0)      fn = s->set_vflip;
  else if (strcmp(var, "hmirror") == 0)    fn = s->set_hmirror;
  else if (strcmp(var, "contrast") == 0)   fn = s->set_contrast;
  else if (strcmp(var, "brightness") == 0) fn = s->set_brightness;
  else if (strcmp(var, "saturation") == 0) fn = s->set_saturation;
  else if (strcmp(var, "colorbar") == 0) { fn = s->set_colorbar; persist = false; }
  else return sendText(req, "400 Bad Request", "unknown var");

  if (!fn) return sendText(req, "501 Not Implemented", "not supported by this sensor driver");
  if (fn(s, v) != 0) return sendText(req, "500 Internal Server Error", "sensor rejected");
  if (persist) prefs.putInt(var, v);
  return sendText(req, "200 OK", "ok");
}

static esp_err_t regHandler(httpd_req_t* req) {
  sensor_t* s = esp_camera_sensor_get();
  int addr = queryInt(req, "addr", -1);
  int val  = queryInt(req, "val", -1);
  if (!s || addr < 0 || addr > 0xFF) return sendText(req, "400 Bad Request", "addr=0x00-0xFF");
  char buf[48];
  if (val >= 0) {
    if (!s->set_reg) return sendText(req, "501 Not Implemented", "set_reg unsupported");
    int r = s->set_reg(s, addr, 0xFF, val & 0xFF);
    snprintf(buf, sizeof(buf), "set 0x%02x=0x%02x r=%d", addr, val & 0xFF, r);
  } else {
    if (!s->get_reg) return sendText(req, "501 Not Implemented", "get_reg unsupported");
    int r = s->get_reg(s, addr, 0xFF);
    snprintf(buf, sizeof(buf), "0x%02x=0x%02x", addr, r & 0xFF);
  }
  return sendText(req, "200 OK", buf);
}

static esp_err_t rebootHandler(httpd_req_t* req) {
  g_rebootRequested = true;
  return sendText(req, "200 OK", "rebooting");
}

static const char kIndexHtml[] PROGMEM = R"HTML(<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>TesterCam</title>
<style>body{font-family:sans-serif;margin:12px;background:#111;color:#eee}
img{max-width:100%;border:1px solid #555;image-rendering:pixelated}
button,select{margin:3px;padding:6px 10px}#st{font-size:12px;white-space:pre-wrap}</style>
</head><body>
<h3>AtomS3R-CAM TesterCam</h3>
<div><img id="v"></div>
<div>
<button onclick="stream()">ストリーム開始</button>
<button onclick="stop()">停止</button>
<a href="/capture.bmp" target="_blank"><button>BMP取得</button></a>
<a href="/capture.jpg" target="_blank"><button>JPG取得</button></a>
</div><div>
<button onclick="ctl('vflip',tog('vflip'))">上下反転</button>
<button onclick="ctl('hmirror',tog('hmirror'))">左右反転</button>
解像度(再起動)<select id="fs" onchange="ctl('framesize',this.value)">
<option>qqvga</option><option>qvga</option><option>cif</option><option>hvga</option><option>vga</option></select>
</div>
<div id="st"></div>
<script>
let S={};
function stream(){document.getElementById('v').src=location.protocol+'//'+location.hostname+':81/stream';}
function stop(){document.getElementById('v').src='';window.stop();}
function tog(k){return S[k]?0:1;}
function ctl(v,x){fetch('/control?var='+v+'&val='+x).then(r=>r.text()).then(t=>{alert(t);st();});}
function st(){fetch('/status').then(r=>r.json()).then(j=>{S=j;document.getElementById('fs').value=j.framesize;
document.getElementById('st').textContent=JSON.stringify(j,null,1);}).catch(()=>{});}
st();setInterval(st,3000);
</script></body></html>)HTML";

static esp_err_t indexHandler(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  return httpd_resp_send(req, kIndexHtml, strlen(kIndexHtml));
}

#define PART_BOUNDARY "testercamframeboundary"
static const char* kStreamType = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char* kStreamBoundary = "\r\n--" PART_BOUNDARY "\r\n";
static const char* kStreamPart = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static esp_err_t streamHandler(httpd_req_t* req) {
  httpd_resp_set_type(req, kStreamType);
  noCache(req);
  char part[96];
  esp_err_t res = ESP_OK;
  while (res == ESP_OK) {
    camera_fb_t* fb = grabFrame(false);
    if (!fb) { delay(20); continue; }
    uint8_t* jpg = NULL;
    size_t jpgLen = 0;
    bool ok = frame2jpg(fb, 70, &jpg, &jpgLen);
    esp_camera_fb_return(fb);
    if (!ok || !jpg) { res = ESP_FAIL; break; }
    res = httpd_resp_send_chunk(req, kStreamBoundary, strlen(kStreamBoundary));
    if (res == ESP_OK) {
      size_t n = snprintf(part, sizeof(part), kStreamPart, (unsigned)jpgLen);
      res = httpd_resp_send_chunk(req, part, n);
    }
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char*)jpg, jpgLen);
    free(jpg);
  }
  return res;
}

static void startServers() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 80;
  cfg.ctrl_port = 32768;
  cfg.max_uri_handlers = 12;
  cfg.stack_size = 8192;

  const httpd_uri_t uris[] = {
    {"/",            HTTP_GET, indexHandler,      NULL},
    {"/capture.bmp", HTTP_GET, captureBmpHandler, NULL},
    {"/capture.jpg", HTTP_GET, captureJpgHandler, NULL},
    {"/capture.raw", HTTP_GET, captureRawHandler, NULL},
    {"/status",      HTTP_GET, statusHandler,     NULL},
    {"/control",     HTTP_GET, controlHandler,    NULL},
    {"/reg",         HTTP_GET, regHandler,        NULL},
    {"/reboot",      HTTP_GET, rebootHandler,     NULL},
  };
  if (httpd_start(&httpMain, &cfg) == ESP_OK) {
    for (auto& u : uris) httpd_register_uri_handler(httpMain, &u);
  } else {
    Serial.println("[HTTP] main server start failed");
  }

  cfg.server_port = 81;
  cfg.ctrl_port = 32769;
  const httpd_uri_t streamUri = {"/stream", HTTP_GET, streamHandler, NULL};
  if (httpd_start(&httpStream, &cfg) == ESP_OK) {
    httpd_register_uri_handler(httpStream, &streamUri);
  } else {
    Serial.println("[HTTP] stream server start failed");
  }
}

// ---------------------------------------------------------------- Wi-Fi
static void startWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("[WiFi] connecting to %s", WIFI_SSID);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < WIFI_CONNECT_TIMEOUT_MS) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    g_apMode = false;
    Serial.printf("[WiFi] STA IP: %s  RSSI: %d\n",
                  WiFi.localIP().toString().c_str(), WiFi.RSSI());
  } else {
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    g_apMode = true;
    Serial.printf("[WiFi] STA failed -> AP mode SSID=%s IP=%s\n",
                  AP_SSID, WiFi.softAPIP().toString().c_str());
  }
  if (MDNS.begin(HOSTNAME)) {
    MDNS.addService("http", "tcp", 80);
    Serial.printf("[mDNS] http://%s.local/\n", HOSTNAME);
  }
}

// ---------------------------------------------------------------- main
void setup() {
  Serial.begin(115200);
  delay(1500);   // USB CDC 接続待ち
  Serial.println("\n=== AtomS3R-CAM TesterCam ===");

  if (!psramFound()) {
    // PSRAM 無効のままビルドするとフレームバッファを確保できない
    while (true) {
      Serial.println("[ERR] PSRAM not found. Arduino IDE のツールメニューで PSRAM を有効にして再書き込み");
      delay(2000);
    }
  }
  Serial.printf("[SYS] PSRAM %u bytes free\n", (unsigned)ESP.getFreePsram());

  prefs.begin("testercam", false);
  g_framesize = (framesize_t)prefs.getInt("framesize", (int)FRAMESIZE_QVGA);

  if (!initCamera(g_framesize)) {
    Serial.println("[CAM] init failed 3 times -> restart");
    delay(3000);
    ESP.restart();
  }
  sensor_t* s = esp_camera_sensor_get();
  Serial.printf("[CAM] OK  PID=0x%02x  framesize=%s\n",
                s ? s->id.PID : 0, framesizeName(g_framesize));
  applySavedSensorSettings();

  // 起動直後の数フレームは露出が安定しないので捨てる
  for (int i = 0; i < 5; i++) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb) esp_camera_fb_return(fb);
  }

  startWiFi();
  startServers();
  Serial.println("[HTTP] ready: /capture.bmp /capture.jpg /status  stream: :81/stream");
}

void loop() {
  if (g_rebootRequested) {
    delay(500);   // HTTP 応答を送り切る
    ESP.restart();
  }
  // STA 切断時の再接続
  static uint32_t lastCheck = 0;
  if (!g_apMode && millis() - lastCheck > 10000) {
    lastCheck = millis();
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("[WiFi] reconnecting");
      WiFi.reconnect();
    }
  }
  delay(50);
}
