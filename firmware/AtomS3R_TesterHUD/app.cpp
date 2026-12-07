/*
 * AtomS3R-CAM TesterHUD 送信機
 *   HIOKI 3244-60 の LCD をカメラで読み取り、確定値を ESP-NOW で XIAO ESP32C3（OLED 表示）へ送る。
 *   調整用にカメラサーバー（AtomS3R_CamServer と同じエンドポイント）と /decode も動かせる。
 *
 * 対象  : M5Stack AtomS3R-CAM (GC0308) / Arduino IDE / M5Stack ボード 3.2.x、ボード "M5AtomS3R"、PSRAM 有効
 * 設定  : config.h（Wi-Fi、USE_WEB_SERVER、ESPNOW_CHANNEL、STABLE_COUNT）
 *
 * 処理の流れ（判定タスク, core 1）
 *   フレーム取得(HVGA 480x320 RGB565) → グレー変換 → tester_decoder（decode7seg.py と同一アルゴリズム）
 *   → 同じ値が STABLE_COUNT 回連続で確定 → ESP-NOW ブロードキャスト（毎フレーム）
 *
 * カメラ関係の注意（AtomS3R_CamServer と同じ）
 *   GC0308 は JPEG 不可 → RGB565 / GPIO18 LOW でカメラ電源 ON / XCLK 20MHz 固定 /
 *   sensor_t 関数は NULL チェック / フレーム長を検証
 *   判定は HVGA(480x320) 前提のため解像度は HVGA 固定
 *
 * エンドポイント（USE_WEB_SERVER=1 のとき）
 *   /             プレビュー・判定結果表示
 *   /decode       判定結果 JSON
 *   /gray.bmp     その場で撮った画像を判定と同じ方法でグレー化（診断用）
 *   /last_in.bmp /last_work.bmp /last_mask.bmp   直前の判定で使った入力・回転補正後・暗画素マスク（診断用）
 *   /capture.bmp /capture.jpg /capture.raw /status /control /reg /reboot   （CamServer と同じ）
 *   :81/stream    MJPEG
 */

#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "img_converters.h"
#include "camera_pins.h"
#include "config.h"
#include "hud_packet.h"
#include "tester_decoder.h"

#ifndef USE_WEB_SERVER
#define USE_WEB_SERVER 1
#endif
#ifndef ESPNOW_CHANNEL
#define ESPNOW_CHANNEL 1
#endif
#ifndef STABLE_COUNT
#define STABLE_COUNT 3
#endif

static Preferences prefs;
static httpd_handle_t httpMain   = NULL;
static httpd_handle_t httpStream = NULL;

static const framesize_t FRAME_SIZE = FRAMESIZE_HVGA;   // 判定は 480x320 固定
static volatile bool g_rebootRequested = false;
static volatile uint32_t g_framesOk = 0;
static volatile uint32_t g_framesBad = 0;
static bool g_apMode = false;
static bool g_espnowOk = false;
static wifi_interface_t g_espnowIf = WIFI_IF_STA;
static const uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// ---------------------------------------------------------------- 判定の共有状態
struct DecodeState {
  thd::Result last;          // 最新フレームの結果
  char confirmedText[24];    // 確定値（"-09.18 V DC" / "BLANK" / ""）
  HudPacket pkt;             // 最後に送ったパケット
  uint32_t confirmedSeenMs;  // 確定値と一致するフレームを最後に読んだ時刻
  uint32_t frames, ngFrames;
  float fps;
};
static DecodeState g_st;
static SemaphoreHandle_t g_stMutex;
static thd::Decoder g_dec;
static uint8_t* g_gray = nullptr;
// 診断用: 直前の判定に使った入力グレー・回転後グレー・マスク
static uint8_t* g_dbgIn = nullptr;
static uint8_t* g_dbgWork = nullptr;
static uint8_t* g_dbgMask = nullptr;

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
  c.xclk_freq_hz = 20000000;            // 16MHz にしないこと
  c.ledc_timer   = LEDC_TIMER_0;
  c.ledc_channel = LEDC_CHANNEL_0;
  c.pixel_format = PIXFORMAT_RGB565;    // GC0308 は JPEG 不可
  c.frame_size   = fs;
  c.jpeg_quality = 12;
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
    cameraPower(false);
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

static camera_fb_t* grabFrame(bool fresh) {
  for (int i = 0; i < 3; i++) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb && fresh) {
      esp_camera_fb_return(fb);
      fb = esp_camera_fb_get();
    }
    if (!fb) { g_framesBad = g_framesBad + 1; continue; }
    if (fb->format == PIXFORMAT_RGB565 &&
        fb->len == (size_t)fb->width * fb->height * 2) {
      g_framesOk = g_framesOk + 1;
      return fb;
    }
    Serial.printf("[CAM] bad frame: fmt=%d len=%u w=%u h=%u\n",
                  fb->format, (unsigned)fb->len, fb->width, fb->height);
    g_framesBad = g_framesBad + 1;
    esp_camera_fb_return(fb);
  }
  return NULL;
}

// ---------------------------------------------------------------- ESP-NOW
static void startEspNow() {
  if (esp_now_init() != ESP_OK) {
    Serial.println("[NOW] esp_now_init failed");
    return;
  }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BCAST, 6);
  peer.channel = 0;            // 現在のチャンネル
  peer.ifidx = g_espnowIf;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("[NOW] add broadcast peer failed");
    return;
  }
  uint8_t ch = 0;
  wifi_second_chan_t sc;
  esp_wifi_get_channel(&ch, &sc);
  g_espnowOk = true;
  Serial.printf("[NOW] ready: broadcast on channel %u (%s)\n", ch, g_espnowIf == WIFI_IF_AP ? "AP" : "STA");
}

// ---------------------------------------------------------------- 判定タスク
static uint32_t clockMs() { return millis(); }

static void* psramAlloc(size_t n) {
  return heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}

static void decodeTask(void*) {
  thd::Hint hint = {false, 0, 0, 0, 0.0f};
  char lastKey[24] = "";
  int count = 0;
  uint32_t lastPrint = 0, fpsT0 = millis(), fpsN = 0;
  HudPacket pkt = {};
  pkt.magic = HUD_MAGIC;
  pkt.ver = HUD_VER;
  pkt.state = HUD_NONE;
  uint32_t confirmedSeen = 0;
  char confirmed[24] = "";
  thd::Result r;

  for (;;) {
    camera_fb_t* fb = grabFrame(false);
    if (!fb) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
    if (fb->width != thd::Decoder::W || fb->height != thd::Decoder::H) {
      esp_camera_fb_return(fb);
      Serial.println("[DEC] frame size is not 480x320");
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }
    thd::rgb565be_to_gray(fb->buf, g_gray, thd::Decoder::W * thd::Decoder::H);
    esp_camera_fb_return(fb);

    uint32_t t0 = millis();
    // 位置の手がかり（直前の OK フレームの桁位置）は NG / BLANK でも捨てずに使う。
    // ただし 3 回続けて読めなければ、1 回だけ全範囲で探し直す。
    static int failStreak = 0;
    const thd::Hint* hp = (hint.valid && failStreak < 3) ? &hint : nullptr;
    if (!hp) failStreak = 0;
    g_dec.decode(g_gray, r, hp);
    r.ms = millis() - t0;
    static uint32_t lastDbg = 0;
    if (g_dbgIn && millis() - lastDbg >= 1000) {   // 診断用コピーは 1 秒に 1 回
      lastDbg = millis();
      const size_t npx = (size_t)thd::Decoder::W * thd::Decoder::H;
      xSemaphoreTake(g_stMutex, portMAX_DELAY);
      memcpy(g_dbgIn, g_gray, npx);
      memcpy(g_dbgWork, g_dec.workGray(), npx);
      const uint8_t* m = g_dec.mask();
      for (size_t i = 0; i < npx; i++) g_dbgMask[i] = m[i] ? 0 : 255;   // 暗画素=黒
      xSemaphoreGive(g_stMutex);
    }
    if (r.status == thd::ST_OK) {
      hint.valid = true;
      hint.x0 = r.x0; hint.yt = r.yt; hint.H = r.H; hint.angle = r.angle;
      failStreak = 0;
    } else if (hp) {
      failStreak++;
    }

    // 安定化: OK/BLANK が同じ内容で STABLE_COUNT 回連続したら確定
    const char* key = (r.status == thd::ST_OK || r.status == thd::ST_BLANK) ? r.text : "";
    if (key[0] && strcmp(key, lastKey) == 0) count++;
    else count = key[0] ? 1 : 0;
    strlcpy(lastKey, key, sizeof(lastKey));
    uint32_t now = millis();
    if (key[0] && count >= STABLE_COUNT) {
      if (strcmp(confirmed, key) != 0) {
        strlcpy(confirmed, key, sizeof(confirmed));
        Serial.printf("[HUD] 確定 >>> %s   (%ums/frame)\n", confirmed, (unsigned)r.ms);
      }
      if (r.status == thd::ST_OK) {
        pkt.state = HUD_VALUE;
        pkt.flags = (r.neg ? HUD_NEG : 0) | (r.mv ? HUD_MV : 0) | (r.ac ? HUD_AC : 0);
        pkt.volts = r.volts;
        strlcpy(pkt.num, r.num, sizeof(pkt.num));
      } else {
        pkt.state = HUD_BLANK;
        pkt.flags = 0;
        pkt.volts = 0;
        pkt.num[0] = 0;
      }
    }
    if (confirmed[0] && strcmp(key, confirmed) == 0) confirmedSeen = now;

    pkt.cur = (uint8_t)r.status;
    pkt.frame_ms = r.ms > 65535 ? 65535 : (uint16_t)r.ms;
    // 送信は loop() から 0.1 秒周期で行う（判定が遅くてもリンクが切れないように）

    fpsN++;
    if (now - fpsT0 >= 2000) {
      float fps = fpsN * 1000.0f / (now - fpsT0);
      fpsT0 = now; fpsN = 0;
      xSemaphoreTake(g_stMutex, portMAX_DELAY);
      g_st.fps = fps;
      xSemaphoreGive(g_stMutex);
    }
    xSemaphoreTake(g_stMutex, portMAX_DELAY);
    g_st.last = r;
    strlcpy(g_st.confirmedText, confirmed, sizeof(g_st.confirmedText));
    g_st.pkt = pkt;
    g_st.confirmedSeenMs = confirmedSeen;
    g_st.frames++;
    if (r.status == thd::ST_NG) g_st.ngFrames++;
    float fps = g_st.fps;
    xSemaphoreGive(g_stMutex);

    if (now - lastPrint >= 3000) {
      lastPrint = now;
      char rs[64];
      thd::Decoder::reasonString(r.reasons, rs, sizeof(rs));
      Serial.printf("[DEC] %.1ffps %ums  now=%s %s %s  確定=%s age=%ums\n", fps, (unsigned)r.ms,
                    r.status == thd::ST_OK ? "OK" : (r.status == thd::ST_BLANK ? "BLANK" : "NG"),
                    r.text, rs, confirmed[0] ? confirmed : "-", (unsigned)(confirmed[0] ? now - confirmedSeen : 0));
      Serial.printf("[DEC] 特徴: 位置 x0=%d yt=%d H=%d  dc=%.2f ac=%.2f sign=%.2f m=%.2f dp=%.2f,%.2f,%.2f  seg=[%s|%s|%s|%s]\n",
                    r.x0, r.yt, r.H, r.f_dc, r.f_ac, r.f_sign, r.f_m, r.f_dp[0], r.f_dp[1], r.f_dp[2],
                    r.segs[0], r.segs[1], r.segs[2], r.segs[3]);
      Serial.printf("[DEC] 内訳 ms: 濃さ=%u 傾き=%u 回転+濃さ=%u 位置=%u 残り=%u (傾き %.2f度)\n",
                    (unsigned)r.t_stage[0], (unsigned)r.t_stage[1], (unsigned)r.t_stage[2],
                    (unsigned)r.t_stage[3], (unsigned)r.t_stage[4], r.angle);
    }
    vTaskDelay(1);
  }
}

// ---------------------------------------------------------------- HTTP 共通
static int queryInt(httpd_req_t* req, const char* key, int def) {
  char q[128], v[32];
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK) return def;
  if (httpd_query_key_value(q, key, v, sizeof(v)) != ESP_OK) return def;
  return (int)strtol(v, NULL, 0);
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

// 8bit グレー BMP を送る（PC 側の decode7seg.py で読める）
static esp_err_t sendGrayBmp(httpd_req_t* req, const uint8_t* gray, int w, int h, bool lock) {
  const size_t hdr = 14 + 40 + 1024, row = (w + 3) & ~3, len = hdr + row * h;
  uint8_t* bmp = (uint8_t*)heap_caps_malloc(len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!bmp) return sendText(req, "500 Internal Server Error", "no memory");
  memset(bmp, 0, hdr);
  auto u16 = [&](size_t o, uint16_t v) { bmp[o] = v & 0xFF; bmp[o + 1] = v >> 8; };
  auto u32 = [&](size_t o, uint32_t v) { for (int i = 0; i < 4; i++) bmp[o + i] = (v >> (8 * i)) & 0xFF; };
  bmp[0] = 'B'; bmp[1] = 'M';
  u32(2, len); u32(10, hdr);
  u32(14, 40); u32(18, w); u32(22, h); u16(26, 1); u16(28, 8); u32(34, row * h); u32(46, 256);
  for (int i = 0; i < 256; i++) { bmp[54 + 4 * i] = bmp[55 + 4 * i] = bmp[56 + 4 * i] = i; }
  if (lock) xSemaphoreTake(g_stMutex, portMAX_DELAY);
  for (int y = 0; y < h; y++) memcpy(bmp + hdr + (size_t)(h - 1 - y) * row, gray + (size_t)y * w, w);  // 下から上へ
  if (lock) xSemaphoreGive(g_stMutex);
  noCache(req);
  httpd_resp_set_type(req, "image/bmp");
  esp_err_t r = httpd_resp_send(req, (const char*)bmp, len);
  free(bmp);
  return r;
}

// その場で撮った画像を、判定処理と同じ方法でグレー化したもの
static esp_err_t grayBmpHandler(httpd_req_t* req) {
  camera_fb_t* fb = grabFrame(true);
  if (!fb) return sendText(req, "503 Service Unavailable", "capture failed");
  const int w = fb->width, h = fb->height;
  uint8_t* gray = (uint8_t*)heap_caps_malloc((size_t)w * h, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!gray) { esp_camera_fb_return(fb); return sendText(req, "500 Internal Server Error", "no memory"); }
  thd::rgb565be_to_gray(fb->buf, gray, w * h);
  esp_camera_fb_return(fb);
  esp_err_t r = sendGrayBmp(req, gray, w, h, false);
  free(gray);
  return r;
}

// 直前の判定で実際に使った画像（入力 / 回転補正後 / 暗画素マスク）
static esp_err_t lastInHandler(httpd_req_t* req) {
  return sendGrayBmp(req, g_dbgIn, thd::Decoder::W, thd::Decoder::H, true);
}
static esp_err_t lastWorkHandler(httpd_req_t* req) {
  return sendGrayBmp(req, g_dbgWork, thd::Decoder::W, thd::Decoder::H, true);
}
static esp_err_t lastMaskHandler(httpd_req_t* req) {
  return sendGrayBmp(req, g_dbgMask, thd::Decoder::W, thd::Decoder::H, true);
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
    "{\"sensor_pid\":\"0x%02x\",\"framesize\":\"hvga\",\"vflip\":%d,\"hmirror\":%d,"
    "\"frames_ok\":%u,\"frames_bad\":%u,\"heap_free\":%u,\"psram_free\":%u,"
    "\"wifi_mode\":\"%s\",\"ip\":\"%s\",\"rssi\":%d,\"espnow\":%s,\"uptime_s\":%lu}",
    s ? s->id.PID : 0,
    s ? s->status.vflip : -1, s ? s->status.hmirror : -1,
    (unsigned)g_framesOk, (unsigned)g_framesBad,
    (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getFreePsram(),
    g_apMode ? "AP" : "STA",
    g_apMode ? WiFi.softAPIP().toString().c_str() : WiFi.localIP().toString().c_str(),
    g_apMode ? 0 : WiFi.RSSI(), g_espnowOk ? "true" : "false", (unsigned long)(millis() / 1000));
  noCache(req);
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_sendstr(req, buf);
}

static esp_err_t decodeHandler(httpd_req_t* req) {
  xSemaphoreTake(g_stMutex, portMAX_DELAY);
  thd::Result r = g_st.last;
  char conf[24];
  strlcpy(conf, g_st.confirmedText, sizeof(conf));
  HudPacket p = g_st.pkt;
  uint32_t frames = g_st.frames, ng = g_st.ngFrames;
  float fps = g_st.fps;
  xSemaphoreGive(g_stMutex);
  char rs[64];
  thd::Decoder::reasonString(r.reasons, rs, sizeof(rs));
  char buf[768];
  snprintf(buf, sizeof(buf),
    "{\"status\":\"%s\",\"text\":\"%s\",\"reasons\":\"%s\",\"confirmed\":\"%s\",\"age_ms\":%u,"
    "\"ms\":%u,\"fps\":%.1f,\"frames\":%u,\"ng_frames\":%u,\"geom\":[%d,%d,%d],\"angle\":%.2f,"
    "\"feat\":{\"sign\":%.2f,\"dc\":%.2f,\"ac\":%.2f,\"m\":%.2f,\"dp\":[%.2f,%.2f,%.2f]},"
    "\"segs\":[\"%s\",\"%s\",\"%s\",\"%s\"],\"espnow\":%s,\"seq\":%u}",
    r.status == thd::ST_OK ? "OK" : (r.status == thd::ST_BLANK ? "BLANK" : "NG"), r.text, rs, conf,
    (unsigned)p.age_ms, (unsigned)r.ms, fps, (unsigned)frames, (unsigned)ng, r.x0, r.yt, r.H, r.angle,
    r.f_sign, r.f_dc, r.f_ac, r.f_m, r.f_dp[0], r.f_dp[1], r.f_dp[2],
    r.segs[0], r.segs[1], r.segs[2], r.segs[3], g_espnowOk ? "true" : "false", (unsigned)p.seq);
  noCache(req);
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_sendstr(req, buf);
}

static esp_err_t controlHandler(httpd_req_t* req) {
  char var[24], val[16];
  if (!queryStr(req, "var", var, sizeof(var)) || !queryStr(req, "val", val, sizeof(val)))
    return sendText(req, "400 Bad Request", "need var & val");
  if (strcmp(var, "framesize") == 0)
    return sendText(req, "400 Bad Request", "TesterHUD は HVGA 固定");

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
<title>TesterHUD</title>
<style>body{font-family:sans-serif;margin:12px;background:#111;color:#eee}
img{max-width:100%;border:1px solid #555}
button{margin:3px;padding:6px 10px}#st{font-size:12px;white-space:pre-wrap;color:#9c9}
#big{font:bold 40px monospace;color:#ff0}#cur{font:16px monospace}</style>
</head><body>
<h3>AtomS3R-CAM TesterHUD</h3>
<div>確定: <span id="big">-</span></div>
<div id="cur"></div>
<div><img id="v" width="480"></div>
<div>
<button onclick="stream()">ストリーム開始</button>
<button onclick="stop()">停止</button>
<a href="/capture.bmp" target="_blank"><button>BMP取得</button></a>
<button onclick="ctl('vflip',tog('vflip'))">上下反転</button>
<button onclick="ctl('hmirror',tog('hmirror'))">左右反転</button>
</div>
<div id="st"></div>
<script>
let S={};
function stream(){document.getElementById('v').src=location.protocol+'//'+location.hostname+':81/stream';}
function stop(){document.getElementById('v').src='';window.stop();}
function tog(k){return S[k]?0:1;}
function ctl(v,x){fetch('/control?var='+v+'&val='+x).then(r=>r.text()).then(t=>{alert(t);st();});}
function st(){fetch('/status').then(r=>r.json()).then(j=>{S=j;}).catch(()=>{});}
function dec(){fetch('/decode').then(r=>r.json()).then(j=>{
 document.getElementById('big').textContent=(j.confirmed||'-')+(j.age_ms>1500?'  (古い '+(j.age_ms/1000).toFixed(1)+'s)':'');
 document.getElementById('cur').textContent='今回: '+j.status+' '+j.text+' '+j.reasons+'  '+j.ms+'ms '+j.fps+'fps';
 document.getElementById('st').textContent=JSON.stringify(j);}).catch(()=>{});}
st();setInterval(dec,500);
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
    vTaskDelay(pdMS_TO_TICKS(150));   // 位置合わせ用なので約 5fps に抑え、判定の負荷を減らす
  }
  return res;
}

static void startServers() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 80;
  cfg.ctrl_port = 32768;
  cfg.max_uri_handlers = 16;
  cfg.stack_size = 8192;
  cfg.core_id = 0;            // Web 処理は core 0（判定タスクは core 1）。ストリーム表示中に判定が止まるのを防ぐ
  cfg.task_priority = 1;      // 判定タスクより高くしない
  const httpd_uri_t uris[] = {
    {"/",            HTTP_GET, indexHandler,      NULL},
    {"/decode",      HTTP_GET, decodeHandler,     NULL},
    {"/capture.bmp", HTTP_GET, captureBmpHandler, NULL},
    {"/gray.bmp",    HTTP_GET, grayBmpHandler,    NULL},
    {"/last_in.bmp",   HTTP_GET, lastInHandler,   NULL},
    {"/last_work.bmp", HTTP_GET, lastWorkHandler, NULL},
    {"/last_mask.bmp", HTTP_GET, lastMaskHandler, NULL},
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
#if USE_WEB_SERVER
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
    g_espnowIf = WIFI_IF_STA;
    Serial.printf("[WiFi] STA IP: %s  RSSI: %d  ch: %d\n",
                  WiFi.localIP().toString().c_str(), (int)WiFi.RSSI(), (int)WiFi.channel());
  } else {
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS, ESPNOW_CHANNEL);
    g_apMode = true;
    g_espnowIf = WIFI_IF_AP;
    Serial.printf("[WiFi] STA failed -> AP mode SSID=%s IP=%s ch=%d\n",
                  AP_SSID, WiFi.softAPIP().toString().c_str(), ESPNOW_CHANNEL);
  }
  if (MDNS.begin(HOSTNAME)) {
    MDNS.addService("http", "tcp", 80);
    Serial.printf("[mDNS] http://%s.local/\n", HOSTNAME);
  }
#else
  // ESP-NOW のみ（Wi-Fi 接続なし）
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  g_espnowIf = WIFI_IF_STA;
  Serial.printf("[WiFi] ESP-NOW only, channel %d\n", ESPNOW_CHANNEL);
#endif
}

// ---------------------------------------------------------------- main
void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== AtomS3R-CAM TesterHUD ===");

  if (!psramFound()) {
    while (true) {
      Serial.println("[ERR] PSRAM not found. Arduino IDE のツールメニューで PSRAM を有効にして再書き込み");
      delay(2000);
    }
  }
  g_stMutex = xSemaphoreCreateMutex();
  g_st.pkt.magic = HUD_MAGIC;
  g_st.pkt.ver = HUD_VER;
  g_st.pkt.state = HUD_NONE;
  g_gray = (uint8_t*)psramAlloc(thd::Decoder::W * thd::Decoder::H);
  g_dec.setClock(clockMs);
#if USE_WEB_SERVER
  g_dbgIn = (uint8_t*)psramAlloc(thd::Decoder::W * thd::Decoder::H);
  g_dbgWork = (uint8_t*)psramAlloc(thd::Decoder::W * thd::Decoder::H);
  g_dbgMask = (uint8_t*)psramAlloc(thd::Decoder::W * thd::Decoder::H);
  if (!g_dbgIn || !g_dbgWork || !g_dbgMask) { g_dbgIn = g_dbgWork = g_dbgMask = nullptr; }
#endif
  if (!g_gray || !g_dec.begin(psramAlloc)) {
    while (true) {
      Serial.println("[ERR] decoder buffer alloc failed (PSRAM)");
      delay(2000);
    }
  }
  Serial.printf("[SYS] PSRAM %u bytes free (after decoder alloc)\n", (unsigned)ESP.getFreePsram());

  prefs.begin("testercam", false);   // CamServer と同じ保存領域（上下左右反転を引き継ぐ）
  if (!initCamera(FRAME_SIZE)) {
    Serial.println("[CAM] init failed 3 times -> restart");
    delay(3000);
    ESP.restart();
  }
  sensor_t* s = esp_camera_sensor_get();
  Serial.printf("[CAM] OK  PID=0x%02x  framesize=hvga(480x320)\n", s ? s->id.PID : 0);
  applySavedSensorSettings();
  for (int i = 0; i < 5; i++) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb) esp_camera_fb_return(fb);
  }

  startWiFi();
  startEspNow();
#if USE_WEB_SERVER
  startServers();
  Serial.println("[HTTP] ready: /  /decode  /capture.bmp  stream: :81/stream");
#endif
  xTaskCreatePinnedToCore(decodeTask, "decode", 16384, NULL, 1, NULL, 1);
  Serial.printf("[DEC] started (STABLE_COUNT=%d)\n", STABLE_COUNT);
}

// 0.1 秒ごとに最新の確定状態を送る
static void sendHudPacket() {
  static uint16_t seq = 0;
  if (!g_espnowOk) return;
  xSemaphoreTake(g_stMutex, portMAX_DELAY);
  HudPacket p = g_st.pkt;
  bool hasConf = g_st.confirmedText[0] != 0;
  uint32_t seen = g_st.confirmedSeenMs;
  float fps = g_st.fps;
  xSemaphoreGive(g_stMutex);
  uint32_t age = hasConf ? millis() - seen : 65535;
  p.age_ms = age > 65535 ? 65535 : (uint16_t)age;
  p.seq = seq++;
  uint8_t ch = 0;
  wifi_second_chan_t sc;
  esp_wifi_get_channel(&ch, &sc);
  p.ch = ch;
  p.fps10 = fps * 10 > 255 ? 255 : (uint8_t)(fps * 10);
  esp_now_send(BCAST, (const uint8_t*)&p, sizeof(p));
}

void loop() {
  static uint32_t lastSend = 0;
  if (millis() - lastSend >= 100) {
    lastSend = millis();
    sendHudPacket();
  }
  if (g_rebootRequested) {
    delay(500);
    ESP.restart();
  }
#if USE_WEB_SERVER
  static uint32_t lastCheck = 0;
  if (!g_apMode && millis() - lastCheck > 10000) {
    lastCheck = millis();
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("[WiFi] reconnecting");
      WiFi.reconnect();
    }
  }
#endif
  delay(10);
}
