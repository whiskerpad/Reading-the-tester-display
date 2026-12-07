/*
 * TesterHUD 受信・表示機（XIAO ESP32C3 + SSD1306 128x64 I2C）
 *
 * - ESP-NOW ブロードキャストを受信（送信機は AtomS3R_TesterHUD）
 * - 送信機のチャンネルが分からないので、受信が途絶えたら 1〜13ch を順に探索し、受信できたら固定
 *   （最後に受信できたチャンネルを保存し、次回はそこから開始）
 * - 安全のため、確定値が古くなったら警告、さらに古くなったら値を消す
 *
 * 画面
 *   上段: 状態（DC/AC、チャンネル、今回フレームの判定 NG 表示）
 *   中段: 確定値（大きい数字）
 *   下段: 単位（V / mV）
 */
#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <Preferences.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <U8g2lib.h>
#include "hud_packet.h"
#include "config_rx.h"

#if DISPLAY_MODE == 1
#define OLED_ROT U8G2_R2
#elif DISPLAY_MODE == 2
#define OLED_ROT U8G2_MIRROR
#elif DISPLAY_MODE == 3
#define OLED_ROT U8G2_MIRROR_VERTICAL
#else
#define OLED_ROT U8G2_R0
#endif

static U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(OLED_ROT, U8X8_PIN_NONE);
static Preferences prefs;

// ---------------------------------------------------------------- 受信
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
static HudPacket g_pkt;
static volatile uint32_t g_rxMs = 0;
static volatile uint32_t g_rxCount = 0;

static void onRecvCommon(const uint8_t* data, int len) {
  if (len != (int)sizeof(HudPacket)) return;
  HudPacket p;
  memcpy(&p, data, sizeof(p));
  if (p.magic != HUD_MAGIC || p.ver != HUD_VER) return;
  p.num[sizeof(p.num) - 1] = 0;
  portENTER_CRITICAL(&g_mux);
  g_pkt = p;
  g_rxMs = millis();
  g_rxCount = g_rxCount + 1;
  portEXIT_CRITICAL(&g_mux);
}

#if ESP_IDF_VERSION_MAJOR >= 5
static void onRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  (void)info;
  onRecvCommon(data, len);
}
#else
static void onRecv(const uint8_t* mac, const uint8_t* data, int len) {
  (void)mac;
  onRecvCommon(data, len);
}
#endif

// ---------------------------------------------------------------- チャンネル探索
static uint8_t g_ch = 1;
static bool g_locked = false;
static uint32_t g_lastHop = 0;

static void setChannel(uint8_t ch) {
  g_ch = ch;
  esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
}

static void updateChannel(uint32_t now, bool link) {
  if (link) {
    if (!g_locked) {
      g_locked = true;
      if (prefs.getUChar("ch", 0) != g_ch) prefs.putUChar("ch", g_ch);
      Serial.printf("[RX] locked on channel %u\n", g_ch);
    }
    return;
  }
  if (g_locked) {
    g_locked = false;
    g_lastHop = now;
    Serial.println("[RX] link lost -> scanning");
  }
  if (now - g_lastHop >= SCAN_DWELL_MS) {
    g_lastHop = now;
    setChannel(g_ch % 13 + 1);
  }
}

// ---------------------------------------------------------------- 表示
static void drawCentered(const char* s, int y) {
  int w = u8g2.getStrWidth(s);
  u8g2.drawStr((128 - w) / 2, y, s);
}

static void drawScreen(uint32_t now) {
  HudPacket p;
  uint32_t rxMs, rxCount;
  portENTER_CRITICAL(&g_mux);
  p = g_pkt;
  rxMs = g_rxMs;
  rxCount = g_rxCount;
  portEXIT_CRITICAL(&g_mux);

  // now を取った後に受信割り込みが入ると rxMs > now になり、符号なしの差が巨大値になる → 符号付きで比較
  const int32_t since = (int32_t)(now - rxMs);
  const bool link = rxCount > 0 && since < (int32_t)LINK_TIMEOUT_MS;
  // 受信からの経過分も加算した確定値の古さ
  const uint32_t age = (uint32_t)p.age_ms + (rxCount && since > 0 ? (uint32_t)since : 0);
  const bool blink = (now / 400) % 2;
  char buf[32];

  u8g2.clearBuffer();

  // ---- 上段
  u8g2.setFont(u8g2_font_6x10_tf);
  if (!link) {
    snprintf(buf, sizeof(buf), "SEARCH  CH%u", g_ch);
    u8g2.drawStr(0, 9, buf);
  } else {
    if (p.state == HUD_VALUE) u8g2.drawStr(0, 9, (p.flags & HUD_AC) ? "AC" : "DC");
    snprintf(buf, sizeof(buf), "ch%u", g_ch);
    u8g2.drawStr(128 - u8g2.getStrWidth(buf), 9, buf);
    if (p.cur == 0 && blink) u8g2.drawStr(30, 9, "NG");   // 今回フレームは読めていない
    if (p.state == HUD_VALUE && age > AGE_WARN_MS && age <= AGE_LOST_MS) {
      // 古い値の警告（反転表示）
      snprintf(buf, sizeof(buf), "OLD %.1fs", age / 1000.0f);
      int w = u8g2.getStrWidth(buf);
      u8g2.drawBox(52 - 2, 0, w + 4, 11);
      u8g2.setDrawColor(0);
      u8g2.drawStr(52, 9, buf);
      u8g2.setDrawColor(1);
    }
  }
  u8g2.drawHLine(0, 12, 128);

  // ---- 中段・下段
  if (!link) {
    u8g2.setFont(u8g2_font_helvB18_tr);
    drawCentered("NO LINK", 44);
  } else if (p.state == HUD_NONE) {
    u8g2.setFont(u8g2_font_helvB18_tr);
    drawCentered("WAIT", 44);
  } else if (p.state == HUD_BLANK || age > AGE_LOST_MS) {
    u8g2.setFont(u8g2_font_logisoso28_tn);
    drawCentered("----", 48);
    u8g2.setFont(u8g2_font_6x10_tf);
    drawCentered(p.state == HUD_BLANK ? "range change" : "LOST", 63);
  } else {
    // 古い値は点滅させて注意を引く
    bool show = age <= AGE_WARN_MS || blink;
    if (show) {
      u8g2.setFont(u8g2_font_logisoso28_tn);
      if (u8g2.getStrWidth(p.num) > 104) u8g2.setFont(u8g2_font_logisoso24_tn);
      int w = u8g2.getStrWidth(p.num);
      u8g2.drawStr((104 - w) / 2, 48, p.num);
    }
    u8g2.setFont(u8g2_font_helvB10_tr);
    const char* unit = (p.flags & HUD_MV) ? "mV" : "V";
    u8g2.drawStr(128 - u8g2.getStrWidth(unit), 48, unit);
    u8g2.setFont(u8g2_font_6x10_tf);
    snprintf(buf, sizeof(buf), "%ums/f %.1ffps", (unsigned)p.frame_ms, p.fps10 / 10.0f);
    u8g2.drawStr(0, 63, buf);
  }
  u8g2.sendBuffer();
}

// ---------------------------------------------------------------- main
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== TesterHUD receiver (XIAO ESP32C3) ===");

  u8g2.setI2CAddress(OLED_I2C_ADDR << 1);
  u8g2.begin();
  u8g2.setBusClock(400000);
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_helvB10_tr);
  u8g2.drawStr(0, 20, "TesterHUD");
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr(0, 40, "starting...");
  u8g2.sendBuffer();

  prefs.begin("hudrx", false);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  uint8_t ch = prefs.getUChar("ch", 1);
  if (ch < 1 || ch > 13) ch = 1;
  setChannel(ch);
  if (esp_now_init() != ESP_OK) {
    Serial.println("[RX] esp_now_init failed");
    u8g2.clearBuffer();
    u8g2.drawStr(0, 30, "ESP-NOW init failed");
    u8g2.sendBuffer();
    while (true) delay(1000);
  }
  esp_now_register_recv_cb(onRecv);
  g_lastHop = millis();
  Serial.printf("[RX] MAC %s  start channel %u\n", WiFi.macAddress().c_str(), ch);
}

void loop() {
  static uint32_t lastDraw = 0, lastLog = 0, lastSeq = 0;
  uint32_t now = millis();
  uint32_t rxMs, rxCount;
  portENTER_CRITICAL(&g_mux);
  rxMs = g_rxMs;
  rxCount = g_rxCount;
  portEXIT_CRITICAL(&g_mux);
  bool link = rxCount > 0 && (int32_t)(now - rxMs) < (int32_t)LINK_TIMEOUT_MS;
  updateChannel(now, link);
  // 受信中は送信機が通知するチャンネルに合わせる（探索中の取り違え対策）
  if (link) {
    uint8_t pch;
    portENTER_CRITICAL(&g_mux);
    pch = g_pkt.ch;
    portEXIT_CRITICAL(&g_mux);
    if (pch >= 1 && pch <= 13 && pch != g_ch) {
      Serial.printf("[RX] channel %u -> %u (sender)\n", g_ch, pch);
      setChannel(pch);
      prefs.putUChar("ch", pch);
    }
  }

  if (now - lastDraw >= 50) {
    lastDraw = now;
    drawScreen(now);
  }
  if (now - lastLog >= 1000) {
    lastLog = now;
    HudPacket p;
    portENTER_CRITICAL(&g_mux);
    p = g_pkt;
    portEXIT_CRITICAL(&g_mux);
    Serial.printf("[RX] link=%d ch=%u(tx %u) pkts/s=%u state=%u num=%s flags=%u age=%ums cur=%u tx=%.1ffps %ums/f\n",
                  link, g_ch, p.ch, (unsigned)(rxCount - lastSeq), p.state, p.num, p.flags, p.age_ms, p.cur,
                  p.fps10 / 10.0f, (unsigned)p.frame_ms);
    lastSeq = rxCount;
  }
  delay(5);
}
