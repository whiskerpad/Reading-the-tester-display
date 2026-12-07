// AtomS3R(送信) → XIAO ESP32C3(受信) の ESP-NOW パケット定義
// 送信側・受信側で同じファイルを使うこと
#pragma once
#include <stdint.h>

#define HUD_MAGIC 0x44554854u  // "THUD"
#define HUD_VER   2

enum HudState : uint8_t {
  HUD_NONE  = 0,  // まだ確定値なし
  HUD_VALUE = 1,  // 確定値あり（num/volts 有効）
  HUD_BLANK = 2,  // 表示なし（レンジ切替中など）で確定
};

enum HudFlags : uint8_t {
  HUD_NEG = 1 << 0,  // マイナス
  HUD_MV  = 1 << 1,  // mV（なければ V）
  HUD_AC  = 1 << 2,  // AC（なければ DC）
};

struct __attribute__((packed)) HudPacket {
  uint32_t magic;     // HUD_MAGIC
  uint8_t  ver;       // HUD_VER
  uint8_t  state;     // HudState（確定状態）
  uint8_t  cur;       // 今回フレームの判定 0=NG 1=OK 2=BLANK
  uint8_t  flags;     // HudFlags（確定値の属性）
  uint16_t seq;       // 送信ごとに +1
  uint16_t age_ms;    // 確定値が最後に読み取れてからの経過時間（上限 65535）
  uint16_t frame_ms;  // 1フレームの判定処理時間
  float    volts;     // 確定値 [V]
  char     num[10];   // 確定値の表示文字列（例 "-09.18"）
  uint8_t  ch;        // 送信機の Wi-Fi チャンネル（受信側はこれに合わせる）
  uint8_t  fps10;     // 判定レート x10
};
