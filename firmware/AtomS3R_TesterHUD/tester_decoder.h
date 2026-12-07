// HIOKI 3244-60 LCD 読み取り（decode7seg.py の C++ 移植）
// Arduino / PC 共通。PC 上での検証用に Arduino 依存コードを含まない。
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace thd {

enum Status : uint8_t { ST_NG = 0, ST_OK = 1, ST_BLANK = 2 };

// NG 理由（ビットフラグ）
enum Reason : uint32_t {
  R_NOBAND = 1u << 0,  // 液晶下端の帯が見つからない
  R_UNC    = 1u << 1,  // セグメント中間値（表示切替中）
  R_SEG    = 1u << 2,  // 不明なセグメント
  R_LEAD   = 1u << 3,  // 先頭桁が 0-4 以外
  R_SPACE  = 1u << 4,  // 空白桁
  R_DPAMB  = 1u << 5,  // 小数点が判別できない
  R_NODP   = 1u << 6,  // 小数点なし（見落としの可能性）
  R_SIZE   = 1u << 7,  // 画像サイズ不正
  R_EDGE   = 1u << 8,  // 符号・単位の領域が画像外（液晶が画面の端に寄っている）
};

struct Result {
  Status status;
  uint32_t reasons;
  char text[24];    // 例 "-09.18 V DC"（NG 時も読めた範囲で入る）
  char num[12];     // 例 "-09.18"
  bool neg, mv, ac;
  int dp;           // 小数点位置 0..2（-1 なし）
  float volts;      // OK 時の値 [V]
  // 診断用
  int x0, yt, H;
  float angle;
  float f_sign, f_dc, f_ac, f_m, f_dp[3];
  char segs[4][8];
  uint32_t ms;      // 処理時間（呼び出し側で設定）
  uint32_t t_stage[5];  // 内訳 [ms]: 濃さ, 傾き推定, 回転+濃さ再計算, 積分+帯+位置, 残り（clock 設定時のみ）
};

typedef void* (*AllocFn)(size_t);

// 追跡用ヒント（直前の OK フレームの桁位置）。valid=false なら全範囲探索
struct Hint {
  bool valid;
  int x0, yt, H;
  float angle;   // 直前フレームの傾き。valid のときは傾き推定を省略してこれを使う
};

class Decoder {
 public:
  // 480x320 グレースケール固定（HVGA）
  static const int W = 480;
  static const int H = 320;

  bool begin(AllocFn alloc);
  // 内訳時間計測用の時計（ミリ秒）。未設定なら計測しない
  void setClock(uint32_t (*fn)()) { clock_ = fn; }
  // gray: W*H、上から下へ 1 画素 1 バイト。内部で回転補正のため書き換えはしない
  void decode(const uint8_t* gray, Result& out, const Hint* hint = nullptr);
  static void reasonString(uint32_t r, char* buf, size_t n);
  // 診断用: 直前の decode で使った作業画像（回転補正後のグレー）と暗画素マスク（0/1）
  const uint8_t* workGray() const { return g_; }
  const uint8_t* mask() const { return M_; }

 private:
  uint32_t (*clock_)() = nullptr;
  uint8_t* g_ = nullptr;     // 作業用グレー（回転後）
  uint8_t* t8a_ = nullptr;   // 作業 uint8
  uint8_t* t8b_ = nullptr;
  uint8_t* cgp_ = nullptr;   // 縦方向フィルタ用（行単位処理、転置なし）
  uint8_t* chs_ = nullptr;
  uint16_t* s16a_ = nullptr; // 作業 uint16（9x9 和）
  uint16_t* s16b_ = nullptr;
  int roiY0_ = 0, roiY1_ = H;  // 濃さを計算した行範囲 [roiY0_, roiY1_)
  uint8_t* M_ = nullptr;     // 暗画素マスク
  uint32_t* I_ = nullptr;    // 積分画像 (W+1)*(H+1)
  int16_t* ys_ = nullptr;    // 角度推定用
  int16_t* xs_ = nullptr;
  int32_t* prof_ = nullptr;

  void decodeOnce(const uint8_t* gray, Result& out, const Hint* hint);
  void darkness(const uint8_t* g, int y0, int y1);
  inline float dval(size_t i) const;   // 濃さ（必要な画素だけその場で計算）
  void buildIntegral();
  float imean(float x0, float y0, float x1, float y1) const;
  float bandAngle();
  int bandTop() const;
  float gridScore(int x0, int yt, int Hd) const;
  void locate(int yband, int& bx, int& by, int& bb, const Hint* hint) const;
  float percentileD(int ya, int yb, int xa, int xb, float q) const;
};

// RGB565（esp32-camera のフレーム: 上位バイトが先）→ グレー（PIL の "L" 変換と同一式）
void rgb565be_to_gray(const uint8_t* src, uint8_t* dst, int npix);
// RGB888 → グレー（PC 検証用）
static inline uint8_t rgb_to_gray(uint8_t r, uint8_t g, uint8_t b) {
  return (uint8_t)((r * 19595u + g * 38470u + b * 7471u + 0x8000u) >> 16);
}

}  // namespace thd
