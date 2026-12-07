// HIOKI 3244-60 LCD 読み取り（decode7seg.py の C++ 移植）
// アルゴリズム・定数は tools/decode7seg.py と同一。変更時は両方を合わせること。
#include "tester_decoder.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace thd {

// ------------------------------------------------------------------ 定数（480x320 基準）
static const float MASK_T = 0.30f;
static const int CLOSE_K = 33;
static const int BOX_K = 9;
static const float KP = 0.66f, KW = 0.50f, SLANT = 0.06f;
static const int H_MIN = 85, H_MAX = 165;

struct R4 { float u0, u1, v0, v1; };
// a b c e f g（d はベゼル影のため不使用）
static const R4 SEG[6] = {
    {0.30, 0.70, 0.02, 0.10},  // a
    {0.78, 0.96, 0.18, 0.38},  // b
    {0.76, 0.94, 0.60, 0.80},  // c
    {0.04, 0.22, 0.60, 0.80},  // e
    {0.04, 0.22, 0.18, 0.38},  // f
    {0.30, 0.70, 0.44, 0.53},  // g
};
static const char SEGNAME[6] = {'a', 'b', 'c', 'e', 'f', 'g'};
static const R4 HOLES[2] = {{0.34, 0.66, 0.18, 0.38}, {0.34, 0.66, 0.60, 0.80}};
static const R4 R_SIGN = {-0.36, -0.12, 0.42, 0.54};
static const R4 R_DC = {-0.36, -0.12, 0.02, 0.11};
static const R4 R_AC = {-0.36, -0.15, 0.20, 0.35};
static const R4 R_M = {2.62, 2.86, 0.78, 0.92};
static const float DP_HW = 0.05f, DP_V0 = 0.84f, DP_V1 = 0.965f;
static const float TH_ON = 0.50f, TH_SIGN = 0.40f, TH_DC = 0.40f, TH_AC = 0.22f, TH_M = 0.12f, TH_DP = 0.15f;
static const float UNC_LO = 0.30f, UNC_HI = 0.62f;
static const int MIN_SEGS = 6;

// セグメントビット a=1 b=2 c=4 e=8 f=16 g=32 → 文字
static char lutDigit(uint8_t m) {
  switch (m) {
    case 1 | 2 | 4 | 8 | 16: return '0';
    case 2 | 4: return '1';
    case 1 | 2 | 8 | 32: return '2';
    case 1 | 2 | 4 | 32: return '3';
    case 2 | 4 | 16 | 32: return '4';
    case 1 | 4 | 16 | 32: return '5';
    case 1 | 4 | 8 | 16 | 32: return '6';
    case 1 | 2 | 4: return '7';
    case 1 | 2 | 4 | 16: return '7';
    case 1 | 2 | 4 | 8 | 16 | 32: return '8';
    case 1 | 2 | 4 | 16 | 32: return '9';
    case 0: return ' ';
    default: return '?';
  }
}

// 偶数丸め（Python round と同じ）。v >= 0 前提（呼び出し側でクランプ済み）。libm を使わず高速
static inline int pyround(float v) {
  int i = (int)v;
  float f = v - (float)i;
  if (f > 0.5f) return i + 1;
  if (f < 0.5f) return i;
  return (i & 1) ? i + 1 : i;
}
static inline float round2(double v) { return (float)(nearbyint(v * 100.0) / 100.0); }
static inline int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

// ------------------------------------------------------------------ 1次元 max/min フィルタ（端は複製）
// van Herk / Gil-Werman 法: 窓幅に依らず 1 画素あたり比較 3 回
static const int LINE_MAX = 480 + 64;
static uint8_t s_ext[LINE_MAX], s_gp[LINE_MAX], s_hs[LINE_MAX];

template <bool IS_MAX>
static inline uint8_t op8(uint8_t a, uint8_t b) { return IS_MAX ? (a > b ? a : b) : (a < b ? a : b); }

template <bool IS_MAX>
static void rowMinMax(const uint8_t* src, uint8_t* dst, int w, int h, int k) {
  const int r = k / 2, m = w + 2 * r;
  for (int y = 0; y < h; y++) {
    const uint8_t* s = src + (size_t)y * w;
    uint8_t* d = dst + (size_t)y * w;
    for (int j = 0; j < m; j++) s_ext[j] = s[clampi(j - r, 0, w - 1)];
    for (int j = 0; j < m; j++) s_gp[j] = (j % k == 0) ? s_ext[j] : op8<IS_MAX>(s_gp[j - 1], s_ext[j]);
    for (int j = m - 1; j >= 0; j--)
      s_hs[j] = (j == m - 1 || (j + 1) % k == 0) ? s_ext[j] : op8<IS_MAX>(s_hs[j + 1], s_ext[j]);
    for (int i = 0; i < w; i++) d[i] = op8<IS_MAX>(s_hs[i], s_gp[i + k - 1]);  // 窓 ext[i..i+k-1]
  }
}


// ------------------------------------------------------------------ 初期化
bool Decoder::begin(AllocFn alloc) {
  const size_t n = (size_t)W * H;
  g_ = (uint8_t*)alloc(n);
  t8a_ = (uint8_t*)alloc(n);
  t8b_ = (uint8_t*)alloc(n);
  cgp_ = (uint8_t*)alloc((size_t)(H + CLOSE_K) * W);
  chs_ = (uint8_t*)alloc((size_t)(H + CLOSE_K) * W);
  s16a_ = (uint16_t*)alloc(n * sizeof(uint16_t));
  s16b_ = (uint16_t*)alloc(n * sizeof(uint16_t));
  M_ = (uint8_t*)alloc(n);
  I_ = (uint32_t*)alloc((size_t)(W + 1) * (H + 1) * sizeof(uint32_t));
  ys_ = (int16_t*)alloc(n * sizeof(int16_t));
  xs_ = (int16_t*)alloc(n * sizeof(int16_t));
  prof_ = (int32_t*)alloc(3 * H * sizeof(int32_t));
  return g_ && t8a_ && t8b_ && cgp_ && chs_ && s16a_ && s16b_ && M_ && I_ && ys_ && xs_ && prof_;
}

void rgb565be_to_gray(const uint8_t* src, uint8_t* dst, int npix) {
  for (int i = 0; i < npix; i++) {
    uint8_t hb = src[2 * i], lb = src[2 * i + 1];
    uint8_t r = hb & 0xF8;
    uint8_t g = (uint8_t)(((hb & 0x07) << 5) | ((lb & 0xE0) >> 3));
    uint8_t b = (uint8_t)((lb & 0x1F) << 3);
    dst[i] = rgb_to_gray(r, g, b);
  }
}

// 縦方向 max/min（端は複製）。van Herk/Gil-Werman を「行ベクトル」単位で行い、転置を使わない。
// PSRAM 上では列方向アクセス（転置）が非常に遅いため、常に行の先頭から順に読み書きする。
template <bool IS_MAX>
static void colMinMax(const uint8_t* src, uint8_t* dst, int w, int h, int k, uint8_t* gp, uint8_t* hs) {
  const int r = k / 2, m = h + 2 * r;
  auto srow = [&](int j) { return src + (size_t)clampi(j - r, 0, h - 1) * w; };
  for (int j = 0; j < m; j++) {
    const uint8_t* s = srow(j);
    uint8_t* g = gp + (size_t)j * w;
    if (j % k == 0) {
      memcpy(g, s, w);
    } else {
      const uint8_t* gprev = g - w;
      for (int x = 0; x < w; x++) g[x] = op8<IS_MAX>(gprev[x], s[x]);
    }
  }
  for (int j = m - 1; j >= 0; j--) {
    const uint8_t* s = srow(j);
    uint8_t* hv = hs + (size_t)j * w;
    if (j == m - 1 || (j + 1) % k == 0) {
      memcpy(hv, s, w);
    } else {
      const uint8_t* hnext = hv + w;
      for (int x = 0; x < w; x++) hv[x] = op8<IS_MAX>(hnext[x], s[x]);
    }
  }
  for (int i = 0; i < h; i++) {
    const uint8_t* a = hs + (size_t)i * w;
    const uint8_t* b = gp + (size_t)(i + k - 1) * w;
    uint8_t* d = dst + (size_t)i * w;
    for (int x = 0; x < w; x++) d[x] = op8<IS_MAX>(a[x], b[x]);
  }
}

// ------------------------------------------------------------------ 濃さマップ
// 濃さマップ（暗画素マスク M_ と 9x9 和 s16b_）を行範囲 [y0, y1) について計算する。
// 範囲外の M_ は 0。closing(33)+平均(9) の影響範囲は上下 16+16+4=36 行なので、
// その分だけ余分に計算して捨てれば、全体を計算した場合と同じ結果になる。
static const int ROI_PAD = 36;

void Decoder::darkness(const uint8_t* g, int y0, int y1) {
  y0 = clampi(y0, 0, H);
  y1 = clampi(y1, 0, H);
  const int ya = y0 - ROI_PAD < 0 ? 0 : y0 - ROI_PAD;
  const int yb = y1 + ROI_PAD > H ? H : y1 + ROI_PAD;
  const int hh = yb - ya;
  const uint8_t* gs = g + (size_t)ya * W;
  // closing（max→min, 33x33）。部分画像 W x hh で計算（作業領域は先頭から使う）
  rowMinMax<true>(gs, t8a_, W, hh, CLOSE_K);                    // 横方向 max
  colMinMax<true>(t8a_, t8b_, W, hh, CLOSE_K, cgp_, chs_);       // 縦方向 max
  colMinMax<false>(t8b_, t8a_, W, hh, CLOSE_K, cgp_, chs_);      // 縦方向 min
  rowMinMax<false>(t8a_, t8b_, W, hh, CLOSE_K);                  // 横方向 min → B（t8b_）
  // 9x9 の和（整数）: 横和 s16a_（部分画像）→ 縦和 s16b_（画像全体の座標）
  const int r = BOX_K / 2;
  for (int y = 0; y < hh; y++) {
    const uint8_t* bp = t8b_ + (size_t)y * W;
    uint16_t* o = s16a_ + (size_t)y * W;
    uint16_t sum = 0;
    for (int j = -r; j <= r; j++) sum += bp[clampi(j, 0, W - 1)];
    for (int x = 0; x < W; x++) {
      o[x] = sum;
      sum += bp[clampi(x + r + 1, 0, W - 1)] - bp[clampi(x - r, 0, W - 1)];
    }
  }
  {
    uint16_t* acc = s16b_ + (size_t)ya * W;
    for (int x = 0; x < W; x++) acc[x] = 0;
    for (int j = -r; j <= r; j++) {
      const uint16_t* row = s16a_ + (size_t)clampi(j, 0, hh - 1) * W;
      for (int x = 0; x < W; x++) acc[x] += row[x];
    }
    for (int y = 1; y < hh; y++) {
      const uint16_t* prev = s16b_ + (size_t)(ya + y - 1) * W;
      const uint16_t* add = s16a_ + (size_t)clampi(y + r, 0, hh - 1) * W;
      const uint16_t* sub = s16a_ + (size_t)clampi(y - r - 1, 0, hh - 1) * W;
      uint16_t* o = s16b_ + (size_t)(ya + y) * W;
      for (int x = 0; x < W; x++) o[x] = prev[x] + add[x] - sub[x];
    }
  }
  // 暗画素: 濃さ = 1 - 81g/max(和,81) > 0.3  ⇔  810g < 7*max(和,81)（整数比較）
  memset(M_, 0, (size_t)W * H);
  const int kk = BOX_K * BOX_K;
  for (int y = y0; y < y1; y++) {
    const uint8_t* gr = g + (size_t)y * W;
    const uint16_t* sr = s16b_ + (size_t)y * W;
    uint8_t* mr = M_ + (size_t)y * W;
    for (int x = 0; x < W; x++) {
      int b = sr[x] < kk ? kk : sr[x];
      mr[x] = (10 * kk * (int)gr[x] < 7 * b) ? 1 : 0;
    }
  }
  roiY0_ = y0;
  roiY1_ = y1;
}

inline float Decoder::dval(size_t i) const {
  const float kk = (float)(BOX_K * BOX_K);
  float b = s16b_[i] < BOX_K * BOX_K ? kk : (float)s16b_[i];
  float d = 1.0f - kk * (float)g_[i] / b;
  return d < 0 ? 0 : (d > 1 ? 1 : d);
}

void Decoder::buildIntegral() {
  const int W1 = W + 1;
  for (int x = 0; x <= W; x++) I_[x] = 0;
  for (int y = 1; y <= H; y++) {
    uint32_t row = 0;
    I_[(size_t)y * W1] = 0;
    const uint8_t* m = M_ + (size_t)(y - 1) * W;
    for (int x = 1; x <= W; x++) {
      row += m[x - 1];
      I_[(size_t)y * W1 + x] = I_[(size_t)(y - 1) * W1 + x] + row;
    }
  }
}

float Decoder::imean(float x0, float y0, float x1, float y1) const {
  int ix0 = pyround(fminf(fmaxf(x0, 0), W)), ix1 = pyround(fminf(fmaxf(x1, 0), W));
  int iy0 = pyround(fminf(fmaxf(y0, 0), H)), iy1 = pyround(fminf(fmaxf(y1, 0), H));
  if (ix1 <= ix0 || iy1 <= iy0) return 0.0f;
  const int W1 = W + 1;
  uint32_t s = I_[(size_t)iy1 * W1 + ix1] - I_[(size_t)iy0 * W1 + ix1] - I_[(size_t)iy1 * W1 + ix0] +
               I_[(size_t)iy0 * W1 + ix0];
  return (float)s / (float)((ix1 - ix0) * (iy1 - iy0));
}

// ------------------------------------------------------------------ 傾き推定
float Decoder::bandAngle() {
  const int xa = W / 10, xb = 9 * W / 10;
  int n = 0;
  for (int y = 0; y < H; y++)
    for (int x = xa; x < xb; x++)
      if (M_[(size_t)y * W + x]) { ys_[n] = (int16_t)y; xs_[n] = (int16_t)x; n++; }
  if (n < 100) return 0.0f;
  int64_t bestV = -1;
  float bestDeg = 0.0f;
  const int xc0 = W / 2;
  for (int i = 0; i <= 64; i++) {
    float deg = -8.0f + i * 0.25f;
    // 固定小数点（16bit）で y - tan*x を計算（浮動小数点の丸め関数を使わず高速化）
    const int32_t tq = (int32_t)lround(tan(deg * M_PI / 180.0) * 65536.0);
    memset(prof_, 0, sizeof(int32_t) * 3 * H);
    for (int k = 0; k < n; k++) {
      int32_t v = ((int32_t)ys_[k] << 16) - tq * ((int32_t)xs_[k] - xc0);
      int yy = ((v + 32768) >> 16) + H;
      if (yy >= 0 && yy < 3 * H) prof_[yy]++;
    }
    int64_t v = 0;
    for (int k = 0; k < 3 * H; k++) v += (int64_t)prof_[k] * prof_[k];
    if (v > bestV) { bestV = v; bestDeg = deg; }
  }
  return bestDeg;
}

// 液晶下端の暗い帯（ほぼ全幅が暗い行が8行以上）の上端。decode7seg.py band_top() と同一。
// 桁の下端はこの帯より上にあり、locate() で桁の位置と一緒に探す
int Decoder::bandTop() const {
  const int xa = W / 8, xb = 7 * W / 8, n = xb - xa;
  int s = -1;
  for (int y = 0; y <= H; y++) {
    bool on = false;
    if (y < H) {
      int c = 0;
      for (int x = xa; x < xb; x++) c += M_[(size_t)y * W + x];
      on = (double)c / n > 0.85;
    }
    if (on && s < 0) s = y;
    if (!on && s >= 0) {
      if (s > H * 0.4 && (y - s >= 8 || (y == H && y - s >= 4))) return s;
      s = -1;
    }
  }
  return -1;
}

// ------------------------------------------------------------------ 桁モデル当てはめ
static inline void segRect(float cx, float yt, float Hd, const R4& r, float* q) {
  float wc = KW * Hd;
  float sh = -SLANT * ((r.v0 + r.v1) / 2 - 0.5f) * Hd;
  q[0] = cx + r.u0 * wc + sh; q[1] = yt + r.v0 * Hd; q[2] = cx + r.u1 * wc + sh; q[3] = yt + r.v1 * Hd;
}

float Decoder::gridScore(int x0, int yt, int Hd) const {
  const float P = KP * Hd, wc = KW * Hd;
  float sc = 0, q[4];
  for (int d = 0; d < 4; d++) {
    float cx = x0 + d * P;
    for (int s = 0; s < 6; s++) {
      segRect(cx, yt, Hd, SEG[s], q);
      float v = imean(q[0], q[1], q[2], q[3]);
      sc += 0.25f * (v > 0.5f ? 1 : 0) - (v < 1 - v ? v : 1 - v);
    }
    for (int h = 0; h < 2; h++) {
      segRect(cx, yt, Hd, HOLES[h], q);
      sc -= 1.5f * imean(q[0], q[1], q[2], q[3]);
    }
    if (d < 3) sc -= 2 * imean(cx + wc + 3, yt + 0.1f * Hd, cx + P - 3, yt + 0.85f * Hd);
  }
  return sc;
}

// 桁の下端 yb・高さ・1桁目の左端 x0 を探す。decode7seg.py locate() と同一（追跡は C++ のみ）
static const int YB_SPAN = 80;   // 帯の上端からこの行数上までを桁の下端の候補にする
static const int N_TOP = 8;      // 粗い探索の上位何か所を詰めるか
void Decoder::locate(int yband, int& bx, int& by, int& bb, const Hint* hint) const {
  float best = -1e9f;
  bx = 0; by = 0; bb = 0;
  auto tryAt = [&](int x0, int yt, int yb) {
    float s = gridScore(x0, yt, yb - yt);
    if (s > best) { best = s; bx = x0; by = yt; bb = yb; }
  };
  if (hint && hint->valid) {
    // 追跡: 前フレーム（OK）の位置の近傍のみ 1px 刻みで探索
    const int hb = hint->yt + hint->H;
    for (int yb = hb - 4; yb <= hb + 4; yb++)
      for (int Hd = hint->H - 6; Hd <= hint->H + 6; Hd++) {
        if (Hd < H_MIN || Hd > H_MAX || yb - Hd < 0 || yb > yband) continue;
        for (int x0 = hint->x0 - 12; x0 <= hint->x0 + 12; x0++) tryAt(x0, yb - Hd, yb);
      }
    if (best > -1e9f) return;
  }
  // 4おきに粗く探し、点数の上位 N_TOP か所をそれぞれ ±3 で2回詰める（decode7seg.py と同じ順序）
  struct Cand { float s; int x0, yt, yb; };
  Cand top[N_TOP]; int nTop = 0;
  for (int yb = yband - YB_SPAN; yb <= yband; yb += 4)
    for (int Hd = H_MIN; Hd <= H_MAX; Hd += 4) {
      int yt = yb - Hd;
      if (yt < 0) continue;
      int xmax = (int)(W - 3 * KP * Hd - KW * Hd);
      for (int x0 = -10; x0 <= xmax; x0 += 4) {
        float s = gridScore(x0, yt, Hd);
        if (nTop < N_TOP || s > top[nTop - 1].s) {
          int i = nTop < N_TOP ? nTop++ : N_TOP - 1;
          while (i > 0 && top[i - 1].s < s) { top[i] = top[i - 1]; i--; }
          top[i] = {s, x0, yt, yb};
        }
      }
    }
  for (int c = 0; c < nTop; c++) {
    float cb = top[c].s; int cx = top[c].x0, cy = top[c].yt, cyb = top[c].yb;
    for (int it = 0; it < 2; it++) {
      const int px = cx, py = cy, pb = cyb;
      for (int yb = pb - 3; yb <= pb + 3; yb++)
        for (int yt = py - 3; yt <= py + 3; yt++) {
          int Hd = yb - yt;
          if (Hd < H_MIN || Hd > H_MAX) continue;
          for (int x0 = px - 3; x0 <= px + 3; x0++) {
            float s = gridScore(x0, yt, Hd);
            if (s > cb) { cb = s; cx = x0; cy = yt; cyb = yb; }
          }
        }
    }
    if (cb > best) { best = cb; bx = cx; by = cy; bb = cyb; }
  }
}

static int cmpf(const void* a, const void* b) {
  float x = *(const float*)a, y = *(const float*)b;
  return x < y ? -1 : (x > y ? 1 : 0);
}

float Decoder::percentileD(int ya, int yb, int xa, int xb, float q) const {
  ya = clampi(ya, roiY0_, roiY1_); yb = clampi(yb, roiY0_, roiY1_); xa = clampi(xa, 0, W); xb = clampi(xb, 0, W);
  if (yb <= ya || xb <= xa) return 0.0f;
  int n = (yb - ya) * (xb - xa);
  float* v = (float*)malloc(sizeof(float) * n);
  if (!v) return 0.0f;
  int k = 0;
  for (int y = ya; y < yb; y++)
    for (int x = xa; x < xb; x++) v[k++] = dval((size_t)y * W + x);
  qsort(v, n, sizeof(float), cmpf);
  double pos = (n - 1) * (double)q / 100.0;
  int lo = (int)floor(pos), hi = lo + 1 < n ? lo + 1 : lo;
  double r = v[lo] + (v[hi] - v[lo]) * (pos - lo);
  free(v);
  return (float)r;
}

// ------------------------------------------------------------------ 判定本体
void Decoder::decode(const uint8_t* gray, Result& out, const Hint* hint) {
  decodeOnce(gray, out, hint);
  // 追跡中に基準線（液晶下端の帯）が見つからなければ、位置が大きくずれたとみなし全範囲で判定し直す。
  // 表示切替中の NG / BLANK はやり直さない（位置は変わっていないため）。
  // 追跡のまま NG が続く場合の全範囲探索は呼び出し側で行う（Hint を渡さない）。
  if (hint && hint->valid && (out.reasons & R_NOBAND)) decodeOnce(gray, out, nullptr);
}

void Decoder::decodeOnce(const uint8_t* gray, Result& out, const Hint* hint) {
  memset(&out, 0, sizeof(out));
  out.status = ST_NG;
  out.dp = -1;
  const size_t n = (size_t)W * H;

  uint32_t tk = clock_ ? clock_() : 0;
  auto lap = [&](int i) {
    if (!clock_) return;
    uint32_t t = clock_();
    out.t_stage[i] = t - tk;
    tk = t;
  };
  memcpy(g_, gray, n);
  const bool tracking = hint && hint->valid;
  // 追跡中は、直前の桁位置の周辺の行だけ濃さを計算（桁上端-8 〜 桁下端+TRACK_BELOW）
  // 桁下端と暗い帯の間に液晶窓の下枠や影（ミラー筐体で最大約50行）があるため、帯まで含める
  static const int TRACK_BELOW = 90;
  int ry0 = 0, ry1 = H;
  if (tracking) {
    ry0 = hint->yt - 8;
    ry1 = hint->yt + hint->H + TRACK_BELOW;
  }
  float ang;
  if (tracking) {
    ang = hint->angle;       // 追跡中は傾き推定を省略し、直前の値を使う
  } else {
    darkness(g_, ry0, ry1);  // 全範囲
    lap(0);
    ang = bandAngle();
  }
  out.angle = ang;
  lap(1);
  if (fabsf(ang) > 0.3f) {
    // 中央値（PIL の fillcolor=int(np.median(g)) と同じ）
    uint32_t hist[256] = {0};
    for (size_t i = 0; i < n; i++) hist[gray[i]]++;
    size_t c = 0; int m1 = -1, m2 = -1;
    for (int v = 0; v < 256; v++) {
      c += hist[v];
      if (m1 < 0 && c >= n / 2) m1 = v;          // n/2 番目（1始まり）
      if (m2 < 0 && c >= n / 2 + 1) { m2 = v; break; }
    }
    uint8_t fill = (uint8_t)((m1 + m2) / 2);
    // PIL Image.rotate(ang, BILINEAR) と同じ写像（反時計回り）
    float rr = -ang * (float)M_PI / 180.0f;
    float a = cosf(rr), b = sinf(rr), d = -sinf(rr), e = cosf(rr);
    float cx = W / 2.0f, cy = H / 2.0f;
    float cc = a * (-cx) + b * (-cy) + cx, ff = d * (-cx) + e * (-cy) + cy;
    // 濃さの計算に使う行だけ回転する（追跡中は液晶周辺のみ）
    const int rya = clampi(ry0 - ROI_PAD, 0, H), ryb = clampi(ry1 + ROI_PAD, 0, H);
    for (int y = rya; y < ryb; y++) {
      for (int x = 0; x < W; x++) {
        float sx = a * (x + 0.5f) + b * (y + 0.5f) + cc;
        float sy = d * (x + 0.5f) + e * (y + 0.5f) + ff;
        uint8_t v = fill;
        if (sx >= 0 && sx < W && sy >= 0 && sy < H) {
          float fx = sx - 0.5f, fy = sy - 0.5f;
          int x0 = (int)(fx + 1.0f) - 1, y0 = (int)(fy + 1.0f) - 1;   // floor（fx >= -0.5）
          float tx = fx - x0, ty = fy - y0;
          int xa = clampi(x0, 0, W - 1), xb = clampi(x0 + 1, 0, W - 1);
          int ya = clampi(y0, 0, H - 1), yb = clampi(y0 + 1, 0, H - 1);
          float p = gray[(size_t)ya * W + xa] * (1 - tx) + gray[(size_t)ya * W + xb] * tx;
          float q = gray[(size_t)yb * W + xa] * (1 - tx) + gray[(size_t)yb * W + xb] * tx;
          float r = p * (1 - ty) + q * ty;
          v = (uint8_t)(r + 0.5f);
        }
        g_[(size_t)y * W + x] = v;
      }
    }
    darkness(g_, ry0, ry1);
  } else if (tracking) {
    darkness(g_, ry0, ry1);
  }
  lap(2);
  buildIntegral();

  int yband = bandTop();
  if (yband < 0) {
    out.reasons |= R_NOBAND;
    return;
  }
  int x0, yt, yb;
  locate(yband, x0, yt, yb, hint);
  lap(3);
  const int Hd = yb - yt;
  const float P = KP * Hd, wc = KW * Hd;
  out.x0 = x0; out.yt = yt; out.H = Hd;

  auto ind = [&](const R4& r) {
    return round2(imean(x0 + r.u0 * Hd, yt + r.v0 * Hd, x0 + r.u1 * Hd, yt + r.v1 * Hd));
  };
  out.f_sign = ind(R_SIGN);
  out.f_dc = ind(R_DC);
  out.f_ac = round2(percentileD((int)(yt + R_AC.v0 * Hd), (int)(yt + R_AC.v1 * Hd),
                                (int)fmaxf(0.0f, x0 + R_AC.u0 * Hd), (int)fmaxf(0.0f, x0 + R_AC.u1 * Hd), 95));
  {
    int ya = clampi((int)(yt + R_M.v0 * Hd), 0, H), yb2 = clampi((int)(yt + R_M.v1 * Hd), 0, H);
    int xa = (int)fmaxf(0.0f, x0 + R_M.u0 * Hd), xb = (int)fminf((float)W, x0 + R_M.u1 * Hd);
    float m = 0;
    if (xb > xa && yb2 > ya) {
      int cnt = 0;
      for (int x = xa; x < xb; x++) {
        for (int y = ya; y < yb2; y++)
          if (M_[(size_t)y * W + x]) { cnt++; break; }
      }
      m = round2((double)cnt / (xb - xa));
    }
    out.f_m = m;
  }
  for (int k = 0; k < 3; k++) {
    float xc = x0 + k * P + wc + (P - wc) / 2 - 0.03f * Hd;
    out.f_dp[k] = round2(percentileD((int)(yt + DP_V0 * Hd), (int)(yt + DP_V1 * Hd),
                                     (int)fmaxf(0.0f, xc - DP_HW * Hd), (int)(xc + DP_HW * Hd), 97));
  }

  char ds[5] = {0};
  int totalSegs = 0;
  bool unc = false;
  for (int k = 0; k < 4; k++) {
    float cx = x0 + k * P, q[4];
    uint8_t mask = 0;
    int ns = 0;
    for (int s = 0; s < 6; s++) {
      segRect(cx, yt, Hd, SEG[s], q);
      float v = imean(q[0], q[1], q[2], q[3]);
      if (v >= TH_ON) { mask |= (uint8_t)(1 << s); out.segs[k][ns++] = SEGNAME[s]; }
      if (v > UNC_LO && v < UNC_HI) unc = true;
    }
    out.segs[k][ns] = 0;
    totalSegs += ns;
    ds[k] = lutDigit(mask);
  }

  // AC: ~ 記号があり DC 記号(==)がはっきりしない場合。それ以外は DC（DC 記号は画角で薄くなるため必須にしない）
  bool isAc = out.f_ac >= TH_AC && out.f_dc < TH_DC;
  if (totalSegs < MIN_SEGS) {
    out.status = ST_BLANK;
    strcpy(out.text, "BLANK");
    return;
  }

  uint32_t rs = 0;
  // 符号・記号（左側）や mV の m（右側）の領域が画像外だと見落とすので値を出さない
  if (x0 + R_SIGN.u0 * Hd < 0 || x0 + R_M.u1 * Hd > W) rs |= R_EDGE;
  if (unc) rs |= R_UNC;
  if (strchr(ds, '?')) rs |= R_SEG;
  if (!strchr("01234", ds[0]) || ds[0] == 0) rs |= R_LEAD;
  if (strchr(ds, ' ')) rs |= R_SPACE;
  int order[3] = {0, 1, 2};
  for (int i = 0; i < 3; i++)       // 降順ソート（安定）
    for (int j = 0; j < 2 - i; j++)
      if (out.f_dp[order[j]] < out.f_dp[order[j + 1]]) { int t = order[j]; order[j] = order[j + 1]; order[j + 1] = t; }
  int dp = -1;
  if (out.f_dp[order[0]] >= TH_DP) {
    if (out.f_dp[order[1]] <= 0.6f * out.f_dp[order[0]]) dp = order[0];
    else rs |= R_DPAMB;
  }
  out.neg = out.f_sign >= TH_SIGN;
  out.mv = out.f_m >= TH_M;
  out.ac = isAc;
  out.dp = dp;
  bool alldig = true;
  for (int k = 0; k < 4; k++) if (ds[k] < '0' || ds[k] > '9') alldig = false;
  if (dp < 0 && rs == 0 && (out.mv || !alldig || atoi(ds) < 420)) rs |= R_NODP;

  char* p = out.num;
  if (out.neg) *p++ = '-';
  for (int k = 0; k < 4; k++) {
    *p++ = ds[k];
    if (k == dp) *p++ = '.';
  }
  *p = 0;
  snprintf(out.text, sizeof(out.text), "%s %s %s", out.num, out.mv ? "mV" : "V", out.ac ? "AC" : "DC");
  out.reasons = rs;
  lap(4);
  if (rs) return;
  double v = strtod(out.num, nullptr);
  out.volts = (float)(out.mv ? v / 1000.0 : v);
  out.status = ST_OK;
}

void Decoder::reasonString(uint32_t r, char* buf, size_t n) {
  static const char* names[] = {"NOBAND", "UNC", "SEG?", "LEAD", "SPACE", "DP?", "NODP", "SIZE", "EDGE"};
  buf[0] = 0;
  for (int i = 0; i < 9; i++)
    if (r & (1u << i)) {
      if (buf[0]) strncat(buf, ",", n - strlen(buf) - 1);
      strncat(buf, names[i], n - strlen(buf) - 1);
    }
}

}  // namespace thd
