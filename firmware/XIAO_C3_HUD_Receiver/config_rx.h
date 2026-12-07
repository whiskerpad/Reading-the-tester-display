// 受信・表示機の設定
#pragma once

// OLED の向き: 0=通常, 1=180度回転, 2=左右反転（ハーフミラー越しに見る場合など）, 3=上下反転
#define DISPLAY_MODE      0

// OLED の I2C アドレス（7bit）。多くの SSD1306 は 0x3C、一部 0x3D
#define OLED_I2C_ADDR     0x3C

// 確定値が読めなくなってからの扱い [ms]
#define AGE_WARN_MS       1500   // これを超えたら「古い」警告を表示（値は表示したまま）
#define AGE_LOST_MS       5000   // これを超えたら値を消して "----"
// 送信機からのパケットが途絶えたと判断する時間 [ms]
#define LINK_TIMEOUT_MS   2000   // 送信機は 0.1 秒周期で送信
// チャンネル探索: 1 チャンネルあたりの待ち時間 [ms]
#define SCAN_DWELL_MS     300
