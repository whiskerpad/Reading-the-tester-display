// AtomS3R-CAM (C126-CAM, GC0308) ピン定義
// 出典: https://docs.m5stack.com/en/core/AtomS3R-CAM (PinMap / GC0308)
#pragma once

#define PWDN_GPIO_NUM   -1
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM   21
#define SIOD_GPIO_NUM   12   // CAM_SDA
#define SIOC_GPIO_NUM   9    // CAM_SCL

#define Y9_GPIO_NUM     13   // -> pin_d7
#define Y8_GPIO_NUM     11   // -> pin_d6
#define Y7_GPIO_NUM     17   // -> pin_d5
#define Y6_GPIO_NUM     4    // -> pin_d4
#define Y5_GPIO_NUM     48   // -> pin_d3
#define Y4_GPIO_NUM     46   // -> pin_d2
#define Y3_GPIO_NUM     42   // -> pin_d1
#define Y2_GPIO_NUM     3    // -> pin_d0

#define VSYNC_GPIO_NUM  10
#define HREF_GPIO_NUM   14
#define PCLK_GPIO_NUM   40

// カメラ電源 (POWER_N)。LOW で電源ON。初期化前に必ず LOW にする。
#define POWER_GPIO_NUM  18
