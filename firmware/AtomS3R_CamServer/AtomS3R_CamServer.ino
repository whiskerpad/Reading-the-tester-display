/*
 * 本体コードは同じフォルダの app.cpp にあります。
 * Arduino IDE ではこの .ino を開けば app.cpp / camera_pins.h / config.h もタブとして開きます。
 * Wi-Fi 設定は config.h を編集してください。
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

