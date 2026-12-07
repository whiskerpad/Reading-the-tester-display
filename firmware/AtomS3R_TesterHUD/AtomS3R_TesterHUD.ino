/*
 * AtomS3R-CAM TesterHUD 送信機（HIOKI 3244-60 表示読み取り → ESP-NOW）
 *
 * 本体コードは同じフォルダの app.cpp / tester_decoder.cpp にあります。
 * Arduino IDE ではこの .ino を開けば他のファイルもタブとして開きます。
 * 設定は config.h（Wi-Fi、USE_WEB_SERVER、ESPNOW_CHANNEL、STABLE_COUNT）。
 *
 * ボード: M5Stack > M5AtomS3R、PSRAM: 有効（OPI）、USB CDC On Boot: Enabled
 * 受信・表示側: ../XIAO_C3_HUD_Receiver
 */
