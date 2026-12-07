/*
 * TesterHUD 受信・表示機（XIAO ESP32C3 + SSD1306 128x64 I2C OLED）
 *
 * AtomS3R-CAM（AtomS3R_TesterHUD）が ESP-NOW で送る確定値を OLED に表示する。
 * 本体コードは同じフォルダの receiver.cpp。設定は config_rx.h。
 *
 * ボード: XIAO_ESP32C3（esp32 by Espressif Systems 3.x）
 * ライブラリ: U8g2（ライブラリマネージャで "U8g2" をインストール）
 * 配線: OLED VCC-3V3, GND-GND, SDA-D4(GPIO6), SCL-D5(GPIO7)
 */
