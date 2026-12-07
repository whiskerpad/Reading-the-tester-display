# Reading the tester display — テスターの液晶をカメラで読んで手元の OLED に出す

## Overview (English)

Reads the 7-segment LCD of a **HIOKI 3244-60** pocket multimeter with an **M5Stack AtomS3R-CAM (GC0308)** and shows the value on a small OLED, so you can keep both hands on the probes.

- The camera looks at the LCD through a 45° mirror, which keeps the housing thin.
- Reading runs on the AtomS3R itself, without machine learning: local contrast normalization, tilt correction, a fixed digit-grid model fitted by search, and six segments per digit (a, b, c, e, f, g).
- Safety checks reject a frame instead of guessing (leading digit must be 0–4, unknown segment patterns, intermediate segment darkness, missing or ambiguous decimal point, sign/unit area outside the image). A value is confirmed only after 3 identical readings.
- The confirmed value is broadcast over ESP-NOW every 0.1 s to a **Seeed XIAO ESP32C3** with an **SSD1306 128×64 OLED** (U8g2). The receiver finds the channel automatically and warns when the value is old (OLD / LOST / NO LINK).
- DC and AC voltage ranges only.

The documentation and code comments are in Japanese.

### Blog post (in Japanese) / ブログ記事

- [ESP32でセグメント液晶を画像処理だけで読む](https://survivor2026fire.com/?p=1396)

> This display is an aid only. Do not judge whether a circuit is live from this display alone.

---

## 構成

```
[HIOKI 3244-60] ← ミラー越しに撮影 ← [AtomS3R-CAM：読み取り]  ))) ESP-NOW )))  [XIAO ESP32C3 ＋ OLED：表示]
```

| フォルダ | 内容 |
|---|---|
| `firmware/AtomS3R_TesterHUD/` | 送信機。本体で読み取り、ESP-NOW で送信（調整用のカメラサーバー機能あり） |
| `firmware/XIAO_C3_HUD_Receiver/` | 受信機。OLED に確定値を表示 |
| `firmware/AtomS3R_CamServer/` | 開発初期のカメラサーバー（画像の取得のみ） |
| `tools/decode7seg.py` | 読み取りの基準実装（Python）。保存画像の照合、カメラからの連続判定 |
| `tools/viewer.py` | ブラウザで映像を見ながら静止画を保存 |
| `tools/capture.py` | 静止画の取得（コマンドライン） |
| `tools/explain_images.py` | 判定位置を重ねた説明画像の作成 |
| `docs/DEVELOPMENT.md` | 開発の経緯 |
| `docs/blog01/` | ブログ 1 本目の原稿と図 |

## 必要なもの

| 部品 | 用途 |
|---|---|
| HIOKI 3244-60 | 読み取り対象 |
| M5Stack AtomS3R カメラキット（GC0308 版） | 撮影・読み取り・送信 |
| ミラー（45°に固定） | 液晶の像を横に曲げる |
| 白色 LED 2 個、抵抗、白色フィラメントで印刷した円筒（壁の厚み 1mm） | 照明 |
| Seeed XIAO ESP32C3 | 受信 |
| SSD1306 OLED 128×64（I2C） | 表示 |

## 書き込み

### 送信機（AtomS3R_TesterHUD）

1. `config.h.example` を `config.h` にコピーし、`WIFI_SSID` / `WIFI_PASS`（2.4GHz）を書き換える。調整が終わって Wi-Fi に接続しない場合は `USE_WEB_SERVER 0`。
2. Arduino IDE、M5Stack ボード、ボードは **M5AtomS3R**。PSRAM: **有効**、USB CDC On Boot: **Enabled**。
3. 書き込みモード：本体ボタンを長押しし、緑の LED が点いたら離す。書き込み後は短押しかUSBの抜き差しで起動。
4. シリアルモニタ 115200bps。確定値が変わると `[HUD] 確定 >>> ...`、3 秒ごとに `[DEC]` の行（処理時間・特徴量・内訳）が出る。
5. ブラウザで `http://<IP>/` を開くと、確定値とプレビューが見られる。`/decode` は判定結果の JSON。

| 設定（config.h） | 内容 |
|---|---|
| `USE_WEB_SERVER` | 1：家の Wi-Fi に接続してカメラサーバーも動かす／0：ESP-NOW のみ |
| `ESPNOW_CHANNEL` | Wi-Fi に接続しないときのチャンネル（受信機は自動で合わせる） |
| `STABLE_COUNT` | 同じ値が何回続いたら確定するか（初期値 3） |

ミラー越しに撮るときは、カメラの左右反転（hmirror）を有効にする（ブラウザの画面のボタンで設定、本体に保存される）。

電源は USB-C のほか、4 ピンの端子（赤＝5V、黒＝GND）からも入れられる。USB と 4 ピン側の 5V を同時につながないこと。

### 受信機（XIAO_C3_HUD_Receiver）

1. ボードは **XIAO_ESP32C3**（esp32 by Espressif 3.x）、ライブラリは **U8g2**。
2. 配線：OLED の VCC→3V3、GND→GND、SDA→D4、SCL→D5。
3. `config_rx.h` で表示の向き、I2C アドレス（0x3C）、警告までの時間を変えられる。

| 表示 | 意味 |
|---|---|
| 数値 | 確定値（1.5 秒以上更新がないと点滅し「OLD x.xs」） |
| WAIT | 送信機とつながっているが、まだ値が確定していない |
| ---- / LOST | 5 秒以上、確定値が更新されていない |
| NO LINK | 送信機からの電波が 2 秒届いていない |
| 上段の NG | 直前の読み取りが失敗した |

## PC での確認（tools）

```
pip install numpy pillow
cd tools
python decode7seg.py ..\captures\*.bmp         # 保存画像を判定
python decode7seg.py --debug <画像>            # 判定位置を描いた画像を captures\debug に出力
python decode7seg.py --live --cam 192.168.x.x  # カメラから連続判定（同じ値 3 回で確定）
python viewer.py                               # http://localhost:8000/ で映像を見ながら保存
```

`captures/labels.csv`（ファイル名,正解）を置くと、正解・棄却（値を出さなかった）・誤読（誤った値を出した）を集計する。

読み取りの処理は、`tools/decode7seg.py`（Python）と `firmware/AtomS3R_TesterHUD/tester_decoder.cpp`（C++）で同じ。変更するときは両方を変え、同じ画像で結果が一致することを確かめる。

## 注意

- 個人が趣味で作成したものです。動作・安全性・継続的な保守は保証しません。
- この表示は補助です。充電部かどうかの判断はテスター本体の表示で行い、充電部に近づくときは保護具を着用してください。
- 桁の間隔などのパラメータは HIOKI 3244-60 の表示に合わせています。他のテスターでは調整が必要です。
