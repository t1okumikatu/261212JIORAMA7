# ChargePanel ESP32-S3

じおらまステーションの充電基板用 ESP32-S3 スケッチです。

## 対応ボード

- XIAO ESP32S3
- Arduino-ESP32 3.x
- Adafruit INA219

## セットアップ

1. Arduino IDEで `XIAO_ESP32S3` ボードを選択します。
2. 必要なライブラリをインストールします。
   - Adafruit INA219
   - ESP32 Arduino Core
3. `ChargePanel_S3_D0D1/ChargePanel_S3_D0D1.ino` の `ap_password` を、公開しない独自の8文字以上のパスワードへ変更します。
4. スケッチを検証・書き込みます。

## 使用上の注意

- 配線とポートを確認してから使用してください。
- 起動時に両出力がONになる場合があります。
- 絵筆を組み込む前に充電の動作を確認してください。
- このスケッチは充電基板専用です。CASE4、Train1、Train2へ誤って書き込まないでください。

## ファイル

- `ChargePanel_S3_D0D1/ChargePanel_S3_D0D1.ino` - 充電基板用スケッチ
- `esp32C3 PIN.png` - ESP32-C3 ピン配置
- `esp32S3  pin.png` - ESP32-S3 ピン配置
