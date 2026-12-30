# BME280-sensing

ラズパイ (I2C) + BME280

Bosch製 環境センサ **BME280** から、専用ライブラリを使用せず、温度・湿度・気圧を取得するスクリプトです。

## 環境・構成
- **SBC**: Raspberry Pi 4 Model B
- **Sensor**: Bosch BME280（I2Cアドレス: `0x76`）
- **使用ライブラリ**: `smbus2`

## 出力例
```text
Temperature: 13.0 ℃
Humidity:    58.6 %
Pressure:    1018.4 hPa
```

## 関連記事
- https://qiita.com/takoyu77/items/2940b7694a40aa849ef1
