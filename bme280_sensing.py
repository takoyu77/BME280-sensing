import time
from smbus2 import SMBus

# I2Cスレーブアドレス
I2C_ADDR = 0x76

# レジスタアドレス
REG_CTRL_HUM = 0xF2
REG_CTRL_MEAS = 0xF4
REG_CONFIG = 0xF5
REG_CALIB_00 = 0x88  # 0x88〜0x9F (24バイト)
REG_CALIB_A1 = 0xA1  # dig_H1 (1バイト)
REG_CALIB_E1 = 0xE1  # dig_H2〜dig_H6 (7バイト)
REG_DATA_START = 0xF7  # 気圧・温度・湿度 生データ (8バイト)


def to_signed(val, bits):
    """指定ビット幅の符号なし数値を符号付き整数(2の補数)に変換"""
    if val >= (1 << (bits - 1)):
        return val - (1 << bits)
    return val


def init_bme280(bus):
    """BME280の初期設定"""
    # 湿度オーバーサンプリング x1 (ctrl_measより前に書く必要がある)
    bus.write_byte_data(I2C_ADDR, REG_CTRL_HUM, 0x01)
    # 温度x1, 気圧x1, Normal mode
    bus.write_byte_data(I2C_ADDR, REG_CTRL_MEAS, 0x27)
    # フィルターOFF, スタンバイ0.5ms
    bus.write_byte_data(I2C_ADDR, REG_CONFIG, 0x00)


def read_calib_params(bus):
    """キャリブレーションパラメータの読み出しと復元"""
    calib = {}
    temp_press = bus.read_i2c_block_data(I2C_ADDR, REG_CALIB_00, 24)
    dig_H1 = bus.read_byte_data(I2C_ADDR, REG_CALIB_A1)
    hum = bus.read_i2c_block_data(I2C_ADDR, REG_CALIB_E1, 7)

    # 温度パラメータ
    calib["dig_T1"] = (temp_press[1] << 8) | temp_press[0]
    calib["dig_T2"] = to_signed((temp_press[3] << 8) | temp_press[2], 16)
    calib["dig_T3"] = to_signed((temp_press[5] << 8) | temp_press[4], 16)

    # 気圧パラメータ
    calib["dig_P1"] = (temp_press[7] << 8) | temp_press[6]
    for i in range(2, 10):
        # dig_P2はインデックス8,9、以降2バイトずつ
        byte_idx = 8 + (i - 2) * 2
        raw_val = (temp_press[byte_idx + 1] << 8) | temp_press[byte_idx]
        calib[f"dig_P{i}"] = to_signed(raw_val, 16)

    # 湿度パラメータ
    calib["dig_H1"] = dig_H1
    calib["dig_H2"] = to_signed((hum[1] << 8) | hum[0], 16)
    calib["dig_H3"] = hum[2]
    calib["dig_H4"] = to_signed((hum[3] << 4) | (hum[4] & 0x0F), 12)
    calib["dig_H5"] = to_signed((hum[5] << 4) | (hum[4] >> 4), 12)
    calib["dig_H6"] = to_signed(hum[6], 8)

    return calib


def read_sensor_data(bus, calib):
    """生データの取得と補正計算を行い、物理量を返す"""
    data = bus.read_i2c_block_data(I2C_ADDR, REG_DATA_START, 8)

    # 生データ抽出 (20bit / 16bit)
    press_raw = (data[0] << 12) | (data[1] << 4) | (data[2] >> 4)
    temp_raw = (data[3] << 12) | (data[4] << 4) | (data[5] >> 4)
    hum_raw = (data[6] << 8) | data[7]

    # --- 1. 温度補正計算 ---
    var1 = (((temp_raw >> 3) - (calib["dig_T1"] << 1)) * calib["dig_T2"]) >> 11
    var2 = (
        (
            ((temp_raw >> 4) - calib["dig_T1"])
            * ((temp_raw >> 4) - calib["dig_T1"])
        )
        >> 12
    ) * calib["dig_T3"] >> 14
    t_fine = var1 + var2
    temp = ((t_fine * 5 + 128) >> 8) / 100.0

    # --- 2. 湿度補正計算 ---
    v_x1 = t_fine - 76800
    v_x1 = (
        (
            (
                (hum_raw << 14)
                - (calib["dig_H4"] << 20)
                - (calib["dig_H5"] * v_x1)
                + 16384
            )
            >> 15
        )
        * (
            (
                (
                    (
                        ((v_x1 * calib["dig_H6"]) >> 10)
                        * (((v_x1 * calib["dig_H3"]) >> 11) + 32768)
                    )
                    >> 10
                )
                + 2097152
            )
            * calib["dig_H2"]
            + 8192
        )
        >> 14
    )
    v_x1 = v_x1 - (
        ((((v_x1 >> 15) * (v_x1 >> 15)) >> 7) * calib["dig_H1"]) >> 4
    )
    v_x1 = max(0, min(419430400, v_x1))
    hum = (v_x1 >> 12) / 1024.0

    # --- 3. 気圧補正計算 ---
    p_var1 = t_fine - 128000
    p_var2 = p_var1 * p_var1 * calib["dig_P6"]
    p_var2 = p_var2 + ((p_var1 * calib["dig_P5"]) << 17)
    p_var2 = p_var2 + (calib["dig_P4"] << 35)
    p_var1 = ((p_var1 * p_var1 * calib["dig_P3"]) >> 8) + (
        (p_var1 * calib["dig_P2"]) << 12
    )
    p_var1 = (((1 << 47) + p_var1) * calib["dig_P1"]) >> 33

    if p_var1 == 0:
        press = 0.0
    else:
        p = 1048576 - press_raw
        p = (((p << 31) - p_var2) * 3125) // p_var1
        p_var1 = (calib["dig_P9"] * (p >> 13) * (p >> 13)) >> 25
        p_var2 = (calib["dig_P8"] * p) >> 19
        p = ((p + p_var1 + p_var2) >> 8) + (calib["dig_P7"] << 4)
        press = p / 25600.0

    return {
        "temperature": round(temp, 1),
        "humidity": round(hum, 1),
        "pressure": round(press, 1),
    }


if __name__ == "__main__":
    with SMBus(1) as bus:
        init_bme280(bus)
        calib = read_calib_params(bus)

        # 設定反映待ちウェイト
        time.sleep(0.1)

        result = read_sensor_data(bus, calib)
        print(f"Temperature: {result['temperature']} ℃")
        print(f"Humidity:    {result['humidity']} %")
        print(f"Pressure:    {result['pressure']} hPa")