#!/usr/bin/env python3
import time
import math
import smbus

MPU_ADDR = 0x68
BUS_NUM = 1

PWR_MGMT_1 = 0x6B
CONFIG = 0x1A
GYRO_CONFIG = 0x1B
ACCEL_CONFIG = 0x1C

ACCEL_XOUT_H = 0x3B
GYRO_XOUT_H = 0x43

bus = smbus.SMBus(BUS_NUM)


def write_byte(reg, value):
    bus.write_byte_data(MPU_ADDR, reg, value)


def read_i16(reg):
    high = bus.read_byte_data(MPU_ADDR, reg)
    low = bus.read_byte_data(MPU_ADDR, reg + 1)
    value = (high << 8) | low
    if value >= 32768:
        value -= 65536
    return value


def setup_mpu6050():
    write_byte(PWR_MGMT_1, 0x00)
    time.sleep(0.1)

    # Low pass filter
    write_byte(CONFIG, 0x03)

    # Gyro +/-250 deg/s
    write_byte(GYRO_CONFIG, 0x00)

    # Accel +/-2g
    write_byte(ACCEL_CONFIG, 0x00)

    time.sleep(0.1)


def read_mpu6050():
    ax_raw = read_i16(ACCEL_XOUT_H)
    ay_raw = read_i16(ACCEL_XOUT_H + 2)
    az_raw = read_i16(ACCEL_XOUT_H + 4)

    gx_raw = read_i16(GYRO_XOUT_H)
    gy_raw = read_i16(GYRO_XOUT_H + 2)
    gz_raw = read_i16(GYRO_XOUT_H + 4)

    ax_ms2 = ax_raw / 16384.0 * 9.80665
    ay_ms2 = ay_raw / 16384.0 * 9.80665
    az_ms2 = az_raw / 16384.0 * 9.80665

    gx_dps = gx_raw / 131.0
    gy_dps = gy_raw / 131.0
    gz_dps = gz_raw / 131.0

    gz_rads = math.radians(gz_dps)

    return ax_ms2, ay_ms2, az_ms2, gx_dps, gy_dps, gz_dps, gz_rads


def main():
    print("MPU6050 test started")
    print("Keep robot still first, then rotate it by hand.")
    setup_mpu6050()

    while True:
        ax, ay, az, gx, gy, gz, gz_rad = read_mpu6050()

        print(
            f"ACCEL m/s2: "
            f"x={ax: .3f}, y={ay: .3f}, z={az: .3f} | "
            f"GYRO deg/s: "
            f"x={gx: .3f}, y={gy: .3f}, z={gz: .3f} | "
            f"gyro_z rad/s={gz_rad: .4f}"
        )

        time.sleep(0.1)


if __name__ == "__main__":
    main()
