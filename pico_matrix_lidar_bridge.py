# MicroPython bridge for Raspberry Pi Pico + DFRobot Matrix Lidar SEN0628.
#
# Copy this file to the Pico as main.py. It reads the sensor over I2C and
# prints rows like "Y0: 123,456,..." for matrix_lidar_heatmap.py on the PC.

from machine import I2C, Pin
import struct
import time


I2C_ID = 0
SDA_PIN = 4
SCL_PIN = 5
I2C_FREQ = 100000
SENSOR_ADDR = 0x33
MATRIX_SIZE = 8

STATUS_SUCCESS = 0x53
STATUS_FAILED = 0x63
CMD_SET_MODE = 0x01
CMD_ALL_DATA = 0x02


i2c = I2C(I2C_ID, sda=Pin(SDA_PIN), scl=Pin(SCL_PIN), freq=I2C_FREQ)


def send_packet(cmd, args=()):
    payload = bytes(args)
    arg_count = len(payload) + 1
    packet = bytes((0x55, (arg_count >> 8) & 0xFF, arg_count & 0xFF, cmd)) + payload
    i2c.writeto(SENSOR_ADDR, packet)


def read_exact(length):
    return i2c.readfrom(SENSOR_ADDR, length)


def recv_packet(expected_cmd, timeout_ms=8000):
    deadline = time.ticks_add(time.ticks_ms(), timeout_ms)

    while time.ticks_diff(deadline, time.ticks_ms()) > 0:
        status = read_exact(1)[0]
        if status not in (STATUS_SUCCESS, STATUS_FAILED):
            time.sleep_ms(17)
            continue

        header = read_exact(3)
        cmd = header[0]
        length = (header[2] << 8) | header[1]
        payload = read_exact(length) if length else b""

        if cmd != expected_cmd:
            continue

        if status == STATUS_FAILED:
            code = payload[0] if payload else -1
            raise RuntimeError("sensor command failed: {}".format(code))

        return payload

    raise RuntimeError("timeout waiting for command {}".format(expected_cmd))


def set_matrix_mode(size):
    send_packet(CMD_SET_MODE, (0, 0, 0, size))
    recv_packet(CMD_SET_MODE)
    time.sleep(5)


def get_all_data(size):
    send_packet(CMD_ALL_DATA)
    payload = recv_packet(CMD_ALL_DATA, timeout_ms=1000)
    expected = size * size * 2
    if len(payload) < expected:
        raise RuntimeError("short frame: {} bytes".format(len(payload)))

    return struct.unpack("<" + "H" * (size * size), payload[:expected])


def print_frame(values, size):
    for y in range(size):
        start = y * size
        row = values[start : start + size]
        print("Y{}: {},".format(y, ",".join(str(value) for value in row)))

    print("------------------------------")


def main():
    print("Pico Matrix Lidar bridge starting")
    print("I2C devices:", [hex(device) for device in i2c.scan()])

    set_matrix_mode(MATRIX_SIZE)
    print("init success")

    while True:
        try:
            values = get_all_data(MATRIX_SIZE)
            print_frame(values, MATRIX_SIZE)
        except Exception as exc:
            print("read error:", exc)

        time.sleep_ms(100)


main()
