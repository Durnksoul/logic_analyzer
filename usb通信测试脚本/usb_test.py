"""USB CDC test client for the logic_analyzer firmware.

Requirements: py -m pip install pyserial
"""

from __future__ import annotations

import struct
import sys
import time

import serial
from serial.tools import list_ports


PROJECT_NAME = "logic_analyzer"
BAUDRATE = 115200  # CDC ignores this value, but pyserial requires one.
SYNC = b"\xA5\x5A"


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def make_frame(packet_type: int, sequence: int, payload: bytes = b"") -> bytes:
    body = bytes((packet_type, sequence)) + struct.pack("<H", len(payload)) + payload
    return SYNC + body + struct.pack("<H", crc16_ccitt(body))


def find_logic_analyzer_port() -> str | None:
    project_matches = []
    cdc_matches = []
    for port in list_ports.comports():
        identity = " ".join(
            value for value in (port.device, port.description, port.manufacturer, port.product) if value
        ).lower()
        if PROJECT_NAME in identity:
            project_matches.append(port)
        elif "usb serial device" in identity or "virtual com port" in identity:
            cdc_matches.append(port)

    matches = project_matches or cdc_matches
    if not matches:
        print("没有设备：未扫描到 logic_analyzer 或 USB Serial Device 类型的 COM 设备。")
        print("提示：请确认板子已上电、固件已烧录，且设备管理器中出现新的 COM 口。")
        return None

    if len(matches) > 1:
        print("发现多个候选 USB CDC 设备，使用第一个：")

    selected = matches[0]
    print(f"已选择设备：{selected.device} — {selected.description}")
    return selected.device


def receive_frame(port: serial.Serial, timeout_s: float = 2.0) -> tuple[int, int, bytes]:
    deadline = time.monotonic() + timeout_s
    buffer = bytearray()

    while time.monotonic() < deadline:
        buffer.extend(port.read(port.in_waiting or 1))
        start = buffer.find(SYNC)
        if start < 0:
            if len(buffer) > 1:
                del buffer[:-1]
            continue

        if len(buffer) < start + 8:
            continue

        packet_type = buffer[start + 2]
        sequence = buffer[start + 3]
        length = struct.unpack_from("<H", buffer, start + 4)[0]
        total = 8 + length
        if len(buffer) < start + total:
            continue

        packet = bytes(buffer[start : start + total])
        expected_crc = struct.unpack_from("<H", packet, 6 + length)[0]
        actual_crc = crc16_ccitt(packet[2 : 6 + length])
        if expected_crc != actual_crc:
            del buffer[: start + total]
            raise RuntimeError("收到的数据帧 CRC 校验失败")
        return packet_type, sequence, packet[6 : 6 + length]

    raise TimeoutError("设备没有在 2 秒内响应")


def request(port: serial.Serial, packet_type: int, sequence: int, payload: bytes = b"") -> tuple[int, int, bytes]:
    port.write(make_frame(packet_type, sequence, payload))
    port.flush()
    return receive_frame(port)


def main() -> int:
    device = find_logic_analyzer_port()
    if device is None:
        return 1

    try:
        with serial.Serial(device, BAUDRATE, timeout=0.05) as port:
            print("PING  :", request(port, 0x01, 1))

            config = struct.pack("<IIH", 1_000_000, 4096, 0x00FF)
            print("CONFIG:", request(port, 0x02, 2, config))
            print("START :", request(port, 0x03, 3))
            print("STATUS:", request(port, 0x05, 4))
            print("STOP  :", request(port, 0x04, 5))
    except (serial.SerialException, TimeoutError, RuntimeError) as error:
        print(f"测试失败：{error}")
        return 2

    print("USB CDC 命令/响应测试通过。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
