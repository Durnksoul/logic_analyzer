"""USB CDC test client for the logic_analyzer firmware.

Install dependency: py -m pip install pyserial
"""

from __future__ import annotations

import argparse
import struct
import sys
import time

import serial
from serial.tools import list_ports


PROJECT_NAME = "logic_analyzer"
BAUDRATE = 115200  # CDC ignores this value; pyserial still requires one.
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


def find_port(requested_port: str | None) -> str | None:
    ports = list(list_ports.comports())
    if requested_port:
        for port in ports:
            if port.device.lower() == requested_port.lower():
                print(f"Selected device: {port.device} - {port.description}")
                return port.device
        print(f"No device: {requested_port} is not currently available.")
        return None

    project_matches = []
    cdc_matches = []
    for port in ports:
        identity = " ".join(
            str(value) for value in (port.device, port.description, port.manufacturer, port.product, port.hwid) if value
        ).lower()
        if PROJECT_NAME in identity:
            project_matches.append(port)
        elif any(name in identity for name in ("usb serial", "virtual com", "usb vid:pid", "usb\\vid_")):
            cdc_matches.append(port)

    matches = project_matches or cdc_matches
    if not matches:
        print("No device: no logic_analyzer or USB CDC COM port found.")
        for port in ports:
            print(f"  {port.device} - {port.description} - {port.hwid}")
        print("Specify the port manually, for example: py usb_test.py --port COM22")
        return None

    selected = matches[0]
    print(f"Selected device: {selected.device} - {selected.description}")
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
            raise RuntimeError("received frame CRC check failed")
        return packet_type, sequence, packet[6 : 6 + length]
    raise TimeoutError("device did not respond within two seconds")


def request(port: serial.Serial, packet_type: int, sequence: int, payload: bytes = b"") -> tuple[int, int, bytes]:
    port.write(make_frame(packet_type, sequence, payload))
    port.flush()
    return receive_frame(port)


def require_ack(reply: tuple[int, int, bytes], command: int, sequence: int) -> None:
    packet_type, reply_sequence, payload = reply
    if packet_type != 0x80 or reply_sequence != sequence or payload != bytes((command, 0)):
        raise RuntimeError(f"unexpected ACK: {reply!r}")


def require_status(reply: tuple[int, int, bytes], sequence: int, expected_capture: int,
                   sample_rate: int, sample_count: int, channel_mask: int) -> None:
    packet_type, reply_sequence, payload = reply
    if packet_type != 0x82 or reply_sequence != sequence or len(payload) != 12:
        raise RuntimeError(f"unexpected STATUS: {reply!r}")
    capture_active = payload[0]
    actual_mask = struct.unpack_from("<H", payload, 2)[0]
    actual_rate, actual_count = struct.unpack_from("<II", payload, 4)
    if (capture_active, actual_rate, actual_count, actual_mask) != (
        expected_capture, sample_rate, sample_count, channel_mask
    ):
        raise RuntimeError(
            f"STATUS mismatch: capture={capture_active}, rate={actual_rate}, "
            f"count={actual_count}, mask=0x{actual_mask:04X}"
        )


def run_basic_test(port: serial.Serial) -> None:
    sample_rate, sample_count, channel_mask = 20_000, 200, 0x0001
    require_ack(request(port, 0x06, 0, b"\x00"), 0x06, 0)
    print("ANALOG MODE OK")
    config = struct.pack("<IIH", sample_rate, sample_count, channel_mask)
    require_ack(request(port, 0x01, 1), 0x01, 1)
    print("PING OK")
    require_ack(request(port, 0x02, 2, config), 0x02, 2)
    print("CONFIG OK")
    require_ack(request(port, 0x03, 3), 0x03, 3)
    print("START OK")
    require_status(request(port, 0x05, 4), 4, 1, sample_rate, sample_count, channel_mask)
    print("STATUS while started OK")
    require_ack(request(port, 0x04, 5), 0x04, 5)
    print("STOP OK")
    require_status(request(port, 0x05, 6), 6, 0, sample_rate, sample_count, channel_mask)
    print("STATUS while stopped OK")


def run_stress_test(port: serial.Serial, iterations: int) -> int:
    successes = timeouts = crc_errors = protocol_errors = 0
    print(f"Starting stress test: {iterations} request cycles")
    for index in range(iterations):
        sequence = index & 0xFF
        command = 0x05 if index % 10 == 9 else 0x01
        try:
            reply = request(port, command, sequence)
            if command == 0x01:
                require_ack(reply, command, sequence)
            elif reply[0] != 0x82 or reply[1] != sequence or len(reply[2]) != 12:
                raise RuntimeError(f"unexpected STATUS: {reply!r}")
            successes += 1
        except TimeoutError:
            timeouts += 1
        except RuntimeError as error:
            if "CRC" in str(error).upper():
                crc_errors += 1
            else:
                protocol_errors += 1
        if (index + 1) % 100 == 0 or index + 1 == iterations:
            print(f"  {index + 1}/{iterations}: OK={successes}, timeout={timeouts}, CRC={crc_errors}, protocol={protocol_errors}")
    print(f"Stress result: OK={successes}, timeout={timeouts}, CRC={crc_errors}, protocol={protocol_errors}")
    return 0 if successes == iterations else 3


def decode_adc_frame(payload: bytes) -> tuple[int, int, list[int]]:
    if len(payload) != 400:
        raise RuntimeError(f"unexpected ADC payload length: {len(payload)}")
    samples = struct.unpack("<200H", payload)
    minimum, maximum = min(samples), max(samples)
    threshold = (minimum + maximum) // 2
    rising_edges = [
        index for index in range(1, len(samples))
        if samples[index - 1] < threshold <= samples[index]
    ]
    periods = [later - earlier for earlier, later in zip(rising_edges, rising_edges[1:])]
    return minimum, maximum, periods


def run_stream_test(port: serial.Serial, seconds: float) -> int:
    start_sequence = 0xE0
    stop_sequence = 0xE1
    frames = bytes_received = missing = sequence_errors = payload_errors = crc_errors = 0
    previous_sequence: int | None = None
    minimum = 4095
    maximum = 0
    period_sum = period_count = 0

    require_ack(request(port, 0x06, 0xDF, b"\x00"), 0x06, 0xDF)
    require_ack(request(port, 0x03, start_sequence), 0x03, start_sequence)
    print(f"ADC stream started for {seconds:.1f} seconds (200 samples / 10 ms frame).")
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        try:
            packet_type, sequence, payload = receive_frame(port, timeout_s=1.0)
        except TimeoutError:
            print("Timed out while waiting for sample data.")
            break
        except RuntimeError as error:
            if "CRC" in str(error).upper():
                crc_errors += 1
                continue
            raise

        if packet_type != 0x90:
            continue
        try:
            frame_min, frame_max, periods = decode_adc_frame(payload)
        except RuntimeError:
            payload_errors += 1
            continue
        if previous_sequence is not None:
            expected_sequence = (previous_sequence + 1) & 0xFF
            if sequence != expected_sequence:
                sequence_errors += 1
                missing += (sequence - expected_sequence) & 0xFF
        previous_sequence = sequence
        minimum = min(minimum, frame_min)
        maximum = max(maximum, frame_max)
        period_sum += sum(periods)
        period_count += len(periods)
        frames += 1
        bytes_received += len(payload)

    # Data frames can still be queued when STOP is sent; read until its ACK arrives.
    port.write(make_frame(0x04, stop_sequence))
    port.flush()
    stop_deadline = time.monotonic() + 2.0
    stopped = False
    while time.monotonic() < stop_deadline:
        packet_type, sequence, payload = receive_frame(port, timeout_s=1.0)
        if packet_type == 0x90:
            continue
        if packet_type == 0x80 and sequence == stop_sequence and payload == b"\x04\x00":
            stopped = True
            break

    rate = bytes_received / seconds
    min_voltage = minimum * 3.3 / 4095
    max_voltage = maximum * 3.3 / 4095
    frequency = 20_000 * period_count / period_sum if period_sum else 0.0
    print(
        f"ADC result: frames={frames}, payload={bytes_received} B, rate={rate:.1f} B/s, "
        f"ADC={minimum}..{maximum} ({min_voltage:.3f}..{max_voltage:.3f} V), "
        f"rising-edge frequency={frequency:.1f} Hz, "
        f"missing={missing}, sequence_errors={sequence_errors}, payload_errors={payload_errors}, CRC={crc_errors}"
    )
    if not stopped:
        print("STOP ACK was not received.")
        return 4
    return 0 if frames > 0 and not (missing or sequence_errors or payload_errors or crc_errors) else 3


def run_digital_test(port: serial.Serial, seconds: float) -> int:
    start_sequence = 0xD0
    stop_sequence = 0xD1
    frame_count = bytes_received = missing = sequence_errors = payload_errors = crc_errors = 0
    high_counts = [0] * 8
    rising_counts = [0] * 8
    previous_levels: int | None = None
    previous_sequence: int | None = None

    require_ack(request(port, 0x06, 0xCF, b"\x01"), 0x06, 0xCF)
    require_ack(request(port, 0x03, start_sequence), 0x03, start_sequence)
    print(f"Digital stream started for {seconds:.1f} seconds (D1-D8 at 20 kHz).")
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        try:
            packet_type, sequence, payload = receive_frame(port, timeout_s=1.0)
        except TimeoutError:
            print("Timed out while waiting for digital data.")
            break
        except RuntimeError as error:
            if "CRC" in str(error).upper():
                crc_errors += 1
                continue
            raise

        if packet_type != 0x90:
            continue
        if len(payload) != 200:
            payload_errors += 1
            continue
        if previous_sequence is not None:
            expected_sequence = (previous_sequence + 1) & 0xFF
            if sequence != expected_sequence:
                sequence_errors += 1
                missing += (sequence - expected_sequence) & 0xFF
        previous_sequence = sequence

        for level in payload:
            for channel in range(8):
                mask = 1 << channel
                if level & mask:
                    high_counts[channel] += 1
                if previous_levels is not None and not (previous_levels & mask) and (level & mask):
                    rising_counts[channel] += 1
            previous_levels = level
        frame_count += 1
        bytes_received += len(payload)

    port.write(make_frame(0x04, stop_sequence))
    port.flush()
    stopped = False
    stop_deadline = time.monotonic() + 2.0
    while time.monotonic() < stop_deadline:
        packet_type, sequence, payload = receive_frame(port, timeout_s=1.0)
        if packet_type == 0x90:
            continue
        if packet_type == 0x80 and sequence == stop_sequence and payload == b"\x04\x00":
            stopped = True
            break

    sample_total = frame_count * 200
    print(f"Digital result: frames={frame_count}, payload={bytes_received} B, missing={missing}, "
          f"sequence_errors={sequence_errors}, payload_errors={payload_errors}, CRC={crc_errors}")
    for channel in range(8):
        high_percent = 100.0 * high_counts[channel] / sample_total if sample_total else 0.0
        frequency = 20_000 * rising_counts[channel] / sample_total if sample_total else 0.0
        print(f"  D{channel + 1}: high={high_percent:.1f}%, rising-edge frequency={frequency:.1f} Hz")
    if not stopped:
        print("STOP ACK was not received.")
        return 4
    return 0 if sample_total and not (missing or sequence_errors or payload_errors or crc_errors) else 3


def main() -> int:
    parser = argparse.ArgumentParser(description="logic_analyzer USB CDC test client")
    parser.add_argument("--port", help="COM port, for example COM22")
    parser.add_argument("--stress", type=int, metavar="COUNT", help="run COUNT PING/STATUS request cycles")
    parser.add_argument("--stream", type=float, metavar="SECONDS", help="run the firmware test data stream for SECONDS")
    parser.add_argument("--digital", type=float, metavar="SECONDS", help="run D1-D8 digital input test for SECONDS")
    args = parser.parse_args()

    device = find_port(args.port)
    if device is None:
        return 1
    selected_tests = sum(value is not None for value in (args.stress, args.stream, args.digital))
    if selected_tests > 1:
        print("use only one of --stress, --stream, or --digital")
        return 1
    if ((args.stress is not None and args.stress <= 0) or
            (args.stream is not None and args.stream <= 0) or
            (args.digital is not None and args.digital <= 0)):
        print("test duration/count must be greater than zero")
        return 1

    try:
        with serial.Serial(device, BAUDRATE, timeout=0.05) as port:
            if args.stress is None:
                if args.stream is None and args.digital is None:
                    run_basic_test(port)
                elif args.stream is not None:
                    return run_stream_test(port, args.stream)
                else:
                    return run_digital_test(port, args.digital)
            else:
                return run_stress_test(port, args.stress)
    except (serial.SerialException, TimeoutError, RuntimeError) as error:
        print(f"Test failed: {error}")
        return 2

    print("USB CDC command/response test passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
