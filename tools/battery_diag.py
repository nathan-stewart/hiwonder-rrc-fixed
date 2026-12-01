#!/usr/bin/env python3
"""Standalone serial utility for the RRC firmware battery and motor diagnostics.

Examples:
  battery_diag.py --port /dev/ttyUSB0 voltage 10500
  battery_diag.py --port /dev/ttyUSB0 status
  battery_diag.py --port /dev/ttyUSB0 motor 0 0.5
  battery_diag.py --port /dev/ttyUSB0 stop
  battery_diag.py --port /dev/ttyUSB0 diag rgb-status autonomous

Requires pyserial. ``voltage`` requires a firmware build with
BATTERY_SHUTDOWN_DIAGNOSTIC=1. It changes only the voltage used by the battery
protection policy; reported pack voltage remains the real ADC measurement.
"""

import argparse
import math
import struct
import sys
import time


FUNC_SYS = 0x00
FUNC_LED = 0x01
FUNC_MOTOR = 0x03

LED_RGB1_DEVICE = 0x02
LED_RGB1_SEMANTIC_STATUS = 0x02
RGB1_STATUS_IDS = {
    "initializing": 0x00,
    "idle": 0x01,
    "autonomous": 0x02,
}

MOTOR_SINGLE = 0x00
MOTOR_STOP_MULTI = 0x03
MOTOR_UVLO_STATUS = 0x09
MOTOR_SHUTDOWN_STATUS = 0x0A
MOTOR_DIAGNOSTIC_VOLTAGE = 0x0B

SYS_BATTERY_VOLTAGE = 0x04
MOTOR_UVLO_STATUS_REPLY = 0x89
MOTOR_SHUTDOWN_STATUS_REPLY = 0x8A
MOTOR_DIAGNOSTIC_VOLTAGE_REPLY = 0x8B
MOTOR_FIRMWARE_ID = 0x0C
MOTOR_FIRMWARE_ID_REPLY = 0x8C


def crc8_maxim(data):
    """Match checksum_crc8() and its CRC-8/MAXIM lookup table in firmware."""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8C if crc & 1 else 0)
    return crc & 0xFF


def encode_packet(function, payload):
    body = bytes((function, len(payload))) + payload
    return b"\xAA\x55" + body + bytes((crc8_maxim(body),))


class PacketParser:
    """Incremental parser for AA 55 FUNC LEN DATA CRC firmware frames."""

    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        packets = []
        while True:
            start = self.buffer.find(b"\xAA\x55")
            if start < 0:
                self.buffer[:] = self.buffer[-1:] if self.buffer.endswith(b"\xAA") else b""
                break
            if start:
                del self.buffer[:start]
            if len(self.buffer) < 5:
                break
            length = self.buffer[3]
            frame_length = length + 5
            if len(self.buffer) < frame_length:
                break
            frame = bytes(self.buffer[:frame_length])
            del self.buffer[:frame_length]
            body = frame[2:-1]
            if crc8_maxim(body) == frame[-1]:
                packets.append((frame[2], frame[4:-1]))
        return packets


def hex_bytes(data):
    return " ".join(f"{byte:02X}" for byte in data)


class DiagnosticPort:
    def __init__(self, serial_port, log_hex=False):
        self.serial = serial_port
        self.log_hex = log_hex
        self.parser = PacketParser()

    def send(self, function, payload):
        frame = encode_packet(function, payload)
        if self.log_hex:
            print(f"TX {hex_bytes(frame)}")
        self.serial.write(frame)
        self.serial.flush()

    def receive_until(self, timeout):
        deadline = time.monotonic() + timeout
        packets = []
        while time.monotonic() < deadline:
            chunk = self.serial.read(max(1, min(256, self.serial.in_waiting)))
            if not chunk:
                continue
            if self.log_hex:
                print(f"RX {hex_bytes(chunk)}")
            packets.extend(self.parser.feed(chunk))
        return packets


def print_battery_status(packets):
    battery_mv = None
    uvlo = None
    shutdown = None
    diagnostic_voltage = None
    firmware_identity = None

    for function, payload in packets:
        if function == FUNC_SYS and len(payload) == 3 and payload[0] == SYS_BATTERY_VOLTAGE:
            battery_mv = struct.unpack_from("<H", payload, 1)[0]
        elif function == FUNC_MOTOR and payload:
            if payload[0] == MOTOR_FIRMWARE_ID_REPLY and 2 <= len(payload) <= 64:
                try:
                    firmware_identity = payload[1:].decode("ascii")
                except UnicodeDecodeError:
                    firmware_identity = "invalid non-ASCII reply"
            elif payload[0] == MOTOR_UVLO_STATUS_REPLY and len(payload) == 12:
                uvlo = {
                    "accepted": payload[1],
                    "threshold_mv": struct.unpack_from("<H", payload, 2)[0],
                    "persistence_ms": struct.unpack_from("<I", payload, 4)[0],
                    "grace_ms": struct.unpack_from("<I", payload, 8)[0],
                }
            elif payload[0] == MOTOR_SHUTDOWN_STATUS_REPLY and len(payload) == 19:
                shutdown = {
                    "mode": payload[1],
                    "reason": payload[2],
                    "remaining_ms": struct.unpack_from("<I", payload, 3)[0],
                    "threshold_mv": struct.unpack_from("<H", payload, 7)[0],
                    "persistence_ms": struct.unpack_from("<I", payload, 9)[0],
                    "grace_ms": struct.unpack_from("<I", payload, 13)[0],
                    "pi_power_cutoff": payload[17],
                    "diagnostic_build": payload[18],
                }
            elif payload[0] == MOTOR_DIAGNOSTIC_VOLTAGE_REPLY and len(payload) == 5:
                diagnostic_voltage = {
                    "accepted": payload[1],
                    "enabled": payload[2],
                    "millivolts": struct.unpack_from("<H", payload, 3)[0],
                }

    if firmware_identity is None:
        print("RRC firmware identity: no 0x8C reply (older firmware may not support it)")
    else:
        print(f"RRC firmware identity: {firmware_identity}")

    if battery_mv is None:
        print("Battery telemetry: no SYS battery packet received")
    else:
        print(f"Battery telemetry: {battery_mv / 1000:.3f} V ({battery_mv} mV)")

    if uvlo is None:
        print("UVLO config: no 0x89 reply received")
    else:
        print(
            f"UVLO config: {uvlo['threshold_mv']} mV; "
            f"persistence {uvlo['persistence_ms']} ms; "
            f"Pi grace {uvlo['grace_ms']} ms; accepted={bool(uvlo['accepted'])}"
        )

    if shutdown is None:
        print("Protection state: no 0x8A reply received")
    else:
        modes = {0: "running", 1: "pending", 2: "retrieval", 3: "battery protection"}
        reasons = {0: "none", 1: "host", 2: "undervoltage"}
        mode_name = modes.get(shutdown["mode"], f"unknown({shutdown['mode']})")
        reason_name = reasons.get(shutdown["reason"], f"unknown({shutdown['reason']})")
        print(
            f"Protection state: {mode_name}; reason={reason_name}; "
            f"threshold={shutdown['threshold_mv']} mV; "
            f"persistence={shutdown['persistence_ms']} ms"
        )
        print(
            f"  Pi power cutoff exposed: {bool(shutdown['pi_power_cutoff'])}; "
            f"diagnostic build: {bool(shutdown['diagnostic_build'])}"
        )

    if diagnostic_voltage is None:
        print("Injected policy voltage: no 0x8B reply (diagnostic build may be absent)")
    else:
        value = f"{diagnostic_voltage['millivolts']} mV" if diagnostic_voltage["enabled"] else "disabled"
        print(
            f"Injected policy voltage: {value}; "
            f"accepted={bool(diagnostic_voltage['accepted'])}"
        )


def run_command(port, args):
    if args.command == "voltage":
        if not 1000 <= args.millivolts <= 20000:
            raise ValueError("voltage must be in the firmware diagnostic range 1000..20000 mV")
        payload = bytes((MOTOR_DIAGNOSTIC_VOLTAGE, 1)) + struct.pack("<H", args.millivolts)
        port.send(FUNC_MOTOR, payload)
        packets = port.receive_until(args.timeout)
        replies = [p for f, p in packets if f == FUNC_MOTOR and p[:1] == bytes((MOTOR_DIAGNOSTIC_VOLTAGE_REPLY,))]
        if not replies:
            raise RuntimeError("No 0x8B reply; this command requires BATTERY_SHUTDOWN_DIAGNOSTIC=1 firmware")
        reply = replies[-1]
        if len(reply) != 5:
            raise RuntimeError(f"Malformed 0x8B reply: {hex_bytes(reply)}")
        print(
            f"Policy voltage injection {'enabled' if reply[2] else 'disabled'} at "
            f"{struct.unpack_from('<H', reply, 3)[0]} mV; accepted={bool(reply[1])}"
        )
    elif args.command == "motor":
        if not 0 <= args.motor_id <= 3:
            raise ValueError("motor ID must be 0..3")
        if not math.isfinite(args.rps):
            raise ValueError("RPS must be finite")
        port.send(FUNC_MOTOR, bytes((MOTOR_SINGLE, args.motor_id)) + struct.pack("<f", args.rps))
        print(f"Sent motor {args.motor_id} speed command: {args.rps:g} RPS")
    elif args.command == "stop":
        port.send(FUNC_MOTOR, bytes((MOTOR_STOP_MULTI, 0x0F)))
        print("Sent hard STOP for motors 0–3")
    elif args.command == "status":
        port.send(FUNC_MOTOR, bytes((MOTOR_FIRMWARE_ID,)))
        port.send(FUNC_MOTOR, bytes((MOTOR_UVLO_STATUS,)))
        port.send(FUNC_MOTOR, bytes((MOTOR_SHUTDOWN_STATUS,)))
        port.send(FUNC_MOTOR, bytes((MOTOR_DIAGNOSTIC_VOLTAGE,)))
        print_battery_status(port.receive_until(args.timeout))
    elif args.command == "diag" and args.diag_command == "rgb-status":
        state_id = RGB1_STATUS_IDS[args.state]
        port.send(FUNC_LED, bytes((LED_RGB1_DEVICE, LED_RGB1_SEMANTIC_STATUS, state_id)))
        print(f"Sent RGB1 semantic status: {args.state}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", "--device", dest="port", required=True,
                        help="RRC application UART device")
    parser.add_argument("--baud", type=int, default=1_000_000,
                        help="UART baud rate (firmware default: 1000000)")
    parser.add_argument("--hex", action="store_true", dest="log_hex",
                        help="log raw transmitted and received bytes")
    parser.add_argument("--timeout", type=float, default=1.5,
                        help="reply collection timeout in seconds")
    commands = parser.add_subparsers(dest="command", required=True)

    voltage = commands.add_parser("voltage", help="inject battery policy voltage (diagnostic firmware only)")
    voltage.add_argument("millivolts", type=int)

    motor = commands.add_parser("motor", help="send one motor speed command")
    motor.add_argument("motor_id", type=int)
    motor.add_argument("rps", type=float)

    commands.add_parser("stop", help="hard-stop all four motors")
    commands.add_parser("status", help="query battery and protection telemetry")

    diag = commands.add_parser("diag", help="firmware diagnostics")
    diag_commands = diag.add_subparsers(dest="diag_command", required=True)
    rgb_status = diag_commands.add_parser("rgb-status", help="set RGB1 semantic status")
    rgb_status.add_argument("state", choices=RGB1_STATUS_IDS,
                            help="initializing, idle, or autonomous")

    args = parser.parse_args()
    if args.baud <= 0 or args.timeout <= 0:
        parser.error("--baud and --timeout must be positive")

    try:
        import serial
    except ImportError as exc:
        raise SystemExit("pyserial is required: install it with `python3 -m pip install pyserial`") from exc

    try:
        serial_port = serial.Serial(
            port=None,
            baudrate=args.baud,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.05,
            write_timeout=1.0,
        )
        # Match the established RRC diagnostic utility's bridge line state.
        # Set these before opening so pyserial does not briefly assert RTS.
        serial_port.dtr = True
        serial_port.rts = False
        serial_port.port = args.port
        serial_port.open()
        try:
            run_command(DiagnosticPort(serial_port, args.log_hex), args)
        finally:
            serial_port.close()
    except (OSError, serial.SerialException, ValueError, RuntimeError) as exc:
        print(f"battery_diag: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
