#!/usr/bin/env python3
"""Exercise one RRC motor briefly and decode its runtime diagnostic report."""

import argparse
import math
import struct
import time


FUNC_MOTOR = 0x03
MOTOR_SINGLE = 0x00
MOTOR_STOP_MULTI = 0x03
MOTOR_DIAGNOSTIC_QUERY = 0x06
MOTOR_DIAGNOSTIC_REPLY = 0x86
REPORT = struct.Struct("<BBBBII IffhhHHHHH")


def crc8_maxim(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8C if crc & 1 else 0)
    return crc & 0xFF


def packet(function, payload):
    body = bytes((function, len(payload))) + payload
    return b"\xAA\x55" + body + bytes((crc8_maxim(body),))


def decode_motor_diagnostic(data):
    if len(data) != REPORT.size:
        return None
    values = REPORT.unpack(data)
    if values[0] != MOTOR_DIAGNOSTIC_REPLY or values[1] > 3:
        return None
    names = (
        "command", "motor_id", "control_enabled", "pd3_high",
        "motor_callback_entries", "single_commands_accepted", "tim7_ticks",
        "measured_rps", "pid_output", "current_pwm", "last_pwm_command",
        "tim1_ccr3", "tim1_ccr4", "tim1_ccer", "tim1_bdtr", "tim1_cr1",
    )
    return dict(zip(names, values))


class PacketParser:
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


def wait_for_diagnostic(serial_port, parser, motor_id, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        chunk = serial_port.read(max(1, serial_port.in_waiting))
        for function, data in parser.feed(chunk):
            if function != FUNC_MOTOR:
                continue
            report = decode_motor_diagnostic(data)
            if report is not None and report["motor_id"] == motor_id:
                return report
    return None


def print_report(report):
    print(f"Motor ID {report['motor_id']} runtime report")
    print(
        f"  motor callbacks: {report['motor_callback_entries']}; "
        f"single speed commands accepted for this ID: "
        f"{report['single_commands_accepted']}"
    )
    print(
        f"  TIM7 captures: {report['tim7_ticks']}; "
        f"control enabled: {bool(report['control_enabled'])}; "
        f"PD3 high: {bool(report['pd3_high'])}"
    )
    print(
        f"  measured RPS: {report['measured_rps']:.4f}; "
        f"PID output: {report['pid_output']:.2f}; "
        f"current PWM accumulator: {report['current_pwm']}; "
        f"last PWM command after threshold: {report['last_pwm_command']}"
    )
    print(
        "  TIM1: "
        f"CCR3={report['tim1_ccr3']} CCR4={report['tim1_ccr4']} "
        f"CCER=0x{report['tim1_ccer']:04X} "
        f"BDTR=0x{report['tim1_bdtr']:04X} "
        f"CR1=0x{report['tim1_cr1']:04X}"
    )


def self_test():
    payload = REPORT.pack(
        MOTOR_DIAGNOSTIC_REPLY, 0, 1, 0, 12, 3, 45,
        0.5, 321.0, 400, 400, 0, 400, 0x1100, 0x8000, 0x81,
    )
    encoded = packet(FUNC_MOTOR, payload)
    parsed = PacketParser().feed(encoded)
    assert len(parsed) == 1 and parsed[0] == (FUNC_MOTOR, payload)
    decoded = decode_motor_diagnostic(parsed[0][1])
    assert decoded is not None and decoded["last_pwm_command"] == 400
    assert decoded["tim1_bdtr"] == 0x8000
    print("Motor diagnostic packet encoder/decoder self-test passed")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="RRC application UART device")
    parser.add_argument("--motor-id", type=int, choices=range(4), default=0)
    parser.add_argument("--speed", type=float, default=1.0, help="test speed in RPS")
    parser.add_argument("--run-seconds", type=float, default=1.0)
    parser.add_argument("--reply-timeout", type=float, default=2.0)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()

    if args.self_test:
        self_test()
        return
    if not args.port:
        parser.error("--port is required unless --self-test is used")
    if not math.isfinite(args.speed) or not math.isfinite(args.run_seconds):
        parser.error("speed and run duration must be finite")
    if args.run_seconds <= 0 or args.reply_timeout <= 0:
        parser.error("run duration and reply timeout must be positive")

    import serial

    serial_port = serial.Serial(
        port=None, baudrate=1_000_000, bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
        timeout=0.02, write_timeout=0.2,
    )
    # Keep the USB bridge control lines in the known benign run state.
    serial_port.dtr = True
    serial_port.rts = False
    serial_port.port = args.port
    serial_port.open()
    packet_parser = PacketParser()
    try:
        serial_port.write(packet(FUNC_MOTOR, bytes((MOTOR_STOP_MULTI, 0x0F))))
        time.sleep(0.1)
        serial_port.write(packet(
            FUNC_MOTOR, bytes((MOTOR_DIAGNOSTIC_QUERY, args.motor_id)),
        ))
        baseline = wait_for_diagnostic(
            serial_port, packet_parser, args.motor_id, args.reply_timeout,
        )
        if baseline is None:
            raise RuntimeError("No baseline diagnostic response; verify firmware and UART port")
        print(f"Commanding motor ID {args.motor_id} at {args.speed:g} RPS for {args.run_seconds:g}s")
        serial_port.write(packet(
            FUNC_MOTOR,
            bytes((MOTOR_SINGLE, args.motor_id)) + struct.pack("<f", args.speed),
        ))
        time.sleep(args.run_seconds)
        serial_port.write(packet(FUNC_MOTOR, bytes((MOTOR_DIAGNOSTIC_QUERY, args.motor_id))))
        report = wait_for_diagnostic(
            serial_port, packet_parser, args.motor_id, args.reply_timeout,
        )
        if report is None:
            raise RuntimeError("No motor diagnostic response; verify firmware and UART port")
        print_report(report)
        print(
            "  this run: "
            f"motor callback entries +{report['motor_callback_entries'] - baseline['motor_callback_entries']}; "
            f"accepted single-speed commands +{report['single_commands_accepted'] - baseline['single_commands_accepted']}"
        )
    finally:
        # A hard STOP is sent even if the report times out or the user interrupts.
        serial_port.write(packet(FUNC_MOTOR, bytes((MOTOR_STOP_MULTI, 0x0F))))
        serial_port.close()


if __name__ == "__main__":
    main()
