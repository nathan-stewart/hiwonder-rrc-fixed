#!/usr/bin/env python3
"""Read and temporarily override the RRC Lite PD10/PD11 discrete LEDs."""

import argparse
import struct
import time


START = b"\xaa\x55"
FUNC_MOTOR = 0x03
FIRMWARE_ID_QUERY = 0x0C
FIRMWARE_ID_REPLY = 0x8C
LED_DIAGNOSTIC = 0x0D
LED_DIAGNOSTIC_REPLY = 0x8D
ACTION_STATUS = 0
ACTION_SET = 1
ACTION_RELEASE = 2
RRC_HOST_PORT = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5AE2006544-if00"
STATUS_FORMAT = struct.Struct("<14B10I")
BATTERY_MODES = {0: "running", 1: "pending", 2: "retrieval", 3: "battery protection"}
SHUTDOWN_REASONS = {0: "none", 1: "host", 2: "undervoltage"}
HOST_STATES = {
    0: "initializing", 1: "ready/idle", 2: "autonomous", 3: "assistance",
    4: "application fault", 5: "shutdown", 6: "final shutdown",
}
GPIO_MODES = {0: "input", 1: "output", 2: "alternate", 3: "analog"}
GPIO_PULLS = {0: "none", 1: "pull-up", 2: "pull-down", 3: "reserved"}


def crc8(data):
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8C if crc & 1 else 0)
    return crc


def packet(function, payload):
    body = bytes((function, len(payload))) + payload
    return START + body + bytes((crc8(body),))


class PacketParser:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        packets = []
        while True:
            start = self.buffer.find(START)
            if start < 0:
                self.buffer[:] = self.buffer[-1:] if self.buffer.endswith(b"\xaa") else b""
                break
            if start:
                del self.buffer[:start]
            if len(self.buffer) < 5:
                break
            length = self.buffer[3]
            total = length + 5
            if len(self.buffer) < total:
                break
            frame = bytes(self.buffer[:total])
            del self.buffer[:total]
            if crc8(frame[2:-1]) == frame[-1]:
                packets.append((frame[2], frame[4:-1]))
        return packets


def send(port, function, payload):
    port.write(packet(function, payload))
    port.flush()


def receive(port, parser, function, tag, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        waiting = getattr(port, "in_waiting", 0)
        chunk = port.read(max(1, min(256, waiting)))
        for packet_function, payload in parser.feed(chunk):
            if packet_function == function and payload and payload[0] == tag:
                return payload
    raise TimeoutError(f"no matching 0x{tag:02x} response received")


def query(port, parser, action, args=b"", timeout=1.5):
    send(port, FUNC_MOTOR, bytes((LED_DIAGNOSTIC, action)) + args)
    reply = receive(port, parser, FUNC_MOTOR, LED_DIAGNOSTIC_REPLY, timeout)
    if len(reply) != 1 + STATUS_FORMAT.size:
        raise RuntimeError(f"malformed LED diagnostic reply ({len(reply)} bytes): {reply.hex()}")
    return STATUS_FORMAT.unpack_from(reply, 1)


def print_status(identity, values):
    (accepted, result, battery_mode, shutdown_reason, uv_pending, host_state,
     host_seen, final_latched, final_complete, duty2, duty3, phase, age,
     override_active, override_remaining, protection_started, final_started,
     final_grace, moder, otyper, pupdr, odr, idr, afrh) = values
    if not accepted:
        reasons = {1: "invalid diagnostic request", 2: "blocked by battery protection"}
        raise RuntimeError(reasons.get(result, f"controller rejected request ({result})"))

    print(f"RRC firmware identity: {identity}")
    print(f"Battery protection: {BATTERY_MODES.get(battery_mode, f'unknown({battery_mode})')}; "
          f"shutdown reason={SHUTDOWN_REASONS.get(shutdown_reason, shutdown_reason)}; "
          f"undervoltage persistence active={bool(uv_pending)}; "
          f"protection_started_ms={protection_started}")
    print(f"Host lifecycle: {HOST_STATES.get(host_state, f'unknown({host_state})')}; "
          f"host status seen={bool(host_seen)}; final shutdown latched={bool(final_latched)}; "
          f"final indication complete={bool(final_complete)}; "
          f"final_started_ms={final_started}; grace_ms={final_grace}")
    print(f"Requested PWM: LED2={duty2}/20 LED3={duty3}/20; "
          f"carrier phase={phase}; duty refresh age={age} ms")
    print(f"Diagnostic override: {'active' if override_active else 'inactive'}; "
          f"remaining={override_remaining} ms")
    print(f"GPIOD: MODER=0x{moder:08x} OTYPER=0x{otyper:08x} "
          f"PUPDR=0x{pupdr:08x} ODR=0x{odr:08x} IDR=0x{idr:08x} "
          f"AFRH=0x{afrh:08x}")
    for name, pin in (("PD10/LED2", 10), ("PD11/LED3", 11)):
        shift = pin * 2
        mode = (moder >> shift) & 3
        kind = (otyper >> pin) & 1
        pull = (pupdr >> shift) & 3
        output = (odr >> pin) & 1
        input_level = (idr >> pin) & 1
        af = (afrh >> ((pin - 8) * 4)) & 0xF
        print(f"  {name}: mode={GPIO_MODES[mode]} type={'open-drain' if kind else 'push-pull'} "
              f"pull={GPIO_PULLS[pull]}({pull}) ODR={output} IDR={input_level} AFRH={af}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default=RRC_HOST_PORT, help="RRC application serial port")
    parser.add_argument("--baud", type=int, default=1_000_000)
    parser.add_argument("--timeout", type=float, default=1.5)
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("status", help="read controller identity, state, PWM and GPIO registers")
    set_command = sub.add_parser("set", help="temporarily set LED2 and LED3 electrical levels")
    set_command.add_argument("led2", type=int, choices=(0, 1), help="0=HIGH/off, 1=LOW/on")
    set_command.add_argument("led3", type=int, choices=(0, 1), help="0=HIGH/off, 1=LOW/on")
    sub.add_parser("release", help="release the diagnostic override to the indicator driver")
    args = parser.parse_args()

    import serial

    with serial.Serial(args.port, args.baud, timeout=0.05, exclusive=True) as port:
        port.reset_input_buffer()
        rx = PacketParser()
        send(port, FUNC_MOTOR, bytes((FIRMWARE_ID_QUERY,)))
        identity_reply = receive(port, rx, FUNC_MOTOR, FIRMWARE_ID_REPLY, args.timeout)
        identity = identity_reply[1:].decode("ascii", errors="replace")

        if args.command == "status":
            values = query(port, rx, ACTION_STATUS, timeout=args.timeout)
        elif args.command == "set":
            values = query(port, rx, ACTION_SET, bytes((args.led2, args.led3)), args.timeout)
        else:
            values = query(port, rx, ACTION_RELEASE, timeout=args.timeout)
        print_status(identity, values)


if __name__ == "__main__":
    main()
