#!/usr/bin/env python3
"""Explicit HTS-35H diagnostic through the RRC Lite host serial link."""
import argparse
import struct
import time


START = b"\xaa\x55"
BUS_SERVO = 0x05
MOTOR = 0x03
FIRMWARE_ID_QUERY = 0x0C
FIRMWARE_ID_REPLY = 0x8C
RRC_HOST_PORT = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5AE2006544-if00"
MAX_POSITION = 600  # Current mechanically aligned provisional envelope.
DIAGNOSTIC_FORMAT = struct.Struct("<13BH4B16s32s7I")
FAILURE_STAGES = {
    0: "none", 1: "initialization", 2: "transmit", 3: "turnaround",
    4: "receive timeout", 5: "malformed frame", 6: "checksum",
    7: "ID mismatch", 8: "command mismatch", 255: "not run",
}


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


def move_payload(servo_id, target, duration_ms):
    # Match the firmware's naturally aligned C struct: padding follows cmd,
    # servo_num, and servo_id before the corresponding uint16 fields.
    return (b"\x01\x00" + struct.pack("<H", duration_ms) + b"\x01\x00" +
            bytes((servo_id, 0)) + struct.pack("<H", target))


def response(port, timeout=1.0):
    function, payload = receive_packet(port, timeout, BUS_SERVO)
    return payload


def parse_frames(raw):
    """Parse all complete RRC frames while retaining diagnostic counts."""
    frames = []
    crc_rejections = 0
    malformed = 0
    incomplete = False
    offset = 0
    while offset < len(raw):
        start = raw.find(START, offset)
        if start < 0:
            malformed += int(offset < len(raw))
            break
        if start > offset:
            malformed += 1
        if len(raw) - start < 4:
            incomplete = True
            break
        function, length = raw[start + 2], raw[start + 3]
        frame_size = length + 5
        if len(raw) - start < frame_size:
            incomplete = True
            break
        frame = raw[start:start + frame_size]
        if crc8(frame[2:-1]) != frame[-1]:
            crc_rejections += 1
            offset = start + 1
            continue
        frames.append((function, frame[4:-1]))
        offset = start + frame_size
    return frames, crc_rejections, malformed, incomplete


def receive_packet(port, timeout=1.0, expected_function=None, expected_tag=None,
                   raw_log=False, tx=b"", expected_tag_offset=0,
                   expected_id=None, expected_command=None):
    deadline = time.monotonic() + timeout
    received = bytearray()
    while time.monotonic() < deadline:
        waiting = getattr(port, "in_waiting", 0)
        chunk = port.read(max(1, min(256, waiting)))
        if not chunk:
            continue
        received.extend(chunk)
        # Emit bytes before examining start markers, length, or CRC.
        if raw_log:
            print(f"RX RAW CHUNK ({len(chunk)} bytes): {chunk.hex(' ')}")
        frames, _, _, _ = parse_frames(bytes(received))
        for function, payload in frames:
            if expected_function is None or function == expected_function:
                matches_tag = (expected_tag is None or
                               (len(payload) > expected_tag_offset and
                                payload[expected_tag_offset] == expected_tag))
                matches_id = expected_id is None or (payload and payload[0] == expected_id)
                matches_command = (expected_command is None or
                                   (len(payload) > 1 and payload[1] == expected_command))
                if matches_tag and matches_id and matches_command:
                    if raw_log:
                        print(f"RX RAW TOTAL ({len(received)} bytes): {bytes(received).hex(' ')}")
                    return function, payload

    frames, crc_rejections, malformed, incomplete = parse_frames(bytes(received))
    if not received:
        reason = "no received bytes"
    elif crc_rejections:
        reason = f"CRC rejection ({crc_rejections} frame candidate(s))"
    elif malformed or incomplete:
        reason = "malformed frame(s)" + (" (incomplete)" if incomplete else "")
    elif frames and expected_function is not None and all(function != expected_function for function, _ in frames):
        reason = "unrelated telemetry only"
    elif frames:
        reason = "unexpected response"
    else:
        reason = "malformed frame(s)"
    raw_hex = bytes(received).hex(" ") or "<empty>"
    tx_hex = tx.hex(" ") or "<not recorded>"
    if not raw_log:
        print(f"RX RAW ({len(received)} bytes): {raw_hex}")
    raise TimeoutError(f"{reason}; TX RAW: {tx_hex}; RX RAW: {raw_hex}")


def send_packet(port, function, payload, raw_log=False):
    tx = packet(function, payload)
    if raw_log:
        print(f"TX RAW ({len(tx)} bytes): {tx.hex(' ')}")
    port.write(tx)
    return tx


def query(port, command, servo_id, timeout=1.0, raw_log=False):
    tx = send_packet(port, BUS_SERVO, bytes((command, servo_id)), raw_log)
    _, payload = receive_packet(port, timeout, BUS_SERVO, raw_log=raw_log, tx=tx,
                                expected_id=None if servo_id == 0xFE else servo_id,
                                expected_command=command)
    return payload


def validate_read_reply(reply, servo_id, command, argument_length):
    expected_length = 3 + argument_length
    if len(reply) != expected_length:
        raise RuntimeError(
            f"Servo read 0x{command:02x} returned {len(reply)} payload bytes; "
            f"expected {expected_length}: {reply.hex()}")
    if reply[0] != servo_id or reply[1] != command:
        raise RuntimeError(f"Servo read ID/command mismatch: {reply.hex()}")
    if reply[2] != 0:
        raise RuntimeError(f"Servo read failed downstream: {reply.hex()}")
    return reply[3:]


def write_ack(port, servo_id, command, tx, raw_log=False):
    _, ack = receive_packet(port, 2.0, BUS_SERVO, 0x80 | command,
                            raw_log, tx, expected_tag_offset=1)
    if len(ack) != 5 or ack[0] != servo_id or ack[1] != (0x80 | command):
        raise RuntimeError(f"Unexpected write acknowledgment: {ack.hex()}")
    accepted, tx_complete, transaction_ok = ack[2:5]
    if any(value not in (0, 1) for value in ack[2:5]):
        raise RuntimeError(f"Invalid write acknowledgment fields: {ack.hex()}")
    print(f"firmware_accepted={bool(accepted)} uart_tx_complete={bool(tx_complete)} "
          f"transaction_cleanup={bool(transaction_ok)}")
    if not accepted:
        raise RuntimeError("Firmware rejected the operation before UART5 transmission")
    if not tx_complete:
        raise RuntimeError("Firmware accepted the operation but UART TX did not complete; see diagnostics")
    if not transaction_ok:
        raise RuntimeError("UART TX completed, but transaction cleanup failed; see diagnostics")
    return accepted, tx_complete, transaction_ok


def decode_diagnostic_payload(reply):
    if not reply or reply[0] != 0x8E or len(reply) != 1 + DIAGNOSTIC_FORMAT.size:
        raise RuntimeError(f"Unexpected servo diagnostic response: {reply.hex()}")
    return DIAGNOSTIC_FORMAT.unpack_from(reply, 1)


def diagnostic_payload(port, timeout=1.0, raw_log=False):
    tx = send_packet(port, BUS_SERVO, b"\x0e", raw_log)
    _, reply = receive_packet(port, timeout, BUS_SERVO, 0x8E, raw_log, tx)
    return decode_diagnostic_payload(reply)


def show_diagnostics(port, timeout=1.0, raw_log=False):
    fields = diagnostic_payload(port, timeout, raw_log)
    (version, init_initial, deinit_before, init_servo, deinit_restore, init_restore,
     sbus_pause, sbus_resume, tx_status, rx_status, stage, tx_count,
     rx_stored, rx_count, tx_complete, pin_mode, pin_af, pin_type,
     tx_bytes, rx_bytes, elapsed, error_code, sr, cr1, cr2, cr3, brr) = fields
    def status(value):
        return {0: "HAL_OK", 1: "HAL_ERROR", 2: "HAL_BUSY", 3: "HAL_TIMEOUT", 255: "not run"}.get(value, str(value))
    print(f"transaction: {FAILURE_STAGES.get(stage, stage)}; {elapsed} ms; version={version}")
    print(f"UART setup: boot-init={status(init_initial)} deinit-before={status(deinit_before)} "
          f"servo-init={status(init_servo)} "
          f"restore-deinit={status(deinit_restore)} restore-init={status(init_restore)}")
    print(f"SBUS pause={status(sbus_pause)} resume={status(sbus_resume)}; "
          f"HAL TX={status(tx_status)} RX={status(rx_status)}; TX complete={bool(tx_complete)}")
    print(f"TX ({tx_count}): {tx_bytes[:tx_count].hex(' ')}")
    print(f"RX ({rx_count} total, {rx_stored} captured): {rx_bytes[:rx_stored].hex(' ')}")
    print(f"PC12: mode={pin_mode} AF={pin_af} output_type={pin_type}")
    print(f"UART5: SR=0x{sr:08x} ErrorCode=0x{error_code:08x} "
          f"CR1=0x{cr1:08x} CR2=0x{cr2:08x} CR3=0x{cr3:08x} BRR=0x{brr:08x}")


def discover(port, method, start_id, end_id, timeout, raw_log=False):
    if method == "broadcast":
        reply = query(port, 0x12, 0xFE, timeout, raw_log)
        if len(reply) < 4 or reply[1] != 0x12 or reply[2] != 0:
            print(f"No successful broadcast ID response: {reply.hex()}")
            return
        print(f"Servo ID: {reply[3]} (broadcast ID read; use only with one servo connected)")
        return
    found = []
    for servo_id in range(start_id, end_id + 1):
        try:
            reply = query(port, 0x12, servo_id, timeout, raw_log)
        except TimeoutError:
            continue
        try:
            result = validate_read_reply(reply, servo_id, 0x12, 1)
        except RuntimeError:
            continue
        found.append(result[0])
        print(f"Responding to ID {servo_id}; reported ID {result[0]}")
    if not found:
        print(f"No servo responded to IDs {start_id}..{end_id}")


def verify_firmware(port, timeout=1.0, raw_log=False):
    tx = send_packet(port, MOTOR, bytes((FIRMWARE_ID_QUERY,)), raw_log)
    _, identity_reply = receive_packet(port, timeout, MOTOR, FIRMWARE_ID_REPLY, raw_log, tx)
    identity = identity_reply[1:].decode("ascii", errors="replace")
    print(f"RRC firmware identity: {identity}")
    try:
        diagnostic_payload(port, timeout, raw_log)
    except (TimeoutError, RuntimeError) as error:
        raise RuntimeError(
            f"Firmware identity received, but diagnostic subcommand support was not verified: {error}") from error
    print("UART5 servo diagnostic subcommand: supported by running firmware")


def main():
    import serial
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default=RRC_HOST_PORT, help="RRC host serial port")
    parser.add_argument("--baud", type=int, default=1_000_000)
    parser.add_argument("--id", type=int, help="Known servo ID; required for per-ID commands")
    parser.add_argument("--raw", action="store_true", help="Print raw TX and RX bytes before packet validation")
    sub = parser.add_subparsers(dest="command", required=True)
    for name in ("position", "voltage", "temperature", "id"):
        sub.add_parser(name)
    sub.add_parser("diagnostics", help="Show the latest UART5 servo transaction diagnostics")
    sub.add_parser("firmware", help="Report firmware identity and verify diagnostics support")
    discovery = sub.add_parser("discover", help="Read servo ID without changing servo state")
    discovery.add_argument("--method", choices=("broadcast", "scan"), default="broadcast")
    discovery.add_argument("--start", type=int, default=0)
    discovery.add_argument("--end", type=int, default=253)
    discovery.add_argument("--timeout", type=float, default=0.15, help="Host response timeout per ID, seconds")
    move = sub.add_parser("move", help="Move to an explicitly selected position")
    move.add_argument("target", type=int, help=f"Servo raw target, 0..{MAX_POSITION}; confirm safe travel first")
    move.add_argument("duration_ms", type=int, help="Explicit move duration")
    torque = sub.add_parser("torque", help="Explicitly enable or disable servo torque")
    torque.add_argument("action", choices=("enable", "disable"))
    sub.add_parser("torque-state", help="Read whether servo torque is enabled")
    sub.add_parser("stop", help="Stop the servo's active timed movement")
    sub.add_parser("limits", help="Read configured servo position limits")
    args = parser.parse_args()
    if args.command in ("position", "voltage", "temperature", "id", "move",
                        "torque", "torque-state", "stop", "limits"):
        if args.id is None:
            parser.error("--id is required for this command")
        if not 0 <= args.id <= 253:
            parser.error("ID must be in 0..253")
    if args.command == "discover":
        if not 0 <= args.start <= args.end <= 253:
            parser.error("discovery range must satisfy 0 <= start <= end <= 253")
        if not 0.01 <= args.timeout <= 5.0:
            parser.error("timeout must be in 0.01..5 seconds")
    if args.command == "move" and not (0 <= args.target <= MAX_POSITION and 0 <= args.duration_ms <= 30000):
        parser.error(f"target must be 0..{MAX_POSITION} and duration_ms 0..30000")

    with serial.Serial(args.port, args.baud, timeout=0.05, exclusive=True) as port:
        port.reset_input_buffer()
        if args.command == "diagnostics":
            show_diagnostics(port, raw_log=args.raw)
            return
        if args.command == "firmware":
            verify_firmware(port, raw_log=args.raw)
            return
        if args.command == "discover":
            discover(port, args.method, args.start, args.end, args.timeout, args.raw)
            return
        if args.command == "move":
            payload = move_payload(args.id, args.target, args.duration_ms)
            tx = send_packet(port, BUS_SERVO, payload, args.raw)
            write_ack(port, args.id, 0x01, tx, args.raw)
            print(f"Firmware accepted move for ID {args.id}; UART5 transmission and transaction cleanup succeeded. Physical movement is not confirmed.")
            return
        if args.command in ("torque", "stop"):
            if args.command == "torque":
                command = 0x0C if args.action == "enable" else 0x0B
                payload = bytes((command, args.id))
                description = f"torque {args.action}"
            else:
                command = 0x03
                payload = bytes((command, 1, args.id))
                description = "movement stop"
            tx = send_packet(port, BUS_SERVO, payload, args.raw)
            write_ack(port, args.id, command, tx, args.raw)
            print(f"Firmware accepted {description} for ID {args.id}; UART5 transmission and transaction cleanup succeeded.")
            return
        commands = {
            "position": (0x05, 2), "voltage": (0x07, 2),
            "temperature": (0x09, 1), "id": (0x12, 1),
            "torque-state": (0x0D, 1), "limits": (0x32, 4),
        }
        command, argument_length = commands[args.command]
        reply = query(port, command, args.id, raw_log=args.raw)
    data = validate_read_reply(reply, args.id, command, argument_length)
    if args.command == "position":
        print(f"position={struct.unpack_from('<h', data)[0]} (raw units)")
    elif args.command == "voltage":
        print(f"voltage={struct.unpack_from('<H', data)[0] / 1000:.3f} V")
    elif args.command == "id":
        print(f"servo_id={data[0]}")
    elif args.command == "temperature":
        print(f"temperature={data[0]} °C")
    elif args.command == "torque-state":
        if data[0] not in (0, 1):
            raise RuntimeError(f"Invalid torque state: {data[0]}")
        print(f"torque={'enabled' if data[0] else 'disabled'}")
    else:
        lower, upper = struct.unpack("<HH", data)
        print(f"position_limits={lower}..{upper} raw counts")


if __name__ == "__main__":
    main()
