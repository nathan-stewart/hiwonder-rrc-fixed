# RosRobotControllerM4

## Stereo and concurrent sensor bring-up

Initial stereo display is complete. Both camera views run alongside the
telemetry sources, with visible horizontal parallax in the foreground storage
containers confirming that the views are distinct. Video received at 11 FPS
against a requested 15 FPS, which is adequate for initial operation. Capture
rate and transport rate should be measured separately in a later performance
pass.

During the same run, lidar produced fresh scans with 631 valid returns; IMU
orientation, angular velocity, and magnetic field data arrived; and RRC
battery and encoder telemetry continued concurrently with video. The host
setup is missing the `python3-gst-1.0` dependency required by the GStreamer
video path; install it as part of host environment setup.

## Motor watchdog and encoder telemetry

The firmware motor communication watchdog is enabled by the first valid
MOTOR_SINGLE or nonempty MOTOR_MULTI speed command. It expires after
`MOTOR_WATCHDOG_TIMEOUT_MS` (500 ms by default) without another valid speed
command, then applies the existing hard STOP to all four channels. STOP,
motor-type selection, buzzer traffic, diagnostic queries, malformed commands,
and other serial traffic do not refresh it. A new valid speed command rearms
it. An explicit STOP disarms the timer once all four channels are stopped;
it never extends the timeout deadline. Motors initialize hard-stopped after
reset.

Encoder telemetry uses MOTOR function `0x03`, report subcommand `0x88`, and is
sent at 50 Hz by default (`MOTOR_ENCODER_TELEMETRY_RATE_HZ` in
`Hiwonder/System/packet_handle.c`). The application UART remains 1,000,000 baud.

| Payload offset | Width | Value |
| --- | ---: | --- |
| 0 | 1 byte | Subcommand `0x88` |
| 1 | 8 bytes | Firmware uptime timestamp, unsigned microseconds, little-endian |
| 9 | 4 bytes | Packet sequence, unsigned 32-bit, little-endian |
| 13 | 4 x 8 bytes | Motor IDs 0, 1, 2, 3 cumulative signed encoder counts, little-endian two's-complement |
| 45 | 4 x 4 bytes | Motor IDs 0, 1, 2, 3 measured output-shaft RPS, IEEE-754 binary32 little-endian |

The payload is exactly 61 bytes. The normal frame CRC-8/MAXIM-DOW covers
function, length, and payload. The 32-bit sequence wraps modulo 2^32. The
64-bit timestamp advances in 10,000 microsecond steps from the 100 Hz TIM7
control tick. Counts, timestamp, and sequence start at zero after firmware
reset; the packet sequence is pre-incremented, so the first emitted sample has
sequence 1 and timestamp 20,000 us. Encoder counts remain cumulative across
motor STOP and direction reversals, but reset to zero on MCU reset.

At 50 Hz, 66-byte frames use about 3.3 kB/s, approximately 3.3% of the
1,000,000 baud 8N1 link's byte capacity.

## Terminal motor shutdown and locator

MOTOR subcommand `0x0A` is the terminal shutdown/status interface. Host
requests use payload `[0x0A, 0x01]`; status queries use `[0x0A]`. The
`0x8A` reply is `[subcommand, latched, reason, uvlo_mV_lo, uvlo_mV_hi]`,
where reason `1` is host-requested and `2` is firmware undervoltage. Repeated
requests are acknowledged and do not restart the locator. A latched shutdown
hard-stops all channels, clears their targets/PID state, disarms the motor
watchdog, and rejects later speed commands until reset or power loss.
Battery, encoder, and serial telemetry continue while the MCU remains powered.

MOTOR subcommand `0x09` reads the firmware undervoltage threshold with payload
`[0x09]` or configures it with `[0x09, mV_lo, mV_hi]`. Replies use subcommand
`0x89` and include acceptance plus the active threshold. Firmware starts at
10,500 mV and accepts only 10,000–11,000 mV; the value is volatile and resets
to the conservative default on MCU reset. The firmware monitor uses the
filtered total pack voltage and latches immediately at or below this limit.
Host operational thresholds remain separate and do not require a firmware
rebuild.

Shutdown and firmware undervoltage activate the same nonblocking 2500 Hz
locator. Each call has three 60 ms pulses separated by 60 ms, then a 2000 ms
sustained tone (2360 ms nominal). The existing 30 ms buzzer task quantizes
edges to its update period. Calls start at 30-second intervals for the first
minute, 20 seconds from one to three minutes, 15 seconds from three to five
minutes, then 10 seconds indefinitely. Distress mode overrides ordinary
buzzer commands until hardware reset or power loss.

The board exposes no firmware-controlled Pi supply enable in the RRC Lite V1.0
schematic or current GPIO definitions. The RRC alarm therefore continues after
Linux halts, and the pack continues to power the robot electronics. Physically
disconnect the battery after retrieving the robot; USB disconnect or Linux
poweroff does not disconnect the battery.

The separate watchdog query is MOTOR payload `[0x07]`; reply subcommand
`0x87` contains flags (bit 0 armed, bit 1 most recent timeout), a little-endian
uint16 timeout in milliseconds, and a little-endian uint32 cumulative timeout
count. The counter saturates at `0xffffffff` and resets with the MCU. Neither
the query nor periodic telemetry refreshes the watchdog.

Encoder counts per output-shaft revolution are configured independently from
the motor type profile. The default divisor is 1872. MOTOR payload
`[0x08, divisor_lo, divisor_hi]` sets a nonzero little-endian uint16 divisor
for all four channels. Motor profile selection continues to set its original
PID gains and speed limits, then reapplies the configured encoder divisor.
This divisor affects encoder-derived speed and closed-loop PID feedback; the
telemetry packet's cumulative counts remain raw hardware counts.

The quadrature timers use ARR=60,000, giving 60,001 counter states. Cumulative
counts are updated from the signed shortest modulo delta between 100 Hz timer
samples. This handles both wrap directions; it assumes fewer than half the
timer range of encoder edges occur between adjacent samples.

Run `make test` for native watchdog and encoder-delta tests, then `make` for
the Cortex-M firmware image.

Native logic tests can be run with `make test`; the firmware image is built
with `make`.

# RRC Lite HTS-35H bus servo

## Hardware and ownership

P1/P2 `SERVO_SIGNAL` reaches STM32F407 `PC12` through Q1. Use the servo bus
power pins at `VIN`; the HTS-35H requires 9–12.6 V and its stall current is
listed as 3 A, so provide a suitable supply and keep the mechanism unloaded
for first power-up. PC12 is `UART5_TX` (the schematic `UART6_TX` label is
misleading). UART5 is also the SBUS receiver: SBUS uses PD2 at 100 kbaud,
9-bit/even parity/2 stop bits. Servo operations briefly pause SBUS DMA, switch
UART5 to 115200 8N1 half-duplex on PC12, then restore SBUS. During a servo
transaction SBUS frames may be missed. USART6 on PC6/PC7 is retained for its
existing board configuration and is not the P1/P2 servo signal path.

The servo protocol is Hiwonder's `0x55 0x55` packet protocol, checksum
`~sum(ID..last-argument)`, at 115200 baud. Position, voltage, and temperature
read commands are 28, 27, and 26; move-time write is command 1. HTS-35H
manufacturer specifications list a 0–1000 position scale over 0–240 degrees,
with voltage in millivolts and temperature in Celsius. Servo ID is configurable
(0–253); do not assume an ID. Sources: [HTS-35H specifications](https://www.hiwonder.com/products/hts-35h),
[Hiwonder bus servo controller documentation](https://wiki.hiwonder.com/projects/Bus-Servo-Controller/en/latest/docs/1.Bus_Servo_Controller_User_Manual.html).

## Diagnostic and acceptance procedure

`tools/servo_diag.py` uses the RRC host packet serial connection (default
1,000,000 baud) and defaults to `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5AE2006544-if00`.
It acquires an exclusive serial-port lock. Stop tank bringup, including
`tank_rrc` and `rrcmon`, before running diagnostics. Competing readers can
steal replies, while competing writers can interleave requests. The ROS driver
and project serial utilities request the same lock so simultaneous access
fails visibly.
Install `pyserial`, connect the host serial adapter to the RRC host port, and
first retrieve the last transaction diagnostics:

```sh
python3 tools/servo_diag.py diagnostics
```

The diagnostic query itself does not access or change the servo. It reports
UART and SBUS HAL statuses, UART5 and PC12 registers, transmitted and received
bytes, transaction time, and the classified failure stage. For bounded,
read-only ID discovery, broadcast ID read is available only when exactly one
servo is attached; otherwise use a known bounded ID range:

```sh
python3 tools/servo_diag.py discover --method broadcast
python3 tools/servo_diag.py discover --method scan --start 0 --end 15 --timeout 0.15
```

Use raw logging to see transmitted bytes and each received byte chunk before
frame and CRC validation. The firmware command `firmware` prints the RRC build
identity and checks that the diagnostic response is supported:

```sh
python3 tools/servo_diag.py --raw diagnostics
python3 tools/servo_diag.py --raw firmware
```

The current packed snapshot is 95 bytes; its `0x8E` response payload is 96
bytes, and the complete `AA 55` host frame is 101 bytes. The 8-bit host
`data_length` field permits 255 payload bytes. `PacketRawFrame` reserves 257
bytes for data plus checksum; `packet_serialize` allocates 102 bytes for this
reply; DMA transmits 101 bytes. The firmware's 64-byte `PACKET_PARSE_BUFFER_SIZE`
is only a streaming chunk size: parser state persists across chunks. The host
reader accepts the full 8-bit length and now preserves partial reads and
asynchronous telemetry while searching for the expected response.

Hiwonder documents broadcast ID read as command 14 to ID 254 and cautions that
multiple attached servos can contend on the reply ([protocol details](https://wiki.hiwonder.com/projects/ROS-Robot-Control-Board/en/latest/docs/3_RosRobot_Controller_Program_Analysis.html)).
After discovery, read telemetry with the confirmed ID:

```sh
read -r -p "Enter the ID confirmed by discovery or configuration: " SERVO_ID
python3 tools/servo_diag.py --id "$SERVO_ID" position
python3 tools/servo_diag.py --id "$SERVO_ID" voltage
python3 tools/servo_diag.py --id "$SERVO_ID" temperature
```

For initial hardware validation, do not issue a move. Confirm wiring, bus
voltage, response ID, and reported telemetry first. For a later controlled
motion check, secure the chassis/linkage, clear the travel area, confirm the
mechanism's safe range, and explicitly select a conservative target and
duration, for example `python3 tools/servo_diag.py --id "$SERVO_ID" move 500 1000`.
The utility waits for a tagged firmware acknowledgment reporting command
acceptance, UART transmit-complete status, and UART transaction cleanup status.
That acknowledgment does not confirm physical movement; read position again
to verify the servo response. The utility never probes IDs and never sends a
movement command during startup. Motor control, battery protection,
watchdogs, and normal telemetry paths are unchanged.

The standalone interface also exposes explicit torque, stop, torque-state,
and position-limit operations. The `move` command is restricted to the
provisional mechanically aligned envelope of 0–600 raw counts. No torque
operation is issued automatically:

```sh
python3 tools/servo_diag.py --id "$SERVO_ID" torque-state
python3 tools/servo_diag.py --id "$SERVO_ID" limits
python3 tools/servo_diag.py --id "$SERVO_ID" torque disable
python3 tools/servo_diag.py --id "$SERVO_ID" torque enable
python3 tools/servo_diag.py --id "$SERVO_ID" stop
```

### Controlled torque and gravity bench procedure

Secure the linkage with a physical support that can catch the full assembly
before disabling torque. Keep hands clear of pinch points, keep the servo
powered, and have an accessible way to remove servo power. Do not rely on the
servo, friction, or software to support a gravity-loaded mechanism.

1. With the assembly supported and clear, record `torque-state` and `position`.
2. Run `torque disable`. Note whether the holding whine stops. While torque is
   disabled, query `torque-state` and `position` again to verify both readbacks.
3. Keep the support in place and observe whether position feedback drifts and
   whether the assembly settles or moves under gravity. Record position over
   time; do not leave the mechanism unsupported.
4. Before `torque enable`, restrain the assembly, clear the motion path, and
   keep hands clear. Re-enabling may drive toward the servo's retained target
   and can cause unexpected motion. Observe motion from outside the hazard area
   and stop the trial if travel is unsafe.
5. Recheck `torque-state` and `position`. Treat acknowledgment as confirmation
   of the UART transaction only, not proof of the servo's physical state.

These checks establish whether feedback remains available without torque, the
whine stops, the mechanism holds position, and torque re-enable returns toward
the prior target. They require an operator-controlled powered bench test; none
is run automatically by the utility.

## Hardware bring-up checkpoint

The following results are from the RRC Lite bench servo, ID 1. UART5 half-
duplex communication on PC12 through the P1/P2 bus connectors is confirmed.
UART5 is dynamically shared with SBUS: SBUS reception is paused for each servo
transaction and restored afterward. Normal SBUS frames can be missed during a
transaction. Typical read latency is 2 ms and typical write latency is 1 ms.

ID discovery, position, voltage, temperature, timed movement, and subsequent
position feedback have succeeded. A historical timed command to target 693
changed feedback from 683 to 692; this preceded mechanical alignment and the
current 0–600 command envelope. Movement is initiated only by an explicit
command. Host write acknowledgments report firmware acceptance, UART transmit
completion, and transaction cleanup; UART5 diagnostics retain the last
transaction. Exclusive host serial ownership prevents project tools from
silently sharing the device stream.

### Provisional mechanical calibration

| Reference | Raw position | Observation |
| --- | ---: | --- |
| Minimum | 0 | Lower end of the provisional operating envelope |
| Horizontal | 225 | Scanner is approximately horizontal |
| Maximum | 600 | Scanner is approximately vertical |

The nominal scale is 0.24 degrees per count, and increasing position raises
the scanner. This is provisional mechanical calibration, not a persistent
servo limit configuration. The standalone move utility enforces 0–600 counts.

Torque enable, torque disable, and disabled-state readback have succeeded.
Position feedback remains available with torque disabled. In the tested
horizontal assembly, the scanner retained its position without active torque
and showed substantial resistance to backdriving. An audible holding whine is
present while actively holding; the effect of disabling torque on that whine
has not been recorded as a separate result.

### Open and unverified items

- The source of the extra leading `0x55` byte seen before otherwise valid
  overlapping servo response headers remains unknown. The receive parser
  resynchronizes across the overlap.
- PC12 push-pull versus open-drain operation has not been characterized.
- Sustained polling reliability under normal ROS operation has not been
  established; use exclusive ownership and stop tank bringup for standalone
  diagnostics.
- Passive holding under full sensor load and during chassis movement is
  unverified.
- Torque re-enable behavior after externally repositioning the assembly is
  unverified and may cause motion toward the servo's retained target.
- Stop movement and reading configured servo position limits are implemented
  but have not been explicitly hardware-validated.
- Automatic torque management remains undecided. Initialization sends no
  torque or movement command.

Host-only protocol checks: `python3 -m unittest tools/test_servo_diag.py`.
