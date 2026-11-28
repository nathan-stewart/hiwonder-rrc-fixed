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

