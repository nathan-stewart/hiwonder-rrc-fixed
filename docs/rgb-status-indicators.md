# RRC status indicators

The RRC has two addressable RGB pixels on PA7 and three discrete blue LEDs on
PD9, PD10 and PD11. PD9 is USART3 RX (`MASTER_RX`) and remains exclusively a
UART input; LED1 is therefore unavailable as a firmware output. PD10 is LED2
and PD11 is LED3. The schematic labels these discrete LEDs; the legacy PD11
`LCD_BLK` designation was incorrect for this board and has been removed. Both
discrete LEDs are active low. PD10/PD11 are owned by the discrete indicator
driver; no LCD or heartbeat writer shares them.

RGB1 remains the host-facing pixel near the servo end and RGB2 remains the
controller pixel near the buttons. The wire protocol and existing RGB1 state
assignments are unchanged. SPI1 still uses DMA and sends only changed RGB
frames. The normal firmware includes the status service; the one-shot
`RGB_HARDWARE_TEST=1` image is a separate test configuration.

| State | RGB1 | RGB2 | LED2 / LED3 |
| --- | --- | --- | --- |
| MCU initialization | Existing red host-unavailable indication | Existing blue initializing indication | Both off |
| Ready / normal operation | Green heartbeat, peak 10/255 | Green heartbeat, peak 10/255 | Both off |
| Undervoltage persistence | Existing host status | Existing amber indication | Both off |
| Shutdown pending | Existing shutdown indication | Existing protection indication | Both off |
| Normal final shutdown, during host grace | Blue | Existing protection indication | Both off |
| Normal final shutdown, after host grace | Off | Off | Synchronized blue heartbeat, 40% PWM peak |
| V3 battery protection latched | Off | Off | Alternating blue, one LED at a time, 120 ms per LED |
| Diagnostic voltage injection | Existing host status | Blue pulse, 100 ms each second | Both off unless V3 protection latches |
| Internal fault reported | Existing host status | Red flash, 250 ms on/off | Both off unless V3 protection latches |

RGB1 and RGB2 green heartbeat and normal shutdown discrete LED breathing use
one shared smooth Q15 envelope: 500 ms rise, 500 ms fall, then 1000 ms fully
off, repeating every 2000 ms. RGB green reaches 10/255 (about 4%). The RGB
heartbeat phases advance only when the app status task renders and flushes a
new frame; a stalled task leaves the last frame frozen. The RGB1 host heartbeat
is shown only while semantic status messages remain fresh; host timeout returns
RGB1 to steady red.

Discrete LED PWM uses the existing 1 ms TIM14 HAL tick as a 100 Hz carrier, so
no timer is reallocated. Zero duty maps to both GPIO outputs high (off), and
normal operation supplies zero duty. LVSD alternation uses elapsed monotonic
tick time and continues while the app services status. Neither shutdown
indication relies on host communications.

Battery protection takes precedence over host final shutdown and diagnostic
states. On V3 latch, both RGB pixels are forced off and the alternating
discrete pattern follows the battery FSM's immutable protection start time.
Recovery of measured voltage does not clear the latch. The final host command
is reset-only once accepted; ordinary semantic or raw RGB packets cannot
restore RGB illumination or clear it. Non-healthy RGB1 host status indications
and RGB2 initialization/protection/diagnostic indications retain their prior
colors and patterns.

The final-shutdown packet still carries the existing configurable grace
interval. RGB1 displays the existing blue shutdown marker during that grace;
the discrete normal-shutdown breathing starts only after the interval expires,
which follows the native host final shutdown notification. Battery protection
can supersede it at any time. This is a visible shutdown cue, not confirmation
that Linux halted or that power was removed.

## Solid-blue observation investigation

The previous revision's discrete shutdown envelope had a nonzero floor of
2/20 PWM units (10%) throughout the entire two-second cycle and no full-dark
interval. That could make both LEDs appear continuously illuminated. The
firmware also latches final shutdown until MCU reset; Linux poweroff does not
remove RRC power on this board. A controller left in the final state can
therefore keep both LEDs visibly energized, with the 100 Hz PWM making the low
end appear nearly steady.

Source inspection found no normal-operation GPIO writer competing with the
discrete LED driver: initialization sets PD10/PD11 high before output mode,
zero duty maps to both high/off, TIM14 calls the PWM tick every 1 ms, and the
app status task supplies zero duty outside final shutdown or LVSD. The observed
board state was not captured with a scope or debugger, so neither the earlier
nonzero-floor explanation nor a current terminal latch is confirmed for the
latest report. Current source cannot command both discrete LEDs continuously
in normal operation. If both remain visibly on while expected to be normal,
identify the running firmware build, then measure PD10/PD11 and inspect battery
mode and app status-task execution on the physical board.
