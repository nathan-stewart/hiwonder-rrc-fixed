# RGB status indicators

Normal firmware builds include the autonomous RGB2 status indicator. The
one-shot hardware test remains available with `RGB_HARDWARE_TEST=1` and takes
precedence over this status service.

RGB2 is the pixel near the buttons. RGB1, near the servo end, is held black by
the status service unless the host sends the RGB1 command. The host protocol
does not expose RGB2. SPI1 transmit remains DMA based, uses the static RGB
frame buffer, and sends only when the displayed color changes. Indicator
channels use value 8/255, about 3% intensity; amber uses red 8 and green 3.

| Controller condition | RGB2 indication |
| --- | --- |
| Initializing | Steady blue |
| Normal operation | Steady green |
| Undervoltage persistence pending | Steady amber |
| Battery protection latched | Steady red |
| Diagnostic voltage injection active | Blue pulse, 100 ms each second |
| Internal fault reported to the RGB status service | Red flash, 250 ms on/off |

Battery protection is checked before diagnostic and normal indications, so a
latched protection state always displays red. Diagnostic injection takes
precedence over the pending amber indication until protection latches.

`rgb_led_status_report_internal_fault()` latches the fault indication for a
detector to report. The current firmware has no general runtime internal-fault
detector wired to this API; existing fatal startup/error loops stop normal
application servicing.
