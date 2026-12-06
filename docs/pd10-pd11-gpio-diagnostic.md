# Host-serial PD10/PD11 GPIO diagnostic

This is an opt-in diagnostic firmware feature for investigating whether the
observed blue LEDs are LED2/LED3 and whether their electrical behavior matches
the GPIO configuration. The production build does not include the diagnostic
subcommand or GPIO override. No shutdown or heartbeat state machine is changed.

The host utility is `rrc_fixed/tools/led_diag.py`, following the existing
`battery_diag.py` and `servo_diag.py` serial packet pattern. It uses the normal
RRC application UART and existing MOTOR function `0x03`, under diagnostic-only
subcommand `0x0D` / reply `0x8D`.

```sh
./led_diag.py status
./led_diag.py set 0 0
./led_diag.py set 1 0
./led_diag.py set 0 1
./led_diag.py set 1 1
./led_diag.py status
./led_diag.py release
```

For `set`, each argument is an electrical level: `0` means HIGH/off and `1`
means LOW/on. A set is held for at most 30 seconds, then the ordinary indicator
driver regains ownership. `release` returns ownership immediately. Battery
protection rejects new overrides and cancels an active override when protection
latches. The diagnostic does not change battery policy or motor control. Avoid
sending motor commands while observing the LEDs.

`status` first queries the running firmware identity through the existing
`0x0C/0x8C` query, then requests the diagnostic snapshot. It reports battery
protection mode/reason and undervoltage persistence, host lifecycle and final
shutdown latch, requested PWM duties, PWM phase, duty-refresh age, override
state/time remaining, and GPIOD MODER, OTYPER, PUPDR, ODR, IDR and AFRH. It also
decodes the PD10/PD11 mode, output type, pull, output latch, input sample and
alternate function. The initial status request is read-only and does not
change the pins.

## Verify the production image before flashing diagnostics

Query the board while the production image is running, then compare the
returned identity with the local production artifact manifest:

```sh
python3 rrc_fixed/tools/battery_diag.py \
  --port /dev/serial/by-id/<RRC-device> status

python3 tools/compare_firmware_identity.py \
  --manifest rrc_fixed/build-production/firmware-manifest.json \
  --identity-text 'git=<identity-from-status>'
```

Record the identity and battery protection state. A mismatch means the current
behavior cannot be attributed to the local production artifact.

## Build and flash the diagnostic image

Use the project-root Makefile. It builds into a dedicated artifact directory,
enables battery, servo, and LED diagnostic interfaces, and writes a manifest.
No environment variables or manual compiler flags are needed:

```sh
make firmware-diagnostic
make flash-diagnostic
```

The build does not flash. The flash target validates the diagnostic manifest,
mode, checksum and declared capabilities before prompting for the deliberate
ROM-bootloader procedure. It leaves `tank.service` stopped so diagnostics can
use the host serial port.

Once diagnostic firmware is running, first query the unmodified state:

```sh
ssh nps@tank python3 /tmp/led_diag.py --port /dev/serial/by-id/<RRC-device> status
```

Then use the `set` combinations above and observe both LEDs while polling
`status`. Compare ODR to IDR at PD10 and PD11. If ODR follows the requested
state but IDR does not, the pin configuration or electrical path disagrees
with the output latch. If both registers follow requests but the observed LEDs
do not, the lit components do not behave as the mapped PD10/PD11 LED nets
imply. Use `release` when finished; otherwise the 30-second override timeout
restores driver ownership. Start `tank.service` after diagnostics are complete.
