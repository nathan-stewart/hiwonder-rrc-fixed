# RGB hardware test

This opt-in image runs one RGB demonstration at application startup. It does
not add an RGB serial command or status pattern. The production firmware build
is unchanged unless `RGB_HARDWARE_TEST=1` is supplied.

The test sends static GRB data, MSB first, over SPI1 MOSI on PA7. SPI1 transmit
uses DMA2 Stream 3, Channel 3. The frame buffer is static, and a changed color
is the only reason to transmit. Each frame has 120 zero bytes before and after
pixel data, about 366 us low at the configured 2.625 MHz SPI clock. The leading
reset also gives the first frame a defined low interval after MCU startup.

The sequence is: both LEDs off; RGB2 (near the buttons) red, green, blue; RGB2
off; RGB1 (near the servo end) red, green, blue; both LEDs off. Colors use
value 8/255 (about 3% brightness) and are held for 700 ms. Two chirps mark
RGB2's sequence and one chirp marks RGB1's sequence, after the preceding
off/reset frame. The final black frame is silent.

The LED components have no part numbers in the board schematic. The timing
encoding follows the legacy WS2812B timing implied by the archived Hiwonder
RGB driver. Confirm the LED marking and inspect the PA7/RGB_IN waveform if the
demonstration does not work; WS2812B revisions have different timing limits.

Build in an isolated output directory so existing firmware artifacts remain
available:

```sh
make RGB_HARDWARE_TEST=1 BUILD_DIR=build-rgb
```

The test image is `build-rgb/RosRobotControllerM4.bin`. Enter the STM32 ROM
bootloader with the physical BOOT/RST sequence, then flash it with the local
RRC serial device, for example:

```sh
stm32flash -w build-rgb/RosRobotControllerM4.bin -v -g 0x08000000 /dev/ttyUSB0
```

Build the normal firmware again before returning to regular operation.
