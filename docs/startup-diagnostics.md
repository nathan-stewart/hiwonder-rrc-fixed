# RRC startup diagnostics

The startup diagnostic build is opt-in and does not change battery policy or
motor safety behavior. It uses the discrete indicator driver's active-low
PD10 output for startup/fault pulse groups; those diagnostic pulses do not
depend on FreeRTOS timers. Normal application operation leaves PD10/PD11 to the
shutdown status service. The normal build remains unchanged unless
`STARTUP_DIAGNOSTICS=1` is supplied.

The Makefile reuses object paths between configurations. Always run `make clean`
before switching between normal and diagnostic builds.

## Build artifacts

Preserved failing artifacts from the initial investigation are under
`/tmp/rrc_startup_forensics_current/`. Their original BIN hash is
`b783a3f55aceafd9597cf6efe4a468f2f599428495d254bb466c9ca44b0b953d`.

The last candidate working revision is `f518dd7` (`back to 2 hz update on
battery`). It was built in the detached worktree `/tmp/rrc-known-good/`; its BIN
hash is `ff0bd9c6470aec1facfc95f59de242a45c4d5e8cb090b58b1906d1c1d7faa76c`.
No earlier saved BIN/HEX/ELF was found under the accessible project or
`/home/nps` trees.

From the firmware repository root, build the isolated diagnostic artifact with
all other diagnostic probes explicitly disabled:

```sh
make clean TARGET=RosRobotControllerM4_startup_diag
make STARTUP_DIAGNOSTICS=1 \
  SCHEDULER_BLINK_PROBE=0 UART1_TX_POLL_PROBE=0 \
  BUZZER_GPIO_SQUARE_PROBE=0 UART3_BOOT_ISOLATION=0 \
  BUZZER_GPIO_PROBE=0 BUZZER_TIM12_PROBE=0 \
  TARGET=RosRobotControllerM4_startup_diag
```

The generated files are:

- `build-gcc/RosRobotControllerM4_startup_diag.bin`
- `build-gcc/RosRobotControllerM4_startup_diag.hex`
- `build-gcc/RosRobotControllerM4_startup_diag.elf`
- `build-gcc/RosRobotControllerM4_startup_diag.map`

The diagnostic BIN SHA256 from this build is
`440da5df47ce0aafa216c81ce0eeaaa6d2b29aaf5c75f928207bab323ecb8019`.

Use the BIN with ROM bootloader `stm32flash`; the tool infers the binary size.
Enter the bootloader with the physical BOOT/RST sequence, then use the RRC
serial device path for the connected board:

```sh
stm32flash -w build-gcc/RosRobotControllerM4_startup_diag.bin \
  -v -g 0x08000000 /dev/serial/by-id/usb-1a86_USB_Single_Serial_5AE2006544-if00
```

The equivalent Intel HEX command is:

```sh
stm32flash -w build-gcc/RosRobotControllerM4_startup_diag.hex \
  -v -g 0x08000000 /dev/serial/by-id/usb-1a86_USB_Single_Serial_5AE2006544-if00
```

If that by-id path differs on the host, substitute the RRC bridge's actual
`/dev/serial/by-id/...` path. This command is documentation only; flashing is
always a deliberate manual operation.

## LED interpretation

Each successful startup stage emits one pulse group, then startup continues.
Groups have a 350 ms pause after them. If startup stops, the last completed
group identifies the last reached stage:

| One-time pulse group | Meaning |
|---:|---|
| 1 | GPIO initialized |
| 2 | Peripheral initialization completed |
| 3 | RTOS objects and task creation succeeded |
| 4 | Scheduler is running; packet TX task entered |
| 5 | Application task entered |

Faults repeat a pulse group with a 900 ms pause. The repeated group identifies
the failure:

| Repeating pulse group | Meaning |
|---:|---|
| 1 | `Error_Handler` |
| 2 | FreeRTOS allocation failure |
| 3 | FreeRTOS stack overflow |
| 4 | HardFault |
| 5 | MemManage fault |
| 6 | BusFault |
| 7 | UsageFault |
| 8 | FreeRTOS assertion |
| 9 | RTOS object, task, or software timer creation/start failure |
| 10 | `osKernelStart` failed or returned |

Once application startup completes, RGB2 shows the green heartbeat pulse
(500 ms rise, 500 ms fall, then 1000 ms dark) and PD10/PD11 remain off during
ordinary operation. The diagnostic pulse code
uses the discrete LED owner API. Stage/fault indications do not use the LED
queue or software timer being diagnosed.

## Fault record

`startup_diag_fault_record` is placed in `.noinit`, so it survives a warm reset
but not power loss. On a fault it records a magic value, fault code, last
startup stage, SCB fault registers, exception return value, stacked SP, and the
stacked core registers including PC when the frame address is valid. It can be
inspected with a debugger while the fault loop is active or after a warm reset.
For floating-point exception frames, the recorder skips the extended FP area
before reading the core PC.

The diagnostic build enables FreeRTOS stack-overflow checking level 2 and the
malloc-failure hook. Task and timer handles and app timer-start results are
checked explicitly. All diagnostic behavior is gated by
`STARTUP_DIAGNOSTICS`; remove the flag and the added diagnostic source to return
to the normal image.
