# AGENTS.md

## Project purpose

This repository is a maintained GCC/Linux fork of the Hiwonder RRC Lite STM32F407 firmware used as the motor/IO controller for a Raspberry Pi 4 ROS 2 tank/crawler.

Do not optimize for compatibility with the original Keil project or for upstream submission. Optimize for a clean, understandable, reliable GCC build for this specific board.

## Hardware facts

- MCU: STM32F407 family; target STM32F407VET6 / 512 KiB flash.
- Board HSE crystal: 16.000 MHz.
- Correct 168 MHz PLL:
  - HSE_VALUE = 16000000
  - PLLM = 8
  - PLLN = 168
  - PLLP = 2
  - PLLQ = 7
- The original source incorrectly assumed an 8 MHz HSE in places.
- Visible blue/system LED on this board is PD10, active low.
- Original source labels LED_SYS as PE10; PE10 does not control the visible system LED on this board.
- PD10 must be removed from the CubeMX-generated unused/analog GPIO mask when used as LED_SYS.
- PD3 is unconnected in the RRC Lite V1.0 schematic (STM32 U1 pin 84 has no off-chip net). It is not a motor enable, driver fault, switch, or hardware interlock. Configure it as an unused analog input with no pull, and do not use it to gate motor control. The former `MOTOR_ENABLE` source designation was incorrect.
- PD9 is MASTER_RX. Do not drive it as a diagnostic output.
- PD11-PD14 are LCD pins. Do not repurpose them casually.
- USB serial bridge is separate from the STM32 and may stay enumerated even when the application firmware is dead.

## Build assumptions

Primary environment is Linux with GNU Arm Embedded GCC.

The tree has intentionally been normalized toward consistent path casing. Generic structural names such as inc, src, and similar path components may be lowercase even inside vendor-derived trees. Preserve the current convention rather than mechanically restoring vendor case.

The Keil project is not authoritative and may be absent. Do not reintroduce Keil-specific build dependencies unless explicitly requested.

After changes to path names, startup code, clock code, linker settings, or generated peripheral configuration, use a clean build:

```text
make clean
make
```

## Flashing

The board is flashed through the STM32 ROM bootloader using stm32flash.

Do not use stale hard-coded binary lengths. Use the current binary size or let stm32flash infer it when possible.

A factory firmware backup exists separately. Do not modify or overwrite it.

Entering the ROM bootloader requires the physical BOOT/RST button sequence. Do not assume unattended firmware flashing is available.

## Wire protocol

Application UART: 1,000,000 baud, 8N1.

Frame:

```text
AA 55 FUNC LEN DATA... CRC8
```

CRC: CRC-8/MAXIM-DOW, reflected polynomial 0x8C, init 0, over FUNC + LEN + DATA.

Function IDs:

```text
00 SYS
01 LED
02 BUZZER
03 MOTOR
04 PWM_SERVO
05 BUS_SERVO
06 KEY
07 IMU
08 GAMEPAD
09 SBUS
0A OLED
```

Motor command semantics:

```text
MOTOR_SINGLE  0
MOTOR_MULTI   1
STOP_SINGLE   2
STOP_MULTI    3
SET_TYPE      5
SET_ENCODER_DIVISOR 8
```

Desired fork behavior:

- speed 0.0 = active closed-loop zero speed
- STOP = hard safe state: disable/brake as appropriate and clear PID state
- a later speed command may re-enable the channel

Do not collapse STOP into a zero-speed command.
The encoder divisor is independently configurable and must not be replaced
by motor profile selection; the drivetrain default is 1872 counts/revolution.

## Current bring-up status

The GCC firmware now:

- builds
- flashes
- runs with the corrected 16 MHz HSE configuration
- uses PD10 as the real blue/system LED
- fast-blinks PD10 during startup
- switches to a slower blink once normal application startup completes
- runs the FreeRTOS scheduler and application task
- emits normal battery/system telemetry over the 1,000,000 baud application UART
- handles K1/K2 button events
- chirps the buzzer on button events

Application/RTOS startup is therefore proven working.

Do not return to scheduler-startup, clock, LED-pin, buzzer, or basic UART bring-up debugging unless new evidence specifically points there.

The IMU task is currently intentionally disabled. The tank does not presently depend on the RRC Lite onboard IMU.

Keep protocol function ID 0x07 reserved. Do not renumber protocol functions.

## Current motor-control investigation

The remaining active bring-up issue is brushed-motor operation.

Known facts:

- valid MOTOR_SINGLE packets match the stock packet format
- motor IDs are zero-based in the current firmware handler: IDs 0 through 3
- STOP clears controller state and PWM
- a later valid speed command re-enables closed-loop control
- requested speeds may be clamped by the configured motor type
- no motor motion has yet been observed in the current firmware build

The motor-control path is:

```text
UART RX
-> packet parser
-> motor packet handler
-> encoder_motor_set_speed()
-> periodic encoder/PID controller
-> motor PWM callback
```

The schematic investigation established that PD3 is unconnected and has no relationship to the motor driver. The DRV8870 motor inputs are PE13 (IN2) and PE14 (IN1); the driver has no separate enable or fault output. Do not reinstate a PD3 software gate or interpret its raw input level as hardware state.

Do not assume any source pin mapping is correct merely because it exists in vendor-derived source. This board has already demonstrated stale vendor hardware assumptions, including:

- 8 MHz HSE in source versus the actual 16 MHz crystal
- PE10 system LED in source versus the actual PD10 LED

Before modifying motor behavior:

1. verify current motor IDs against the physical silk-screened motor ports
2. trace the existing stock motor-control path before adding new protocol behavior

Do not keep increasing requested RPS when diagnosing complete lack of motion. Once a command is already above the configured controller clamp or practical breakaway region, higher values do not provide useful information.

## Firmware versus host responsibility

Firmware owns:

- packet parsing
- encoder handling
- PID/control-loop implementation
- PWM generation
- board-local hardware handling
- genuine controller-local safety/interlock behavior
- telemetry that represents real controller or hardware state

Python/ROS owns:

- motor port mapping
- left/right assignment
- motor inversion
- `/cmd_vel` behavior
- host watchdog policy
- test sequencing
- tank-level behavior

Do not move tank-level behavior into firmware merely because it is convenient during debugging.

## Protocol extension policy

Prefer the existing RRC Lite packet/function conventions.

Do not invent new firmware commands merely to support debugging.

A new motor-status/query command is justified only if it exposes genuine controller or hardware state that the host cannot already know.

Potentially useful status includes:

- encoder-measured speed
- actual PWM output
- actual motor direction
- control-enable state
- real hardware gate/interlock state
- genuine fault state

A status command that merely echoes:

- the last requested speed
- the last motor ID
- data the host itself just transmitted

is not useful.

Any new motor command should fit under the existing `PACKET_FUNC_MOTOR` function and follow the style of SINGLE, MULTI, STOP, and SET_TYPE rather than introducing a separate debug protocol.

## IMU / reset history

Factory firmware showed a warm-reset problem: after a plain STM32 reset, motors stopped and the board LED returned, but telemetry/button chirps could fail to return while the USB bridge remained enumerated.

A plausible source-level contributor was the external IMU interrupt surviving MCU reset while RTOS synchronization objects were not yet ready.

Existing protections/fixes may include:

- mask IMU EXTI until its semaphore exists and MPU initialization/reset is complete
- clear stale EXTI/NVIC pending state before enabling the IRQ
- only then allow the IMU task to block on its semaphore

The IMU task is currently disabled.

Do not remove these protections casually. Verify them against current source before changing them.

## Host serial / reset behavior

The separate WCH USB serial bridge can affect STM32 boot/reset behavior depending on host serial control-line state.

Normal host software must not leave DTR/RTS in a state that prevents the STM32 application from booting after reset.

Normal ROS or monitoring software should treat DTR/RTS as benign/inactive control lines during ordinary operation.

Do not depend on accidental serial-open behavior as the firmware update mechanism. Firmware update still uses the deliberate physical BOOT/RST sequence.

## GPIO diagnostics

Known-good diagnostic LED: PD10, active low.

Direct register sequence:

```c
RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN;
(void)RCC->AHB1ENR;

GPIOD->MODER &= ~(3U << 20);
GPIOD->MODER |=  (1U << 20);

GPIOD->BSRR = (1U << 26);  /* PD10 low -> LED ON */
```

Use raw GPIO writes only for tightly scoped diagnostics.

Prefer the normal LED_SYS abstraction for permanent code.

## Source editing rules

- Prefer minimal, reviewable changes.
- Separate diagnostic changes from functional fixes.
- Do not change behavior during naming/comment cleanup.
- Preserve the current filename/path casing strategy.
- Comments should be in English.
- Do not regenerate CubeMX output blindly; it may restore incorrect assumptions such as PE10 for LED_SYS, PD10 as analog, or 8 MHz HSE.
- If .ioc metadata disagrees with proven hardware, update the metadata rather than trusting it.
- Avoid unrelated formatting churn in debugging commits.
- Do not rewrite architecture while trying to isolate one hardware/control-path fault.

## Debugging style

Before adding another signal flare, inspect the implementation and identify exact blocking/failure paths.

When instrumentation is necessary:

- instrument one boundary at a time
- make the result binary and unambiguous
- remove temporary diagnostics once the fault is isolated
- do not infer application success from USB enumeration alone
- distinguish “task was created” from “task actually ran”
- distinguish “command was received” from “hardware was actually driven”
- do not treat writing and reading back an internal variable as proof of motor operation

Known-good observable progression:

```text
PD10 startup blink
-> scheduler starts
-> app task runs
-> PD10 slow running blink
-> button timer runs / button chirps
-> packet TX runs / battery telemetry appears
-> motor packet parsing
-> motor controller/PID path
-> actual PWM/hardware output
-> physical motor motion
```

The progression is currently proven through battery telemetry and button operation. The unresolved boundary is the motor-control/output path.

## Safety

The crawler motors may move unexpectedly during firmware testing.

- Keep tracks/wheels safely supported.
- Do not use PD3 as a status, diagnostic, enable, or interlock signal; it is unconnected in the schematic.
- Treat STOP behavior as safety-critical.
- Do not flash the old lesson/demo HEX as the target firmware.
- Do not perform read-unprotect; the factory backup was obtained without it.
- Do not use increasingly large speed commands as a substitute for understanding why PWM/output is absent.

## Expected agent behavior

When investigating this firmware:

- inspect the repository directly rather than asking the user to grep files
- cite exact files/functions/lines or give clear “find this / replace with this” placement context
- prefer root-cause analysis over repeated blind instrumentation
- do not undo already-proven hardware corrections
- if proposing a change, state what observation would confirm or falsify the hypothesis
- keep changes small enough to review with git diff
- do not move tank/application behavior from Python/ROS into firmware without a controller-local reason
- do not invent protocol commands unless they provide real controller/hardware information
- preserve stock firmware style when extending existing packet behavior
