# RRC Lite firmware fixes for tank_ros

Base: Hiwonder `ros` branch commit `a72a60d331c614b32ef438b6fb89ac86be52c512`.

This change set deliberately preserves the existing RRC wire protocol. It fixes
behavior behind existing motor commands and adds the motor-type command (`0x05`)
used by Hiwonder's later lesson firmware.

## 1. Warm-reset recovery

The MPU6050 is external to the STM32 and is not reset by the STM32 `NRST` pin.
On a warm reset it can therefore continue producing data-ready edges while the
STM32 reboots.

The original startup code enables `EXTI15_10_IRQn` before FreeRTOS has created
`mpu6050_data_readyHandle`. The EXTI ISR unconditionally calls
`osSemaphoreRelease(mpu6050_data_readyHandle)`. On a warm reset this creates a
race where a live MPU6050 can interrupt early startup and call the RTOS with an
invalid semaphore handle.

Fix:

* Keep the IMU EXTI NVIC line disabled during early startup.
* Initialize the RTOS semaphore and reset/configure the MPU6050 first.
* Clear stale EXTI/NVIC pending state and then enable the IRQ from the IMU task.
* Retain a NULL-handle guard in the EXTI ISR as defense in depth.

This is the leading source-level explanation for the observed behavior:
cold power-on succeeds, while pressing RST leaves the board powered but with no
IMU/battery/button application behavior.

## 2. Motor command hardening

The motor packet interface remains:

* `0x00` MOTOR_SINGLE: `cmd, id, float32 rps`
* `0x01` MOTOR_MULTI: `cmd, count, (id, float32 rps)...`
* `0x02` MOTOR_STOP_SINGLE: `cmd, id`
* `0x03` MOTOR_STOP_MULTI: `cmd, bitmask`
* `0x05` MOTOR_SET_TYPE: `cmd, type` (compatible with Hiwonder lesson firmware)

Added validation prevents malformed exploratory commands from indexing outside
the four-motor array or accepting NaN/Inf speed values.

## 3. Zero velocity versus STOP

The distinction is intentional:

* A speed command, including `0.0 rps`, enables normal velocity control.
* STOP immediately forces PWM to zero, clears PID history/current PWM, and
  disables the velocity controller until the next speed command.

The original incremental PID implementation could preserve a non-zero
`current_pulse` when the requested and measured speeds reached approximately
zero. The new zero-speed settling path clears this accumulated state once the
motor is stationary (`|rps| < 0.02`). If the motor is externally moving above
that threshold, the zero setpoint remains an active feedback target.

## 4. Motor 4 encoder typo

The original source configures TIM3 as motor 4's encoder timer but calls
`HAL_TIM_Encoder_Start(&htim4, ...)`. This is corrected to `htim3`.

## First hardware tests

Keep the chassis supported/off the ground.

1. Flash the new firmware and cold boot.
2. Confirm normal ~50 Hz IMU and ~2 Hz supply telemetry (the previous battery
   interval was 10 seconds; the compile-time interval is now 500 ms).
3. Press RST normally. Confirm the same telemetry and K1/K2 chirps return
   without power-cycling.
4. Send motor type JGB37 if desired (`MOTOR 0x05`, type `0x01`).
5. Command one motor at a modest speed, then command `0.0` and verify controlled
   stop.
6. Command it again, then use STOP_SINGLE and verify immediate PWM shutdown.
7. Confirm a subsequent non-zero speed command re-enables that motor.

The factory firmware backup remains the recovery image:
SHA-256 `0cd6c8b318970f1ed3be80b25f79a2470fc002c3ded6ee4dda90c3b8fdee78c8`,
size 1,048,576 bytes.
