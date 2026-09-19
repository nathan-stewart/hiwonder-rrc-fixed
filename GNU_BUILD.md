# GNU Arm Embedded build

This build is derived from `MDK-ARM/RosRobotControllerM4.uvprojx` and targets
`STM32F407VET6`.

## Build

```sh
arm-none-eabi-gcc --version
make clean
make -j$(nproc)
```

Expected outputs:

- `build-gcc/RosRobotControllerM4.elf`
- `build-gcc/RosRobotControllerM4.hex`
- `build-gcc/RosRobotControllerM4.bin`
- `build-gcc/RosRobotControllerM4.map`

## Important GCC substitutions

The Keil project uses the RVDS FreeRTOS Cortex-M4F port. The GCC build uses the
corresponding source already present in the tree:

`Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F/port.c`

The Keil-specific `Hiwonder/Misc/syscall.c` is excluded and replaced by
`gcc/gcc_syscalls.c`, which routes newlib stdout/stderr through SEGGER RTT.

The linker map matches the Keil project:

- Flash: `0x08000000`, 512 KiB
- SRAM1+SRAM2: `0x20000000`, 128 KiB
- Cortex-M4F hard-float ABI

## First-build validation

Do **not flash immediately**. First inspect:

```sh
arm-none-eabi-size build-gcc/RosRobotControllerM4.elf
arm-none-eabi-objdump -h build-gcc/RosRobotControllerM4.elf
arm-none-eabi-objdump -t build-gcc/RosRobotControllerM4.elf | grep -E 'Reset_Handler|main|app_task_entry|packet_rx_task_entry'
sha256sum build-gcc/RosRobotControllerM4.bin
```

The GNU binary is not expected to byte-match the Keil binary because the
compiler, libraries, layout and optimization differ. We are checking that the
image is structurally sane and within the correct memory ranges.
