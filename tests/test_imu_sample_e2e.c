#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "qmi8658.h"
#include "imu_sample_protocol.h"

static uint8_t registers[256];

static int read_registers(void *context, uint8_t reg, uint8_t *data, uint16_t length)
{
    (void)context;
    memcpy(data, &registers[reg], length);
    return 0;
}

static void set_word(uint8_t reg, int16_t value)
{
    uint16_t bits = (uint16_t)value;
    registers[reg] = (uint8_t)bits;
    registers[(uint8_t)(reg + 1u)] = (uint8_t)(bits >> 8);
}

static int emit_sample(int16_t temperature, int16_t ax, int16_t ay, int16_t az,
                       int16_t gx, int16_t gy, int16_t gz, uint32_t sequence)
{
    set_word(QMI8658_REG_TEMP_L, temperature);
    set_word(QMI8658_REG_TEMP_L + 2u, ax);
    set_word(QMI8658_REG_TEMP_L + 4u, ay);
    set_word(QMI8658_REG_TEMP_L + 6u, az);
    set_word(QMI8658_REG_TEMP_L + 8u, gx);
    set_word(QMI8658_REG_TEMP_L + 10u, gy);
    set_word(QMI8658_REG_TEMP_L + 12u, gz);
    registers[QMI8658_REG_STATUSINT] = 0x03u;

    Qmi8658 device = { .initialized = 1u, .revision_id = 0x7Cu };
    int16_t canonical[7];
    if(qmi8658_read_raw(&device, NULL, read_registers, canonical) != 0) return 1;
    const uint32_t diagnostics[6] = { 0u, 0u, 0u, 100u, 120u, 168000000u };
    uint8_t payload[IMU_SAMPLE_WIRE_LENGTH];
    size_t length = imu_encode_sample_v3(payload, 987654321u, sequence,
                                          canonical, diagnostics, 2u,
                                          device.revision_id);
    if(length != sizeof(payload)) return 2;
    for(size_t i = 0u; i < length; ++i) printf("%02x", payload[i]);
    putchar('\n');
    return 0;
}

int main(void)
{
    if(emit_sample(-1234, 2345, -6789, 12345, -2345, 6789, -12345, 42u) != 0)
        return 1;
    if(emit_sample(11715, 11, 163, 16125, -509, 641, -75, 43u) != 0)
        return 1;
    return 0;
}
