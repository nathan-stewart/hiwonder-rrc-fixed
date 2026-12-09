#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "imu_mpu6050.h"

static uint8_t registers[256];
static unsigned writes;
static int fail_identity_read;

static int fake_write(MPU6050ObjectTypeDef *self, uint8_t reg, uint8_t value)
{
    (void)self;
    ++writes;
    registers[reg] = value;
    return 0;
}

static int fake_read(MPU6050ObjectTypeDef *self, uint8_t reg, uint32_t length,
                     uint8_t *data)
{
    (void)self;
    if(fail_identity_read && reg == MPU6050_WHO_AM_I) return -1;
    memcpy(data, &registers[reg], length);
    return 0;
}

static void no_delay(uint32_t ms) { (void)ms; }
void FusionAhrsInitialise(FusionAhrs *ahrs) { memset(ahrs, 0, sizeof(*ahrs)); }
void FusionOffsetInitialise(FusionOffset *offset, unsigned int samples)
{ memset(offset, 0, sizeof(*offset)); (void)samples; }

static void prepare(MPU6050ObjectTypeDef *imu)
{
    mpu6050_object_init(imu, MPU6050_DEV_ADDR_1);
    imu->i2c_write_byte_to_mem = fake_write;
    imu->i2c_read_from_mem = fake_read;
    imu->sleep_ms = no_delay;
}

int main(void)
{
    MPU6050ObjectTypeDef imu;
    memset(registers, 0, sizeof(registers));
    writes = 0u;
    fail_identity_read = 0;
    prepare(&imu);
    registers[MPU6050_WHO_AM_I] = 0x05u;
    assert(imu.base.reset((IMU_ObjectTypeDef *)&imu) != 0);
    assert(writes == 0u);
    assert(imu.initialized == 0u);

    memset(registers, 0, sizeof(registers));
    writes = 0u;
    fail_identity_read = 1;
    prepare(&imu);
    assert(imu.base.reset((IMU_ObjectTypeDef *)&imu) != 0);
    assert(writes == 0u);
    fail_identity_read = 0;

    memset(registers, 0, sizeof(registers));
    writes = 0u;
    prepare(&imu);
    registers[MPU6050_WHO_AM_I] = 0x68u;
    assert(imu.base.reset((IMU_ObjectTypeDef *)&imu) == 0);
    assert(imu.initialized == 1u);
    assert(imu.sample_rate_divider == 9u);
    assert(imu.dlpf_config == 3u);
    assert((imu.accel_config & 0x18u) == 0u);
    assert((imu.gyro_config & 0x18u) == 0u);

    /* One contiguous 14-byte register window preserves the chip's native
     * signed X/Y/Z, temperature and gyro words. */
    const int16_t values[7] = {-16384, 1234, 32767, -100, -32768, -1, 250};
    for(unsigned i = 0; i < 7; ++i) {
        uint16_t bits = (uint16_t)values[i];
        registers[MPU6050_ACCEL_XOUT_H + 2u*i] = (uint8_t)(bits >> 8);
        registers[MPU6050_ACCEL_XOUT_H + 2u*i + 1u] = (uint8_t)bits;
    }
    int16_t output[7] = {0};
    assert(mpu6050_get_all_raw(&imu, output) == 0);
    assert(memcmp(values, output, sizeof(values)) == 0);
    return 0;
}
