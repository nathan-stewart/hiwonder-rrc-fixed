/** * @file imu_mpu6050.c * @author Lu Yongping (Lucas@hiwonder.com) * @brief MPU6050 driver implementation * @version 0.1 * @date 2023-05-08 * * @copyright Copyright (c) 2023 * */

#include "imu_mpu6050.h"
#include <string.h>
#include "Fusion.h"

/**
*   @ingroup IMU 
*   @{
*   @addtogroup MPU6050
*   @{
*/

/** * @brief Set MPU6050 gyroscope full-scale range * @param self MPU6050 object pointer * @param fsr @li 0 ±250dps * @li 1 ±500dps * @li 2 ±1000dps * @li 3 ±2000dps * @retval 0 set successfully * @retval !=0 set failed */
int mpu6050_set_gyro_fsr(MPU6050ObjectTypeDef *self, uint32_t fsr)
{
    /* The output is always a signed 16-bit value; the selected range determines the scale per degree (see the datasheet) */
    switch(fsr) {
    case MPU6050_GYRO_FSR_250DPS:
        self->gyro_sf = 131.0f;
        break;
    case MPU6050_GYRO_FSR_500DPS:
        self->gyro_sf = 65.5f;
        break;
    case MPU6050_GYRO_FSR_1000DPS:
        self->gyro_sf = 32.8f;
        break;
    case MPU6050_GYRO_FSR_2000DPS:
        self->gyro_sf = 16.4f;
        break;
    default:
        return -2;
    }
    return self->i2c_write_byte_to_mem(self, MPU6050_GYRO_CONFIG, (uint8_t)(fsr << 3));
}

/**
* @brief Set MPU6050 accelerometer full-scale range * @param self MPU6050 object pointer * @param fsr @li 0 ±2g * @li 1 ±4g * @li 2 ±8g * @li 3 ±16g * @retval 0 set successfully * @retval !=0 set failed */
int mpu6050_set_accel_fsr(MPU6050ObjectTypeDef *self, uint32_t fsr)
{
    switch(fsr) {
    case MPU6050_ACCEL_FSR_2G:
        self->accel_sf = 16384.0f;
        break;
    case MPU6050_ACCEL_FSR_4G:
        self->accel_sf = 8192.0f;
        break;
    case MPU6050_ACCEL_FSR_8G:
        self->accel_sf = 4096.0f;
        break;
    case MPU6050_ACCEL_FSR_16G:
        self->accel_sf = 2048.0f;
        break;
    default:
        return -2;
    }
    return self->i2c_write_byte_to_mem(self, MPU6050_ACCEL_CONFIG, (uint8_t)(fsr << 3));
}

/**
* @brief Set MPU6050 digital low-pass filter
* @param self MPU6050 object pointer
* @param lpf digital low-pass filter frequency(Hz)
* @retval 0 set successfully
* @retval !=0 set failed
*/
int mpu6050_set_lpf(MPU6050ObjectTypeDef *self, uint32_t lpf)
{
    uint8_t data = 0;
    if(lpf > 188) {
        data = 1;
    } else if (lpf > 98) {
        data = 2;
    } else if (lpf > 42) {
        data = 3;
    } else if (lpf > 20) {
        data = 4;
    } else if(lpf > 10) {
        data = 5;
    } else {
        data = 6;
    }
    return self->i2c_write_byte_to_mem(self, MPU6050_CONFIG, data);
}

/**
* @brief Set MPU6050 sample rate
* @param self MPU6050 object pointer
* @param rate new sample rate 4~1000(Hz)
* @retval 0 set successfully
* @retval != set failed
*/
int mpu6050_set_rate(MPU6050ObjectTypeDef *self, uint32_t rate)
{
    uint32_t data = 0;
    if(rate > 1000) {
        rate = 1000;
    }
    if(rate < 4) {
        rate = 4;
    }
    data = 1000 / rate - 1;

    if(self->i2c_write_byte_to_mem(self, MPU6050_SMPLRT_DIV, data) != 0) { // Set sample rate
        return -2;
    }

    if(mpu6050_set_lpf(self, rate / 2) != 0) { // Set the digital low-pass filter to half the sample rate
        return -1;
    }
    return 0;
}

/**
* @brief Read MPU6050 temperature value
* @param self MPU6050 object pointer
* @param temp pointer for temperature result
* @retval 0 read successfully
* @retval !=0 read failed
*/
int mpu6050_get_temperature(MPU6050ObjectTypeDef *self, float *temp)
{
    uint8_t buf[2] = {0};
    uint16_t raw = 0;
    if(self->i2c_read_from_mem(self, MPU6050_TEMP_OUT_H, 2, buf) != 0) {
        return -1;
    }
    raw = (((uint16_t)buf[0]) << 8) | ((uint16_t)buf[1]);
    printf("0x%.4X\r\n", raw);
    *temp = ((float)((int16_t)raw)) / 340.0f + 36.53f;
    return 0;
}

/**
* @brief Read MPU6050 accelerometer values
* @param self MPU6050 object pointer
* @param x pointer to store X result
* @param y pointer to store Y result
* @param z pointer to store Z result
* @retval 0 read successfully
* @retval != read failed
*/
int mpu6050_get_accel(MPU6050ObjectTypeDef *self, float *x, float *y, float *z)
{
    uint8_t buf[6] = {0};
    if(self->i2c_read_from_mem(self, MPU6050_ACCEL_XOUT_H, 6, buf) != 0) {
        return -1;
    }
    int16_t acc_x_raw = ((uint16_t)buf[0] << 8) | (uint16_t)buf[1];
    int16_t acc_y_raw = ((uint16_t)buf[2] << 8) | (uint16_t)buf[3];
    int16_t acc_z_raw = ((uint16_t)buf[4] << 8) | (uint16_t)buf[5];
    *x = (float)((int)acc_x_raw) / self->accel_sf;
    *y = (float)((int)acc_y_raw) / self->accel_sf;
    *z = (float)((int)acc_z_raw) / self->accel_sf;
    return 0;
}

/**
* @brief Read MPU6050 gyroscope values
* @param self MPU6050 object pointer
* @param gx pointer to store X result
* @param gy pointer to store Y result
* @param gz pointer to store Z result
* @retval 0 read successfully
* @retval != read failed
*/
int mpu6050_get_gyro(MPU6050ObjectTypeDef *self, float *gx, float *gy, float *gz)
{
    uint8_t buf[6] = {0};
    if(self->i2c_read_from_mem(self, MPU6050_GYRO_XOUT_H, 6, buf) != 0) {
        return -1;
    }

    int16_t gyro_x_raw = ((uint16_t)buf[0] << 8) | (uint16_t)buf[1];
    int16_t gyro_y_raw = ((uint16_t)buf[2] << 8) | (uint16_t)buf[3];
    int16_t gyro_z_raw = ((uint16_t)buf[4] << 8) | (uint16_t)buf[5];
    *gx = (float)((int)gyro_x_raw) / self->gyro_sf;
    *gy = (float)((int)gyro_y_raw) / self->gyro_sf;
    *gz = (float)((int)gyro_z_raw) / self->gyro_sf;
    return 0;
}

/**
* @brief Read MPU6050 accelerometer, temperature, and gyroscope values
* @param self MPU6050 object pointer
* @param accel pointer to store XYZ acceleration result
* @param gyro pointer to store XYZ angular-velocity result
* @retval 0 read successfully
* @retval !=0 read failed
*/
int mpu6050_get_all(MPU6050ObjectTypeDef *self, float *accel, float *temp, float *gyro)
{
    int16_t raw[7];
    if(mpu6050_get_all_raw(self, raw) != 0) return -1;
    for(uint8_t i = 0u; i < 3u; ++i) {
        accel[i] = (float)raw[i] / self->accel_sf;
        gyro[i] = (float)raw[i + 4u] / self->gyro_sf;
    }
    *temp = (float)raw[3] / 340.0f + 36.53f;
    return 0;
}


/**
* @brief Reset MPU6050 device
* @param self MPU6050 object pointer
* @retval None
*/
static int export_mpu6050_reset(IMU_ObjectTypeDef *self_base)
{
    MPU6050ObjectTypeDef *self = (MPU6050ObjectTypeDef*)self_base;
    uint8_t value = 0u;
    self->initialized = 0u;
    if(self->i2c_read_from_mem(self, MPU6050_WHO_AM_I, 1u, &self->who_am_i) != 0 ||
       self->who_am_i != 0x68u) return -1;
    if(self->i2c_write_byte_to_mem(self, MPU6050_INT_EN_REG, 0u) != 0 ||
       self->i2c_write_byte_to_mem(self, MPU6050_PWR_MGMT_1, 0x80u) != 0) return -2;
    self->sleep_ms(100u);
    if(self->i2c_write_byte_to_mem(self, MPU6050_PWR_MGMT_1, 0x01u) != 0 ||
       self->i2c_write_byte_to_mem(self, MPU6050_CONFIG, 0x03u) != 0 ||
       self->i2c_write_byte_to_mem(self, MPU6050_SMPLRT_DIV, 9u) != 0 ||
       self->i2c_write_byte_to_mem(self, MPU6050_GYRO_CONFIG, 0u) != 0 ||
       self->i2c_write_byte_to_mem(self, MPU6050_ACCEL_CONFIG, 0u) != 0 ||
       self->i2c_write_byte_to_mem(self, MPU6050_INT_PIN_CFG, 0u) != 0) return -3;
    if(self->i2c_read_from_mem(self, MPU6050_CONFIG, 1u, &self->dlpf_config) != 0 ||
       self->i2c_read_from_mem(self, MPU6050_SMPLRT_DIV, 1u, &self->sample_rate_divider) != 0 ||
       self->i2c_read_from_mem(self, MPU6050_GYRO_CONFIG, 1u, &self->gyro_config) != 0 ||
       self->i2c_read_from_mem(self, MPU6050_ACCEL_CONFIG, 1u, &self->accel_config) != 0 ||
       self->i2c_read_from_mem(self, MPU6050_PWR_MGMT_1, 1u, &value) != 0) return -4;
    if((self->dlpf_config & 0x07u) != 3u || self->sample_rate_divider != 9u ||
       (self->gyro_config & 0x18u) != 0u ||
       (self->accel_config & 0x18u) != 0u || (value & 0x40u) != 0u) return -5;
    self->gyro_sf = 131.0f;
    self->accel_sf = 16384.0f;
    if(self->i2c_write_byte_to_mem(self, MPU6050_INT_EN_REG, 1u) != 0) return -6;
    self->initialized = 1u;
    return 0;
}

/**
* @brief Enable/disable MPU6050 FIFO interrupt
* @param self MPU6050 object pointer
* @param enable @li true enable FIFO interrupt
* @li false disable FIFO interrupt
* @retval 0 set successfully
* @retval !=0 set failed
*/
int mpu6050_enable_int(MPU6050ObjectTypeDef *self, bool enable)
{
    if(enable) {
        if(self->i2c_write_byte_to_mem(self, MPU6050_INT_EN_REG, 0x01) != 0) {
            return -1;
        }
    } else {
        if(self->i2c_write_byte_to_mem(self, MPU6050_INT_EN_REG, 0x00) != 0) {
            return -1;
        }
    }
    return 0;
}


/**
* @brief Read all sensor values from the MPU6050 and update object members
* @param self_ MPU6050 object pointer
* @retval 0 update successful
* @retval !=0 update failed
*/
static int export_mpu6050_update(IMU_ObjectTypeDef *self_base)
{
	MPU6050ObjectTypeDef *self = (MPU6050ObjectTypeDef*)self_base;
    int16_t raw[7];
    if(mpu6050_get_all_raw(self, raw) != 0) return -1;
    memcpy(self->raw, raw, sizeof(raw));
    for(uint8_t i = 0u; i < 3u; ++i) {
        self->accel[i] = (float)raw[i] / self->accel_sf;
        self->gyro[i] = (float)raw[i + 4u] / self->gyro_sf;
    }
    self->temperature = (float)raw[3] / 340.0f + 36.53f;
    return 0;
}

int mpu6050_get_all_raw(MPU6050ObjectTypeDef *self, int16_t raw[7])
{
    uint8_t bytes[14];
    if(self->i2c_read_from_mem(self, MPU6050_ACCEL_XOUT_H, sizeof(bytes), bytes) != 0)
        return -1;
    for(uint8_t i = 0u; i < 7u; ++i)
        raw[i] = (int16_t)(((uint16_t)bytes[2u*i] << 8) | bytes[2u*i + 1u]);
    return 0;
}


static int export_mpu6050_get_euler(IMU_ObjectTypeDef *self, float *rpy)
{
	memcpy(rpy, &((MPU6050ObjectTypeDef*)self)->euler, sizeof(FusionEuler));
	return 0;
}


static int export_mpu6050_get_quat(IMU_ObjectTypeDef *self, float *quat)
{
	memcpy(quat, &((MPU6050ObjectTypeDef*)self)->quat, sizeof(FusionQuaternion));
	return 0;
}

static int export_mpu6050_get_accel(IMU_ObjectTypeDef *self, float *accel)
{
	memcpy(accel, &((MPU6050ObjectTypeDef*)self)->accel, sizeof(float) * 3);
	return 0;
}

static int export_mpu6050_get_gyro(IMU_ObjectTypeDef *self, float *gyro)
{
	memcpy(gyro, &((MPU6050ObjectTypeDef*)self)->gyro, sizeof(float) * 3);
	return 0;
}
/** * @brief Initialize MPU6050 object memory * @param obj pointer to object to initialize * @param dev_addr device address * @retval None *
*/
void mpu6050_object_init(MPU6050ObjectTypeDef *obj, uint8_t dev_addr)
{
    memset(obj, 0, sizeof(MPU6050ObjectTypeDef));
    FusionAhrsInitialise(&obj->ahrs);
    FusionOffsetInitialise(&obj->offset, 100);
    obj->dev_addr = dev_addr;
    obj->base.reset = export_mpu6050_reset;
    obj->base.update = export_mpu6050_update;
	obj->base.get_euler = export_mpu6050_get_euler;
	obj->base.get_quat = export_mpu6050_get_quat;
	obj->base.get_accel = export_mpu6050_get_accel;
	obj->base.get_gyro = export_mpu6050_get_gyro;
}

/** @} */
/** @} */
