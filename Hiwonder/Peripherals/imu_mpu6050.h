/** * @file imu_mpu6050.h * @author Lu Yongping (Lucas@hiwonder.com) * @brief MPU6050 register list, functions, data structures, etc. * @version 0.1 * @date 2023-05-08 * * @copyright Copyright (c) 2023 * */
 
#ifndef __IMU_MPU6050_H_
#define __IMU_MPU6050_H_

#include "imu.h"
#include <stdbool.h>
#include "Fusion.h"

/**
*   @defgroup IMU 
*   @{
*   @defgroup MPU6050
*   @{
*/


/**
*@defgroup MPU6050 constants
* @{
*/
#define MPU6050_GYRO_FSR_250DPS  0  /**< MPU6050 gyroscope range is ±250°/s */
#define MPU6050_GYRO_FSR_500DPS  1  /**< MPU6050 gyroscope range is ±500°/s */
#define MPU6050_GYRO_FSR_1000DPS 2  /**< MPU6050 gyroscope range is ±1000°/s */
#define MPU6050_GYRO_FSR_2000DPS 3  /**< MPU6050 gyroscope range is ±2000°/s */

#define MPU6050_ACCEL_FSR_2G       0  /**< MPU6050 accelerometer range is ±2g */
#define MPU6050_ACCEL_FSR_4G       1  /**< MPU6050 accelerometer range is ±4g */
#define MPU6050_ACCEL_FSR_8G       2  /**< MPU6050 accelerometer range is ±8g */
#define MPU6050_ACCEL_FSR_16G      3  /**< MPU6050 accelerometer range is ±16g */
/** @} */

/**
*@defgroup MPU6050device address
* @{
*/
#define MPU6050_DEV_ADDR_1 0x68 /**< mpu6050device address */
#define MPU6050_DEV_ADDR_2 0x69 /**< mpu6050device address */
/** @} */

/**
* @defgroup MPU6050 register addresses
* @{
*/
#define MPU6050_SMPLRT_DIV   0x19  /**< gyroscope sample rate, typical value: 0x07(125Hz) */
#define MPU6050_CONFIG       0x1A  /**< low-pass filter frequency, typical value: 0x06(5Hz) */
#define MPU6050_GYRO_CONFIG  0x1B  /**< gyroscope self-test and measurement range, typical value: 0x18(self-test disabled, 2000deg/s) */
#define MPU6050_ACCEL_CONFIG 0x1C  /**< accelerometer self-test, measurement range, and high-pass filter frequency, typical value: 0x01(self-test disabled, 2G, 5Hz) */

#define MPU6050_ACCEL_XOUT_H 0x3B  /**< X-axis acceleration high byte */
#define MPU6050_ACCEL_XOUT_L 0x3C  /**< X-axis acceleration low byte */
#define MPU6050_ACCEL_YOUT_H 0x3D  /**< Y-axis acceleration high byte */
#define MPU6050_ACCEL_YOUT_L 0x3E  /**< Y-axis acceleration low byte */
#define MPU6050_ACCEL_ZOUT_H 0x3F  /**< Z-axis acceleration high byte */
#define MPU6050_ACCEL_ZOUT_L 0x40  /**< Z-axis acceleration low byte */

#define MPU6050_TEMP_OUT_H 0x41  /**< sensor temperature high byte */
#define MPU6050_TEMP_OUT_L 0x42  /**< sensor temperature low byte */

#define MPU6050_GYRO_XOUT_H 0x43  /**< X-axis gyroscope high byte */
#define MPU6050_GYRO_XOUT_L 0x44  /**< X-axis gyroscope low byte */
#define MPU6050_GYRO_YOUT_H 0x45  /**< Y-axis gyroscope high byte */
#define MPU6050_GYRO_YOUT_L 0x46  /**< Y-axis gyroscope low byte */
#define MPU6050_GYRO_ZOUT_H 0x47  /**< Z-axis gyroscope high byte */
#define MPU6050_GYRO_ZOUT_L 0x48  /**< Z-axis gyroscope low byte */

#define MPU6050_FIFO_EN_REG 0x23 /**< FIFO enable register */
#define MPU6050_USER_CTRL   0x6A /**< FIFO control register */
#define MPU6050_PWR_MGMT_1 0x6B  /**< power management, typical value: 0x00(normal operation) */
#define MPU6050_WHO_AM_I 0x75    /**< I2C address register(default value0x68, read-only) */
#define MPU6050_INT_EN_REG  0x38 /**< interrupt enable register */

#define MPU6050_INT_PIN_CFG 0x37 /**< interrupt pin configuration register */


/** @} */


typedef struct MPU6050Object  MPU6050ObjectTypeDef;
struct MPU6050Object {
    IMU_ObjectTypeDef base;

    FusionAhrs ahrs;
    FusionEuler euler;
    FusionQuaternion quat;
    FusionOffset offset; /**< Gyroscope bias corrector; automatically adjusts gyro bias after a sustained stationary period */

    FusionMatrix accel_misalignment; /**< Accelerometer axis misalignment */
    FusionMatrix accel_sensitivity; /**< Accelerometer scale factor */
    FusionMatrix accel_offset; /**< Accelerometer bias */

    FusionMatrix gyro_misalignment; /**< Gyroscope axis misalignment */
    FusionMatrix gyro_sensitivity; /**< Gyroscope scale factor */
    FusionMatrix gyro_offset; /**< Gyroscope bias */

    uint8_t dev_addr; /**< device address for this instance */
    bool data_ready; /**< Data ready? Used in external interrupt */
    float gyro_sf; /**< Gyroscope scale factor (raw units per degree)*/
    float accel_sf;  /**< Accelerometer scale factor (raw units per 1g) */
    float accel[3]; /**< Last updated 3-axis acceleration */
    float gyro[3]; /**< Last updated 3-axis angular velocity */
    float temperature; /**< Last updated device temperature */
    int16_t raw[7]; /**< Native accel XYZ, temperature and gyro XYZ register values */
    uint8_t who_am_i;
    uint8_t sample_rate_divider;
    uint8_t dlpf_config;
    uint8_t gyro_config;
    uint8_t accel_config;
    uint8_t initialized;

    /** * @brief Delay x milliseconds * @param ms milliseconds to delay */
    void (*sleep_ms)(uint32_t ms);

    /** * @brief Write data to specified I2C device registers * @param self MPU6050 object pointer * @param reg_addr first register address to write * @param len number of registers to write * @param data pointer to data to write * @retval 0 read successfully * @retval !=0 read failed */
    int (*i2c_write_byte_to_mem)(MPU6050ObjectTypeDef *self, uint8_t reg_addr, uint8_t data);

    /** * @brief Read data from specified I2C device registers * @param self MPU6050 object pointer * @param reg_addr first register address to read * @param len number of registers to read * @param data pointer for result data * @retval 0 read successfully * @retval !=0 read failed */
    int (*i2c_read_from_mem)(MPU6050ObjectTypeDef *self, uint8_t reg_addr, uint32_t len, uint8_t *data);
};



int mpu6050_set_gyro_fsr(MPU6050ObjectTypeDef *self, uint32_t fsr);
int mpu6050_set_accel_fsr(MPU6050ObjectTypeDef *self, uint32_t fsr);
int mpu6050_set_lpf(MPU6050ObjectTypeDef *self, uint32_t lpf);
int mpu6050_set_rate(MPU6050ObjectTypeDef *self, uint32_t rate);
int mpu6050_get_temperature(MPU6050ObjectTypeDef *self, float *temp);
int mpu6050_get_accel(MPU6050ObjectTypeDef *self, float *x, float *y, float *z);
int mpu6050_get_gyro(MPU6050ObjectTypeDef *self, float *gx, float *gy, float *gz);
int mpu6050_get_all(MPU6050ObjectTypeDef *self, float *accel, float *temp, float *gyro);
int mpu6050_get_all_raw(MPU6050ObjectTypeDef *self, int16_t raw[7]);
void mpu6050_object_init(MPU6050ObjectTypeDef *obj, uint8_t dev_addr);

/** @} */
/** @} */

#endif
