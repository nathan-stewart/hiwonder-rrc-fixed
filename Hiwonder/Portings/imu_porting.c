#include "global.h"
#include "lwmem_porting.h"
#include "packet_reports.h"
#include "global_conf.h"
#include "imu.h"
#include "imu_mpu6050.h"

IMU_ObjectTypeDef *imus[1];
int imu_report_interval = 1;

static int i2c_write_byte_to_mem(MPU6050ObjectTypeDef *self, uint8_t reg_addr, uint8_t data);
static int i2c_read_from_mem(MPU6050ObjectTypeDef *self, uint8_t reg_addr, uint32_t length, uint8_t *buf);
static void DelayMs(uint32_t ms);

void imus_init(void)
{
    MPU6050ObjectTypeDef *mpu6050 = LWMEM_CCM_MALLOC(sizeof(MPU6050ObjectTypeDef));
    mpu6050_object_init(mpu6050, MPU6050_DEV_ADDR_1);
    mpu6050->i2c_write_byte_to_mem = i2c_write_byte_to_mem;
    mpu6050->i2c_read_from_mem = i2c_read_from_mem;
    mpu6050->sleep_ms = DelayMs;
    imus[0] = (IMU_ObjectTypeDef*)mpu6050;
}

#if ENABLE_IMU
/** * @brief IMU task entry function * */

void imu_task_entry(void *argument)
{
    extern osSemaphoreId_t mpu6050_data_readyHandle;
	extern osMutexId_t oled_mutexHandle;

    /*
     * The MPU6050 is not reset by the STM32 NRST pin. After a warm MCU reset it
     * can continue asserting data-ready while the RTOS is still being created.
     * Keep the NVIC line masked until both the semaphore and sensor setup are
     * valid, then discard any stale pending edge and start cleanly.
     */
    HAL_NVIC_DisableIRQ(IMU_ITR_EXTI_IRQn);
    __HAL_GPIO_EXTI_CLEAR_IT(IMU_ITR_Pin);
    osSemaphoreAcquire(mpu6050_data_readyHandle, 0);

    imus_init();
    imus[0]->reset(imus[0]);

    __HAL_GPIO_EXTI_CLEAR_IT(IMU_ITR_Pin);
    NVIC_ClearPendingIRQ(IMU_ITR_EXTI_IRQn);
    HAL_NVIC_EnableIRQ(IMU_ITR_EXTI_IRQn);

    PacketReportIMU_Raw_TypeDef report;
    for(;;) {
        osSemaphoreAcquire(mpu6050_data_readyHandle, osWaitForever);
		osMutexAcquire(oled_mutexHandle, osWaitForever);
        imus[0]->update(imus[0]);
		osMutexRelease(oled_mutexHandle);
		imus[0]->get_accel(imus[0], report.array.accel_array);
		imus[0]->get_gyro(imus[0], report.array.gyro_array);
        packet_transmit(&packet_controller, PACKET_FUNC_IMU, &report, sizeof(PacketReportIMU_Raw_TypeDef));
    }
}

#endif


static int i2c_write_byte_to_mem(MPU6050ObjectTypeDef *self, uint8_t reg_addr, uint8_t data)
{
    return HAL_I2C_Mem_Write(&hi2c2, self->dev_addr << 1, reg_addr, I2C_MEMADD_SIZE_8BIT, &data, 1, 0xFF);
}

static int i2c_read_from_mem(MPU6050ObjectTypeDef *self, uint8_t reg_addr, uint32_t length, uint8_t *buf)
{
// return HAL_I2C_Mem_Read(&hi2c2, self->dev_addr << 1, reg_addr, I2C_MEMADD_SIZE_8BIT, buf, length, 0xFF);
    return HAL_I2C_Mem_Read_DMA(&hi2c2, self->dev_addr << 1, reg_addr, I2C_MEMADD_SIZE_8BIT, buf, length);
}

static void DelayMs(uint32_t ms)
{
    osDelay(ms);
}

