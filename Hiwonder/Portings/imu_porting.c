#include "global.h"
#include "lwmem_porting.h"
#include "packet_reports.h"
#include "global_conf.h"
#include "imu.h"
#include "imu_mpu6050.h"
#include "qmi8658.h"
#include "imu_startup_policy.h"
#include "imu_commands.h"
#include "imu_runtime.h"
#include "startup_diagnostics.h"
#include "imu_sample_protocol.h"
#include "imu_mutex_retry.h"
#include "i2c2_bus_recovery.h"
#include "i2c2_bus_recovery_stm32.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

IMU_ObjectTypeDef *imus[1];
static MPU6050ObjectTypeDef *mpu6050;
static Qmi8658 qmi8658;
static uint8_t imu_sensor_type; /* 0 unknown, 1 MPU6050, 2 QMI8658 */
static volatile uint64_t imu_irq_timestamp_us;
static volatile uint32_t imu_irq_count;
static volatile uint8_t imu_irq_active;
static uint32_t imu_sample_sequence;
static uint32_t imu_acquisition_errors;
static uint32_t imu_missed_deadlines;
static uint32_t imu_transport_errors;
static uint32_t imu_acquisition_cycles_max;
static uint32_t imu_init_mutex_contentions;
ImuStartupPolicy imu_startup_policy;

#define IMU_REPORT_STATUS  1u
#define IMU_REPORT_SAMPLE  2u
#define IMU_REPORT_ACK 3u
#define IMU_COMMAND_SUBTYPE 0x10u
#define IMU_I2C_TIMEOUT_MS 20u
#define IMU_MUTEX_TIMEOUT_MS 15u
#define IMU_RECOVERY_CONFIG_BUDGET_MS 350u
#define IMU_RECOVERY_NO_VALID_SAMPLE (-13)
#define IMU_INIT_MUTEX_ATTEMPTS 3u
#define IMU_INIT_MUTEX_RETRY_DELAY_MS 25u
#define IMU_INIT_CODE_MUTEX_CONTENTION 0x12u
#define IMU_INIT_CODE_MUTEX_UNAVAILABLE 0x13u
#define IMU_INIT_CODE_BUS_RECOVERY_FAILED 0x14u
#define IMU_INIT_CODE_BUS_TIMEOUT 0x15u

extern osSemaphoreId_t mpu6050_data_readyHandle;
extern osSemaphoreId_t controller_readyHandle;
extern osThreadId_t imu_taskHandle;
extern void rtos_startup_failure(uint32_t reason);
extern osThreadId_t packet_tx_taskHandle;
extern osThreadId_t packet_rx_taskHandle;
extern osThreadId_t app_taskHandle;
extern osThreadId_t motor_telemetry_taskHandle;
extern osMessageQueueId_t imu_command_queueHandle;
extern osMutexId_t i2c_bus_mutexHandle;
extern void imu_reject_command_without_task(const ImuCommand *command,
                                             uint8_t result);
static uint8_t imu_lifecycle_state = IMU_STATE_DORMANT;
static uint8_t imu_last_init_code;
static uint8_t imu_sensor_initialized;
static uint8_t imu_startup_transport_recovery;
static int8_t imu_recovery_error;
static uint64_t imu_recovery_config_deadline_ms;
static ImuRuntime imu_runtime;
static uint32_t imu_last_hal_error;
static uint32_t imu_last_driver_error;
static const uint8_t imu_probe_addresses[4] = { 0x68u, 0x69u, 0x6Au, 0x6Bu };
static const uint8_t imu_probe_registers[4] = { 0x75u, 0x75u, 0x00u, 0x00u };
static uint8_t imu_probe_values[4] = { 0xFFu, 0xFFu, 0xFFu, 0xFFu };
static uint32_t imu_probe_errors[4];
static uint8_t imu_last_i2c_address = MPU6050_DEV_ADDR_1;
static uint8_t imu_last_i2c_register;
static uint8_t imu_last_i2c_operation;
extern uint64_t motor_monotonic_timestamp_us(void);

static int i2c_write_byte_to_mem(MPU6050ObjectTypeDef *self, uint8_t reg_addr, uint8_t data);
static int i2c_read_from_mem(MPU6050ObjectTypeDef *self, uint8_t reg_addr, uint32_t length, uint8_t *buf);
static void DelayMs(uint32_t ms);
static void write_u32_le(uint8_t *dst, uint32_t value);
static void write_u64_le(uint8_t *dst, uint64_t value);
static void write_u16_le(uint8_t *dst, uint16_t value);
static int qmi_read(void *context, uint8_t reg, uint8_t *data, uint16_t length);
static int qmi_write(void *context, uint8_t reg, uint8_t value);
static void qmi_delay(void *context, uint32_t ms);
static int imu_mutex_try_acquire(void *context, uint32_t timeout_ms);
static void imu_mutex_retry_delay(void *context, uint32_t delay_ms);
static HAL_StatusTypeDef imu_i2c_read(uint8_t address, uint8_t reg,
    uint8_t *data, uint16_t length, uint8_t retry_after_recovery,
    uint32_t *hal_error);
static HAL_StatusTypeDef imu_i2c_write(uint8_t address, uint8_t reg,
    uint8_t value, uint32_t *hal_error);

void imus_init(void)
{
    mpu6050 = LWMEM_CCM_MALLOC(sizeof(MPU6050ObjectTypeDef));
    if(mpu6050 == NULL) {
        imus[0] = NULL;
        return;
    }
    mpu6050_object_init(mpu6050, MPU6050_DEV_ADDR_1);
    mpu6050->i2c_write_byte_to_mem = i2c_write_byte_to_mem;
    mpu6050->i2c_read_from_mem = i2c_read_from_mem;
    mpu6050->sleep_ms = DelayMs;
    imus[0] = (IMU_ObjectTypeDef*)mpu6050;
}

/* Called only from the IMU EXTI handler. Timestamp and sequence are captured
 * at the sensor data-ready edge, before task scheduling or I2C service. */
void imu_data_ready_from_isr(void)
{
    if(!imu_irq_active) return;
    imu_irq_timestamp_us = motor_monotonic_timestamp_us();
    ++imu_irq_count;
    if(mpu6050_data_readyHandle != NULL)
        (void)osSemaphoreRelease(mpu6050_data_readyHandle);
}

#if ENABLE_IMU
static void report_status(void)
{
    const I2c2RecoveryDiagnostics *recovery = i2c2_recovery_diagnostics();
    uint8_t configuration_available = (uint8_t)(
        (imu_sensor_type == 1u && mpu6050 != NULL && mpu6050->initialized) ||
        (imu_sensor_type == 2u && qmi8658.configuration_readback_available));
    uint32_t sample_rate_millihz = configuration_available ?
        (imu_sensor_type == 2u ? 112100u : 100000u) : 0u;
    uint8_t address = imu_sensor_type == 2u ? qmi8658.address :
        (mpu6050 != NULL ? mpu6050->dev_addr : MPU6050_DEV_ADDR_1);
    uint8_t who = imu_sensor_type == 2u ? qmi8658.who_am_i :
        (mpu6050 != NULL ? mpu6050->who_am_i : 0u);
    if(imu_sensor_type == 1u && mpu6050 == NULL) {
        for(uint8_t i = 0u; i < 2u; ++i) {
            if(imu_probe_values[i] == 0x68u && imu_probe_errors[i] == 0u) {
                address = imu_probe_addresses[i];
                who = imu_probe_values[i];
                break;
            }
        }
    }
    uint8_t payload[220] = { IMU_REPORT_STATUS, 10u, imu_last_init_code,
        address, who,
        configuration_available && imu_sensor_type == 1u ? mpu6050->accel_config : 0u,
        configuration_available && imu_sensor_type == 1u ? mpu6050->gyro_config : 0u,
        configuration_available && imu_sensor_type == 1u ? mpu6050->dlpf_config : 0u,
        configuration_available && imu_sensor_type == 1u ? mpu6050->sample_rate_divider : 0u,
        (uint8_t)(sample_rate_millihz / 1000u), 0u };
    write_u32_le(&payload[11], SystemCoreClock);
    write_u32_le(&payload[15], xPortGetFreeHeapSize());
    write_u32_le(&payload[19], xPortGetMinimumEverFreeHeapSize());
    uint16_t watermarks[5] = {
        imu_taskHandle != NULL ? (uint16_t)uxTaskGetStackHighWaterMark(imu_taskHandle) : 0u,
        packet_rx_taskHandle != NULL ? (uint16_t)uxTaskGetStackHighWaterMark(packet_rx_taskHandle) : 0u,
        packet_tx_taskHandle != NULL ? (uint16_t)uxTaskGetStackHighWaterMark(packet_tx_taskHandle) : 0u,
        app_taskHandle != NULL ? (uint16_t)uxTaskGetStackHighWaterMark(app_taskHandle) : 0u,
        motor_telemetry_taskHandle != NULL ? (uint16_t)uxTaskGetStackHighWaterMark(motor_telemetry_taskHandle) : 0u,
    };
    for(uint8_t i = 0u; i < 5u; ++i) write_u16_le(&payload[23u + 2u*i], watermarks[i]);
    payload[33] = imu_lifecycle_state;
    uint64_t now = motor_monotonic_timestamp_us() / 1000u;
    payload[34] = (uint8_t)imu_runtime_operational(&imu_runtime, imu_lifecycle_state, now);
    write_u32_le(&payload[35], imu_sample_sequence);
    write_u32_le(&payload[39], imu_acquisition_errors);
    write_u32_le(&payload[43], imu_missed_deadlines);
    write_u32_le(&payload[47], imu_transport_errors);
    write_u32_le(&payload[51], imu_last_driver_error);
    write_u32_le(&payload[55], imu_last_hal_error);
    payload[59] = configuration_available;
    for(uint8_t i = 0u; i < 4u; ++i) {
        payload[60u + 5u*i] = imu_probe_values[i];
        write_u32_le(&payload[61u + 5u*i], imu_probe_errors[i]);
    }
    payload[80] = imu_last_i2c_address;
    payload[81] = imu_last_i2c_register;
    payload[82] = imu_last_i2c_operation;
    write_u32_le(&payload[83], imu_last_hal_error);
    payload[87] = imu_sensor_type;
    payload[88] = imu_sensor_type == 2u ? qmi8658.revision_id : 0u;
    write_u32_le(&payload[89], sample_rate_millihz);
    payload[93] = configuration_available && imu_sensor_type == 2u ? qmi8658.ctrl1 : 0u;
    payload[94] = configuration_available && imu_sensor_type == 2u ? qmi8658.ctrl2 : 0u;
    payload[95] = configuration_available && imu_sensor_type == 2u ? qmi8658.ctrl3 : 0u;
    payload[96] = configuration_available && imu_sensor_type == 2u ? qmi8658.ctrl5 : 0u;
    payload[97] = configuration_available && imu_sensor_type == 2u ? qmi8658.ctrl7 : 0u;
    payload[98] = imu_sensor_type == 2u ? qmi8658.failure_stage : 0u;
    payload[99] = imu_sensor_type == 2u ? qmi8658.failure_expected : 0u;
    payload[100] = imu_sensor_type == 2u ? qmi8658.failure_mask : 0u;
    payload[101] = imu_sensor_type == 2u ? qmi8658.failure_observed : 0u;
    write_u32_le(&payload[102], imu_sensor_type == 2u ? qmi8658.failure_elapsed_ms : 0u);
    payload[106] = imu_sensor_type == 2u ? qmi8658.ctrl8 : 0u;
    payload[107] = imu_sensor_type == 2u ? qmi8658.cal1_l : 0u;
    payload[108] = imu_sensor_type == 2u ? qmi8658.ctrl9_command : 0u;
    payload[109] = imu_sensor_type == 2u ? qmi8658.completion_register : 0u;
    payload[110] = imu_sensor_type == 2u ? qmi8658.ack_kind : 0u;
    payload[111] = imu_sensor_type == 2u ? qmi8658.cal1_l_readback : 0u;
    write_u32_le(&payload[112], imu_init_mutex_contentions);
    payload[116] = recovery->initial.lines;
    payload[117] = recovery->final.lines;
    payload[118] = recovery->reason;
    payload[119] = recovery->result;
    payload[120] = recovery->pulses;
    payload[121] = recovery->initial.hal_state;
    payload[122] = recovery->initial.hal_mode;
    payload[123] = recovery->final.hal_state;
    payload[124] = recovery->final.hal_mode;
    payload[125] = recovery->initial.addr_flag_cleared;
    payload[126] = recovery->final.addr_flag_cleared;
    write_u16_le(&payload[128], recovery->initial.cr1);
    write_u16_le(&payload[130], recovery->initial.cr2);
    write_u16_le(&payload[132], recovery->initial.sr1);
    write_u16_le(&payload[134], recovery->initial.sr2);
    write_u16_le(&payload[136], recovery->initial.ccr);
    write_u16_le(&payload[138], recovery->initial.trise);
    write_u16_le(&payload[140], recovery->final.cr1);
    write_u16_le(&payload[142], recovery->final.cr2);
    write_u16_le(&payload[144], recovery->final.sr1);
    write_u16_le(&payload[146], recovery->final.sr2);
    write_u16_le(&payload[148], recovery->final.ccr);
    write_u16_le(&payload[150], recovery->final.trise);
    write_u32_le(&payload[152], recovery->initial.hal_error);
    write_u32_le(&payload[156], recovery->final.hal_error);
    write_u32_le(&payload[160], recovery->attempts);
    write_u32_le(&payload[164], recovery->successes);
    write_u32_le(&payload[168], recovery->failures);
    write_u32_le(&payload[172], recovery->elapsed_ms);
    payload[176] = imu_sensor_initialized;
    payload[177] = imu_runtime.last_failure_stage;
    payload[178] = (uint8_t)imu_runtime.last_driver_error;
    payload[179] = (uint8_t)imu_recovery_error;
    write_u32_le(&payload[180], imu_runtime_sample_age(&imu_runtime, now));
    write_u32_le(&payload[184], imu_runtime.consecutive_failures);
    write_u32_le(&payload[188], imu_runtime.attempts);
    write_u32_le(&payload[192], imu_runtime.successes);
    write_u32_le(&payload[196], imu_runtime.discontinuities);
    write_u32_le(&payload[200], imu_runtime.last_failure_hal_error);
    BatteryTimerDiagnostics battery = battery_timer_diagnostics();
    write_u32_le(&payload[204], battery.callbacks);
    write_u32_le(&payload[208], battery.valid_measurements);
    write_u32_le(&payload[212], battery.report_attempts);
    write_u32_le(&payload[216], battery.report_tx_failures);
    if(packet_transmit(&packet_controller, PACKET_FUNC_IMU, payload, sizeof(payload)) != 0)
        ++imu_transport_errors;
}

static void report_ack(const ImuCommand *command, uint8_t result)
{
    uint8_t payload[7] = { IMU_REPORT_ACK, 1u,
        (uint8_t)command->request_id, (uint8_t)(command->request_id >> 8),
        command->operation, result, imu_lifecycle_state };
    if(packet_transmit(&packet_controller, PACKET_FUNC_IMU, payload, sizeof(payload)) != 0)
        ++imu_transport_errors;
}

void imu_reject_command_without_task(const ImuCommand *command, uint8_t result)
{
    /* Packet-context fallback is cached status/TX only; it never touches I2C. */
    report_ack(command, result);
    report_status();
}

void imu_controller_ready(void)
{
    imu_startup_policy_set_core_ready(&imu_startup_policy);
    if(!imu_startup_policy.task_allocated || imu_command_queueHandle == NULL) {
        imu_last_init_code = 2u; report_status();
    }
    if(controller_readyHandle == NULL ||
       osSemaphoreRelease(controller_readyHandle) != osOK)
        rtos_startup_failure(STARTUP_FAULT_RTOS_OBJECT);
}

static void report_sample(uint64_t timestamp_us, const int16_t raw[7],
                          uint32_t acquisition_cycles)
{
    uint8_t payload[IMU_SAMPLE_WIRE_LENGTH];
    const uint32_t diagnostics[6] = {
        imu_acquisition_errors, imu_missed_deadlines, imu_transport_errors,
        acquisition_cycles, imu_acquisition_cycles_max, SystemCoreClock
    };
    size_t length = imu_encode_sample_v3(payload, timestamp_us,
        ++imu_sample_sequence, raw, diagnostics, imu_sensor_type,
        imu_sensor_type == 2u ? qmi8658.revision_id : 0u);
    if(length != IMU_SAMPLE_WIRE_LENGTH ||
       packet_transmit(&packet_controller, PACKET_FUNC_IMU, payload, length) != 0)
        ++imu_transport_errors;
}

static void imu_mask_and_drain_irq(void)
{
    imu_irq_active = 0u;
    HAL_NVIC_DisableIRQ(IMU_ITR_EXTI_IRQn);
    __HAL_GPIO_EXTI_CLEAR_IT(IMU_ITR_Pin);
    NVIC_ClearPendingIRQ(IMU_ITR_EXTI_IRQn);
    while(osSemaphoreAcquire(mpu6050_data_readyHandle, 0u) == osOK) { }
}

static void imu_arm_acquisition(uint32_t *last_irq_count)
{
    imu_mask_and_drain_irq();
    *last_irq_count = imu_irq_count;
    imu_runtime_arm(&imu_runtime, motor_monotonic_timestamp_us() / 1000u);
    imu_irq_active = 1u;
    HAL_NVIC_EnableIRQ(IMU_ITR_EXTI_IRQn);
}

static bool imu_bus_usable(uint8_t result)
{
    return result == I2C2_RECOVERY_RESULT_HEALTHY ||
           result == I2C2_RECOVERY_RESULT_PERIPHERAL_RESET ||
           result == I2C2_RECOVERY_RESULT_BUS_CLEAR;
}

static uint8_t imu_initialize(void)
{
    uint8_t init_code = 0u;
    imu_lifecycle_state = IMU_STATE_INITIALIZING;
    imu_last_driver_error = 0u;
    imu_last_hal_error = 0u;
    imu_sensor_initialized = 0u;
    imu_mask_and_drain_irq();
    uint8_t mutex_result = imu_mutex_acquire_bounded(
        imu_mutex_try_acquire, imu_mutex_retry_delay, i2c_bus_mutexHandle,
        IMU_INIT_MUTEX_ATTEMPTS, IMU_MUTEX_TIMEOUT_MS,
        IMU_INIT_MUTEX_RETRY_DELAY_MS, &imu_init_mutex_contentions);
    if(mutex_result == IMU_MUTEX_RETRY_CONTENDED) {
        init_code = IMU_INIT_CODE_MUTEX_CONTENTION;
    } else if(mutex_result != IMU_MUTEX_RETRY_ACQUIRED) {
        init_code = IMU_INIT_CODE_MUTEX_UNAVAILABLE;
    } else {
        imu_startup_transport_recovery = 1u;
        i2c2_recovery_reset_timeout_budget();
        uint8_t bus_result = i2c2_bus_recover(I2C2_RECOVERY_REASON_STARTUP);
        if(!imu_bus_usable(bus_result)) {
            init_code = IMU_INIT_CODE_BUS_RECOVERY_FAILED;
            imu_last_driver_error = bus_result;
            imu_last_hal_error = i2c2_recovery_diagnostics()->initial.hal_error;
        } else {
            uint8_t probe_timed_out = 0u;
            memset(imu_probe_values, 0xFF, sizeof(imu_probe_values));
            memset(imu_probe_errors, 0, sizeof(imu_probe_errors));
            for(uint8_t i = 0u; i < 4u; ++i) {
                uint8_t value = 0xFFu;
                imu_last_i2c_address = imu_probe_addresses[i];
                imu_last_i2c_register = imu_probe_registers[i];
                imu_last_i2c_operation = 1u;
                uint32_t hal_error = 0u;
                HAL_StatusTypeDef probe_status = imu_i2c_read(
                    imu_probe_addresses[i], imu_probe_registers[i], &value, 1u,
                    1u, &hal_error);
                imu_probe_errors[i] = hal_error;
                imu_probe_values[i] = probe_status == HAL_OK ? value : 0xFFu;
                imu_last_hal_error = hal_error;
                if(i2c2_recovery_is_timeout(probe_status, hal_error,
                                            HAL_TIMEOUT, HAL_I2C_ERROR_TIMEOUT))
                    probe_timed_out = 1u;
                if(probe_timed_out && i2c2_recovery_diagnostics()->reason ==
                   I2C2_RECOVERY_REASON_TIMEOUT &&
                   i2c2_recovery_diagnostics()->result != I2C2_RECOVERY_RESULT_HEALTHY &&
                   i2c2_recovery_diagnostics()->result != I2C2_RECOVERY_RESULT_PERIPHERAL_RESET &&
                   i2c2_recovery_diagnostics()->result != I2C2_RECOVERY_RESULT_BUS_CLEAR)
                    break;
            }
        int mpu_index = imu_identify_mpu6050(imu_probe_values, imu_probe_errors);
        int qmi_index = imu_identify_qmi8658(imu_probe_values, imu_probe_errors);
        int status = -1;
        if(init_code != 0u) {
            /* A physical bus recovery failure is not an unsupported identity. */
        } else if(mpu_index >= 0) {
            imu_sensor_type = 1u;
            if(mpu6050 == NULL) imus_init();
            if(mpu6050 == NULL) { init_code = 1u; status = -1; }
            else {
            mpu6050->dev_addr = imu_probe_addresses[mpu_index];
            status = mpu6050->base.reset((IMU_ObjectTypeDef*)mpu6050);
            imu_last_hal_error = HAL_I2C_GetError(&hi2c2);
            }
        } else if(qmi_index >= 0) {
            imu_sensor_type = 2u;
            qmi8658.address = imu_probe_addresses[qmi_index];
            status = qmi8658_init(&qmi8658, qmi8658.address, (void *)0,
                                  qmi_read, qmi_write, qmi_delay);
            if(status != 0) {
                imu_last_driver_error = (uint32_t)(-status);
                init_code = (uint8_t)(0x20u + (uint8_t)(-status));
            }
        } else {
            imu_sensor_type = 0u;
            imu_last_driver_error = 1u; /* No MPU6050-compatible identity found. */
            init_code = probe_timed_out ? IMU_INIT_CODE_BUS_TIMEOUT : 0x11u;
        }
        if(mpu_index >= 0 && status != 0 && init_code == 0u) {
            imu_last_driver_error = (uint32_t)(-status);
            init_code = (uint8_t)(0x10u + (uint8_t)(-status));
        }
        }
        imu_startup_transport_recovery = 0u;
        (void)osMutexRelease(i2c_bus_mutexHandle);
    }
    imu_startup_policy_record_initialization(&imu_startup_policy, init_code == 0u);
    imu_last_init_code = init_code;
    if(init_code != 0u) { imu_lifecycle_state = IMU_STATE_FAILED; return init_code; }

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    imu_sensor_initialized = 1u;
    imu_lifecycle_state = IMU_STATE_ACQUIRING;
    return 0u;
}

static uint8_t imu_disable(void)
{
    imu_mask_and_drain_irq();
    if(imu_runtime.sample_since_arm) ++imu_runtime.discontinuities;
    imu_runtime.sample_since_arm = false;
    imu_sensor_initialized = 0u;
    if(imu_sensor_type == 2u &&
       osMutexAcquire(i2c_bus_mutexHandle, IMU_MUTEX_TIMEOUT_MS) == osOK) {
        /* QMI low power: stop both engines, disable INT2 output, preserve
         * little-endian auto-increment configuration for status/readback. */
        int result = qmi8658_set_low_power(&qmi8658, NULL, qmi_read, qmi_write, qmi_delay);
        imu_last_hal_error = HAL_I2C_GetError(&hi2c2);
        (void)osMutexRelease(i2c_bus_mutexHandle);
        qmi8658.initialized = 0u;
        if(result != 0) { ++imu_acquisition_errors; imu_lifecycle_state = IMU_STATE_FAILED; return 1u; }
    } else if(imu_sensor_type == 1u && mpu6050 != NULL &&
              osMutexAcquire(i2c_bus_mutexHandle, IMU_MUTEX_TIMEOUT_MS) == osOK) {
        int result = i2c_write_byte_to_mem(mpu6050, MPU6050_PWR_MGMT_1, 0x40u);
        imu_last_hal_error = HAL_I2C_GetError(&hi2c2);
        (void)osMutexRelease(i2c_bus_mutexHandle);
        if(result != 0) { ++imu_acquisition_errors; imu_lifecycle_state = IMU_STATE_FAILED; return 1u; }
    } else if((imu_sensor_type == 1u && mpu6050 != NULL) || imu_sensor_type == 2u) {
        ++imu_acquisition_errors; imu_lifecycle_state = IMU_STATE_FAILED; return 2u;
    }
    imu_lifecycle_state = IMU_STATE_DISABLED;
    return 0u;
}

static void imu_process_command(const ImuCommand *command, uint32_t *last_irq_count)
{
    uint8_t result = 0u;
    if(command->operation == IMU_COMMAND_ENABLE) {
        if(imu_lifecycle_state != IMU_STATE_DEGRADED &&
           !imu_runtime_accept_irq(imu_lifecycle_state)) {
            imu_runtime.attempts_in_episode = 0u;
            result = imu_initialize();
            if(result == 0u) imu_arm_acquisition(last_irq_count);
        }
    } else if(command->operation == IMU_COMMAND_DISABLE) {
        if(imu_lifecycle_state != IMU_STATE_DISABLED && imu_lifecycle_state != IMU_STATE_DORMANT)
            result = imu_disable();
        else if(imu_lifecycle_state == IMU_STATE_DORMANT) imu_lifecycle_state = IMU_STATE_DISABLED;
        imu_lifecycle_state = imu_lifecycle_result(imu_lifecycle_state,
                                                    command->operation, result);
    } else if(command->operation == IMU_COMMAND_GET_STATUS) {
        report_status();
    } else result = 2u;
    report_ack(command, result);
    if(command->operation != IMU_COMMAND_GET_STATUS) report_status();
}

static void imu_enter_backoff(void)
{
    imu_mask_and_drain_irq();
    if(imu_lifecycle_state == IMU_STATE_RECOVERING && imu_recovery_error == 0)
        imu_recovery_error = IMU_RECOVERY_NO_VALID_SAMPLE;
    imu_lifecycle_state = imu_runtime_backoff(&imu_runtime,
                                             motor_monotonic_timestamp_us() / 1000u);
    report_status();
}

static void imu_recover(uint32_t *last_irq_count)
{
    /* The IRQ stays masked during bus recovery and sensor initialization.
     * Re-enable it only for a bounded native-sample verification window. */
    imu_runtime_begin_recovery(&imu_runtime);
    imu_lifecycle_state = IMU_STATE_RECOVERING;
    imu_sensor_initialized = 0u;
    report_status();

    int result = -1;
    imu_recovery_config_deadline_ms = motor_monotonic_timestamp_us() / 1000u +
                                      IMU_RECOVERY_CONFIG_BUDGET_MS;
    if(osMutexAcquire(i2c_bus_mutexHandle, IMU_MUTEX_TIMEOUT_MS) == osOK) {
        uint8_t bus_result = i2c2_bus_recover(I2C2_RECOVERY_REASON_ACQUISITION);
        result = -2;
        if(imu_bus_usable(bus_result)) {
            if(imu_sensor_type == 2u) {
                /* The production init procedure verifies identity, resets the
                 * chip, restores readback-checked settings, performs CTRL9
                 * with the engines stopped and enables SyncSample last. */
                result = qmi8658_init(&qmi8658, qmi8658.address, NULL,
                                      qmi_read, qmi_write, qmi_delay);
            } else {
                result = mpu6050->base.reset((IMU_ObjectTypeDef*)mpu6050);
            }
            if(result != 0) result -= 2; /* -1/-2 reserved for mutex/bus failures. */
        }
        (void)osMutexRelease(i2c_bus_mutexHandle);
    }
    imu_recovery_config_deadline_ms = 0u;
    imu_recovery_error = (int8_t)result;
    if(result != 0) {
        imu_enter_backoff();
        return;
    }
    imu_sensor_initialized = 1u;
    imu_arm_acquisition(last_irq_count);
}

static void imu_acquisition_failure(uint8_t stage, int error, uint32_t hal_error,
                                    bool ambiguous_lock)
{
    ++imu_acquisition_errors;
    bool persistent = imu_runtime_note_failure(&imu_runtime, stage, error,
                                               hal_error, ambiguous_lock);
    if(ambiguous_lock || (persistent && imu_lifecycle_state == IMU_STATE_ACQUIRING))
        imu_enter_backoff();
    else
        osDelay(IMU_FAILED_READ_DELAY_MS);
}

static void imu_read_sample(uint32_t *last_irq_count)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint64_t timestamp_us = imu_irq_timestamp_us;
    uint32_t irq_count = imu_irq_count;
    __set_PRIMASK(primask);
    uint32_t observed = irq_count - *last_irq_count;
    /* If an edge arrived just after taking the semaphore, it may have
     * queued a second notification for the timestamp already snapped. */
    if(observed == 0u) return;
    if(observed > 1u) imu_missed_deadlines += observed - 1u;
    *last_irq_count = irq_count;

    if(osMutexAcquire(i2c_bus_mutexHandle, IMU_MUTEX_TIMEOUT_MS) != osOK) {
        imu_acquisition_failure(IMU_FAULT_MUTEX, 0, 0u, false);
        return;
    }
    uint32_t cycle_start = DWT->CYCCNT;
    int16_t raw[7];
    bool is_qmi = imu_sensor_type == 2u;
    int read_status = is_qmi ? qmi8658_read_raw(&qmi8658, NULL, qmi_read, raw) :
                              mpu6050_get_all_raw(mpu6050, raw);
    uint32_t read_cycles = DWT->CYCCNT - cycle_start;
    if(read_cycles > imu_acquisition_cycles_max)
        imu_acquisition_cycles_max = read_cycles;
    if(read_status == 0 && !is_qmi) {
        for(uint8_t i = 0u; i < 3u; ++i) {
            mpu6050->accel[i] = (float)raw[i] / 16384.0f;
            mpu6050->gyro[i] = (float)raw[i + 4u] / 131.0f;
        }
        mpu6050->temperature = (float)raw[3] / 340.0f + 36.53f;
    }
    (void)osMutexRelease(i2c_bus_mutexHandle);
    if(read_status != 0) {
        uint8_t stage = IMU_FAULT_DRIVER;
        if(is_qmi) {
            switch(read_status) {
                case QMI_READ_STATUS: stage = IMU_FAULT_STATUS_READ; break;
                case QMI_READ_NO_DATA: stage = IMU_FAULT_NO_DATA; break;
                case QMI_READ_LOCK_STATUS: stage = IMU_FAULT_LOCK_READ; break;
                case QMI_READ_LOCK_TIMEOUT: stage = IMU_FAULT_LOCK_TIMEOUT; break;
                case QMI_READ_BURST: stage = IMU_FAULT_BURST; break;
                case QMI_READ_UNEXPECTED_LOCK: stage = IMU_FAULT_UNEXPECTED_LOCK; break;
                default: break;
            }
        }
        imu_acquisition_failure(stage, read_status, imu_last_hal_error,
                                is_qmi && read_status != QMI_READ_NO_DATA);
        return;
    }

    if(motor_monotonic_timestamp_us() - timestamp_us >= IMU_SAMPLE_FRESH_MS * 1000u) {
        imu_acquisition_failure(IMU_FAULT_NO_SAMPLE, 0, 0u, false);
        return;
    }
    bool first_sample = !imu_runtime.sample_since_arm;
    imu_runtime_note_sample(&imu_runtime, timestamp_us / 1000u,
                            imu_lifecycle_state == IMU_STATE_RECOVERING);
    imu_lifecycle_state = IMU_STATE_ACQUIRING;
    report_sample(timestamp_us, raw, read_cycles);
    if(first_sample) report_status();
}

void imu_task_entry(void *argument)
{
    (void)argument;
    uint32_t last_irq_count = 0u;
    if(osSemaphoreAcquire(controller_readyHandle, osWaitForever) != osOK ||
       !imu_startup_policy_may_initialize(&imu_startup_policy)) {
        imu_last_init_code = 3u; imu_lifecycle_state = IMU_STATE_FAILED; report_status();
    }

    for(;;) {
        ImuCommand command;
        uint64_t now = motor_monotonic_timestamp_us() / 1000u;
        if(imu_command_queueHandle == NULL) { osDelay(100u); continue; }
        if(imu_runtime_accept_irq(imu_lifecycle_state)) {
            if(osMessageQueueGet(imu_command_queueHandle, &command, NULL, 0u) == osOK) {
                imu_process_command(&command, &last_irq_count);
            } else if(imu_runtime_sample_overdue(&imu_runtime, now)) {
                if(imu_runtime.last_failure_stage == IMU_FAULT_NONE ||
                   imu_runtime.consecutive_failures == 0u) {
                    (void)imu_runtime_note_failure(&imu_runtime, IMU_FAULT_NO_SAMPLE,
                                                   0, 0u, false);
                }
                imu_enter_backoff();
            } else if(osSemaphoreAcquire(mpu6050_data_readyHandle, 10u) == osOK) {
                imu_read_sample(&last_irq_count);
            }
            continue;
        }

        uint32_t wait = osWaitForever;
        if(imu_lifecycle_state == IMU_STATE_DEGRADED)
            wait = imu_runtime_retry_due(&imu_runtime, imu_lifecycle_state, now) ?
                   0u : (uint32_t)(imu_runtime.retry_ms - now);
        if(osMessageQueueGet(imu_command_queueHandle, &command, NULL, wait) == osOK) {
            imu_process_command(&command, &last_irq_count);
        } else if(imu_runtime_retry_due(&imu_runtime, imu_lifecycle_state,
                                        motor_monotonic_timestamp_us() / 1000u)) {
            imu_recover(&last_irq_count);
        }
    }
}
#endif

static int i2c_write_byte_to_mem(MPU6050ObjectTypeDef *self, uint8_t reg_addr, uint8_t data)
{
    imu_last_i2c_address = self->dev_addr;
    imu_last_i2c_register = reg_addr;
    imu_last_i2c_operation = 2u;
    uint32_t hal_error = 0u;
    HAL_StatusTypeDef status = imu_i2c_write(self->dev_addr, reg_addr, data,
                                              &hal_error);
    imu_last_hal_error = hal_error;
    return status == HAL_OK ? 0 : -1;
}

static int i2c_read_from_mem(MPU6050ObjectTypeDef *self, uint8_t reg_addr, uint32_t length, uint8_t *buf)
{
    if(length == 0u || length > 14u) return -1;
    imu_last_i2c_address = self->dev_addr;
    imu_last_i2c_register = reg_addr;
    imu_last_i2c_operation = 1u;
    uint32_t hal_error = 0u;
    HAL_StatusTypeDef status = imu_i2c_read(self->dev_addr, reg_addr, buf,
        (uint16_t)length, 0u, &hal_error);
    imu_last_hal_error = hal_error;
    return status == HAL_OK ? 0 : -1;
}

static int imu_mutex_try_acquire(void *context, uint32_t timeout_ms)
{
    osStatus_t status = osMutexAcquire((osMutexId_t)context, timeout_ms);
    if(status == osOK) return 0;
    return status == osErrorTimeout ? 1 : -1;
}

static void imu_mutex_retry_delay(void *context, uint32_t delay_ms)
{
    (void)context;
    osDelay(delay_ms);
}

static void DelayMs(uint32_t ms) { osDelay(ms); }
static void write_u32_le(uint8_t *dst, uint32_t value)
{
    for(uint8_t i = 0u; i < 4u; ++i) dst[i] = (uint8_t)(value >> (8u * i));
}
static void write_u64_le(uint8_t *dst, uint64_t value)
{
    for(uint8_t i = 0u; i < 8u; ++i) dst[i] = (uint8_t)(value >> (8u * i));
}
static void write_u16_le(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)value;
    dst[1] = (uint8_t)(value >> 8);
}

static bool imu_recovery_config_expired(void)
{
    return imu_recovery_config_deadline_ms != 0u &&
           motor_monotonic_timestamp_us() / 1000u >= imu_recovery_config_deadline_ms;
}

static HAL_StatusTypeDef imu_i2c_read(uint8_t address, uint8_t reg,
    uint8_t *data, uint16_t length, uint8_t retry_after_recovery,
    uint32_t *hal_error)
{
    if(imu_recovery_config_expired()) {
        if(hal_error != NULL) *hal_error = 0u;
        return HAL_TIMEOUT;
    }
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c2,
        (uint16_t)(address << 1), reg, I2C_MEMADD_SIZE_8BIT,
        data, length, IMU_I2C_TIMEOUT_MS);
    uint32_t observed_error = HAL_I2C_GetError(&hi2c2);
    if(imu_startup_transport_recovery &&
       i2c2_recovery_is_timeout(status, observed_error,
                                HAL_TIMEOUT, HAL_I2C_ERROR_TIMEOUT) &&
       i2c2_recovery_claim_timeout_budget()) {
        uint8_t recovered = i2c2_bus_recover(I2C2_RECOVERY_REASON_TIMEOUT);
        if(retry_after_recovery &&
           (recovered == I2C2_RECOVERY_RESULT_HEALTHY ||
            recovered == I2C2_RECOVERY_RESULT_PERIPHERAL_RESET ||
            recovered == I2C2_RECOVERY_RESULT_BUS_CLEAR)) {
            status = HAL_I2C_Mem_Read(&hi2c2, (uint16_t)(address << 1), reg,
                I2C_MEMADD_SIZE_8BIT, data, length, IMU_I2C_TIMEOUT_MS);
            observed_error = HAL_I2C_GetError(&hi2c2);
        }
    }
    if(hal_error != 0) *hal_error = observed_error;
    return status;
}

static HAL_StatusTypeDef imu_i2c_write(uint8_t address, uint8_t reg,
    uint8_t value, uint32_t *hal_error)
{
    if(imu_recovery_config_expired()) {
        if(hal_error != NULL) *hal_error = 0u;
        return HAL_TIMEOUT;
    }
    HAL_StatusTypeDef status = HAL_I2C_Mem_Write(&hi2c2,
        (uint16_t)(address << 1), reg, I2C_MEMADD_SIZE_8BIT,
        &value, 1u, IMU_I2C_TIMEOUT_MS);
    uint32_t observed_error = HAL_I2C_GetError(&hi2c2);
    if(imu_startup_transport_recovery &&
       i2c2_recovery_is_timeout(status, observed_error,
                                HAL_TIMEOUT, HAL_I2C_ERROR_TIMEOUT) &&
       i2c2_recovery_claim_timeout_budget())
        (void)i2c2_bus_recover(I2C2_RECOVERY_REASON_TIMEOUT);
    if(hal_error != 0) *hal_error = observed_error;
    return status;
}

static int qmi_read(void *context, uint8_t reg, uint8_t *data, uint16_t length)
{
    (void)context;
    if(length == 0u || length > 32u) return -1;
    imu_last_i2c_address = qmi8658.address;
    imu_last_i2c_register = reg;
    imu_last_i2c_operation = 1u;
    HAL_StatusTypeDef status = imu_i2c_read(qmi8658.address, reg, data,
        length, 0u, &imu_last_hal_error);
    return status == HAL_OK ? 0 : -1;
}

static int qmi_write(void *context, uint8_t reg, uint8_t value)
{
    (void)context;
    imu_last_i2c_address = qmi8658.address;
    imu_last_i2c_register = reg;
    imu_last_i2c_operation = 2u;
    HAL_StatusTypeDef status = imu_i2c_write(qmi8658.address, reg, value,
                                              &imu_last_hal_error);
    return status == HAL_OK ? 0 : -1;
}

static void qmi_delay(void *context, uint32_t ms)
{
    (void)context;
    osDelay(ms);
}
