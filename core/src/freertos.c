/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2023 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "imu_commands.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "startup_diagnostics.h"
#include "discrete_leds.h"
#include "imu_startup_policy.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "lvgl.h"
#ifdef UART1_TX_POLL_PROBE
#include "checksum.h"
#include "usart.h"
#endif
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
typedef StaticQueue_t osStaticMessageQDef_t;
typedef StaticTimer_t osStaticTimerDef_t;
typedef StaticSemaphore_t osStaticSemaphoreDef_t;
typedef StaticEventGroup_t osStaticEventGroupDef_t;
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
volatile uint32_t rtos_malloc_failure_count;
/* USER CODE BEGIN Variables */

#ifdef SCHEDULER_BLINK_PROBE
volatile uint32_t scheduler_probe_app_ready;
volatile uint32_t scheduler_probe_button_scans;
static StaticTask_t scheduler_probe_control;
static StackType_t scheduler_probe_stack[256];
static const osThreadAttr_t scheduler_probe_attributes = {
  .name = "scheduler_probe",
  .cb_mem = &scheduler_probe_control,
  .cb_size = sizeof(scheduler_probe_control),
  .stack_mem = scheduler_probe_stack,
  .stack_size = sizeof(scheduler_probe_stack),
  .priority = osPriorityHigh,
};

static void scheduler_probe_entry(void *argument)
{
  /* Independent of app initialization and the software timer service. */
  uint32_t last_scans = 0;
#ifdef UART1_TX_POLL_PROBE
  uint32_t last_uart_tx = 0;
  uint8_t tx_probe[] = {0xAA, 0x55, 0x0B, 0x03, 0x54, 0x58, 0x21, 0x00};
#endif

  for (;;) {
#ifdef UART1_TX_POLL_PROBE
    if ((uint32_t)(HAL_GetTick() - last_uart_tx) >= 3000U) {
      tx_probe[7] = (uint8_t)checksum_crc8(&tx_probe[2], 5);
      (void)HAL_UART_Transmit(&huart1, tx_probe, sizeof(tx_probe), 100U);
      last_uart_tx = HAL_GetTick();
    }
#endif
    uint32_t scans = scheduler_probe_button_scans;
    uint32_t delay = (scheduler_probe_app_ready && scans != last_scans) ? 500U : 100U;
    last_scans = scans;
    discrete_leds_force_mask(DISCRETE_LED2_MASK);
    osDelay(delay);
    discrete_leds_force_mask(0u);
    osDelay(delay);
  }
}
#endif

static StaticSemaphore_t controller_ready_control;
static StaticTask_t imu_task_control;
static StackType_t imu_task_stack[256];
static const osSemaphoreAttr_t controller_ready_attributes = {
  .name = "controller_ready",
  .cb_mem = &controller_ready_control,
  .cb_size = sizeof(controller_ready_control),
};

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* Blocking IMU peripheral calls must yield CPU priority to the timer service,
 * including the battery voltage and undervoltage callback. */
_Static_assert(configTIMER_TASK_PRIORITY > osPriorityIdle,
               "The timer service must preempt the IMU task");
/* Definitions for imu_task */
osThreadId_t imu_taskHandle;
extern ImuStartupPolicy imu_startup_policy;
const osThreadAttr_t imu_task_attributes = {
  .name = "imu_task",
  .cb_mem = &imu_task_control,
  .cb_size = sizeof(imu_task_control),
  .stack_mem = imu_task_stack,
  .stack_size = sizeof(imu_task_stack),
  .priority = (osPriority_t) osPriorityIdle,
};
/* Definitions for packet_tx_task */
osThreadId_t packet_tx_taskHandle;
const osThreadAttr_t packet_tx_task_attributes = {
  .name = "packet_tx_task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for packet_rx_task */
osThreadId_t packet_rx_taskHandle;
const osThreadAttr_t packet_rx_task_attributes = {
  .name = "packet_rx_task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for sbus_rx_task */
osThreadId_t sbus_rx_taskHandle;
const osThreadAttr_t sbus_rx_task_attributes = {
  .name = "sbus_rx_task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for gui_task */
osThreadId_t gui_taskHandle;
const osThreadAttr_t gui_task_attributes = {
  .name = "gui_task",
  .stack_size = 1500 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for app_task */
osThreadId_t app_taskHandle;
const osThreadAttr_t app_task_attributes = {
  .name = "app_task",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for bluetooth_task */
osThreadId_t bluetooth_taskHandle;
const osThreadAttr_t bluetooth_task_attributes = {
  .name = "bluetooth_task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for oled_task */
osThreadId_t oled_taskHandle;
const osThreadAttr_t oled_task_attributes = {
  .name = "oled_task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* Definitions for packet_tx_queue */
osMessageQueueId_t packet_tx_queueHandle;
uint8_t packet_tx_queueBuffer[ 64 * sizeof( void* ) ];
osStaticMessageQDef_t packet_tx_queueControlBlock;
const osMessageQueueAttr_t packet_tx_queue_attributes = {
  .name = "packet_tx_queue",
  .cb_mem = &packet_tx_queueControlBlock,
  .cb_size = sizeof(packet_tx_queueControlBlock),
  .mq_mem = &packet_tx_queueBuffer,
  .mq_size = sizeof(packet_tx_queueBuffer)
};
/* Definitions for lvgl_event_queue */
osMessageQueueId_t lvgl_event_queueHandle;
const osMessageQueueAttr_t lvgl_event_queue_attributes = {
  .name = "lvgl_event_queue"
};
/* Definitions for moving_ctrl_queue */
osMessageQueueId_t moving_ctrl_queueHandle;
uint8_t moving_ctrl_queueBuffer[ 32 * sizeof( char ) ];
osStaticMessageQDef_t moving_ctrl_queueControlBlock;
const osMessageQueueAttr_t moving_ctrl_queue_attributes = {
  .name = "moving_ctrl_queue",
  .cb_mem = &moving_ctrl_queueControlBlock,
  .cb_size = sizeof(moving_ctrl_queueControlBlock),
  .mq_mem = &moving_ctrl_queueBuffer,
  .mq_size = sizeof(moving_ctrl_queueBuffer)
};
/* Definitions for bluetooth_tx_queue */
osMessageQueueId_t bluetooth_tx_queueHandle;
const osMessageQueueAttr_t bluetooth_tx_queue_attributes = {
  .name = "bluetooth_tx_queue"
};
/* Definitions for button_timer */
osTimerId_t button_timerHandle;
osStaticTimerDef_t button_timerControlBlock;
const osTimerAttr_t button_timer_attributes = {
  .name = "button_timer",
  .cb_mem = &button_timerControlBlock,
  .cb_size = sizeof(button_timerControlBlock),
};
/* Definitions for lvgl_timer */
osTimerId_t lvgl_timerHandle;
osStaticTimerDef_t lvgl_timerControlBlock;
const osTimerAttr_t lvgl_timer_attributes = {
  .name = "lvgl_timer",
  .cb_mem = &lvgl_timerControlBlock,
  .cb_size = sizeof(lvgl_timerControlBlock),
};
/* Definitions for buzzer_timer */
osTimerId_t buzzer_timerHandle;
osStaticTimerDef_t buzzer_timerControlBlock;
const osTimerAttr_t buzzer_timer_attributes = {
  .name = "buzzer_timer",
  .cb_mem = &buzzer_timerControlBlock,
  .cb_size = sizeof(buzzer_timerControlBlock),
};
/* Definitions for battery_check_timer */
osTimerId_t battery_check_timerHandle;
osStaticTimerDef_t battery_check_timerControlBlock;
const osTimerAttr_t battery_check_timer_attributes = {
  .name = "battery_check_timer",
  .cb_mem = &battery_check_timerControlBlock,
  .cb_size = sizeof(battery_check_timerControlBlock),
};
/* Shared I2C2 bus mutex */
osMutexId_t i2c_bus_mutexHandle;
const osMutexAttr_t i2c_bus_mutex_attributes = {
  .name = "i2c_bus_mutex"
};
/* Definitions for packet_tx_idle */
osSemaphoreId_t packet_tx_idleHandle;
osStaticSemaphoreDef_t packet_tx_ControlBlock;
const osSemaphoreAttr_t packet_tx_idle_attributes = {
  .name = "packet_tx_idle",
  .cb_mem = &packet_tx_ControlBlock,
  .cb_size = sizeof(packet_tx_ControlBlock),
};
/* Definitions for packet_rx_not_empty */
osSemaphoreId_t packet_rx_not_emptyHandle;
osStaticSemaphoreDef_t packet_rx_not_emptyControlBlock;
const osSemaphoreAttr_t packet_rx_not_empty_attributes = {
  .name = "packet_rx_not_empty",
  .cb_mem = &packet_rx_not_emptyControlBlock,
  .cb_size = sizeof(packet_rx_not_emptyControlBlock),
};
/* Definitions for mpu6050_data_ready */
osSemaphoreId_t mpu6050_data_readyHandle;
osStaticSemaphoreDef_t mpu6050_data_readyControlBlock;
const osSemaphoreAttr_t mpu6050_data_ready_attributes = {
  .name = "mpu6050_data_ready",
  .cb_mem = &mpu6050_data_readyControlBlock,
  .cb_size = sizeof(mpu6050_data_readyControlBlock),
};
osSemaphoreId_t controller_readyHandle;
/* Definitions for sbus_data_ready_01_ */
osSemaphoreId_t sbus_data_ready_01_Handle;
osStaticSemaphoreDef_t sbus_data_ready_01_ControlBlock;
const osSemaphoreAttr_t sbus_data_ready_01__attributes = {
  .name = "sbus_data_ready_01_",
  .cb_mem = &sbus_data_ready_01_ControlBlock,
  .cb_size = sizeof(sbus_data_ready_01_ControlBlock),
};
osMessageQueueId_t imu_command_queueHandle;
/* Definitions for spi_tx_finished */
osSemaphoreId_t spi_tx_finishedHandle;
osStaticSemaphoreDef_t spi_tx_finishedControlBlock;
const osSemaphoreAttr_t spi_tx_finished_attributes = {
  .name = "spi_tx_finished",
  .cb_mem = &spi_tx_finishedControlBlock,
  .cb_size = sizeof(spi_tx_finishedControlBlock),
};
/* Definitions for bluetooth_tx_idle */
osSemaphoreId_t bluetooth_tx_idleHandle;
osStaticSemaphoreDef_t bluetooth_tx_idleControlBlock;
const osSemaphoreAttr_t bluetooth_tx_idle_attributes = {
  .name = "bluetooth_tx_idle",
  .cb_mem = &bluetooth_tx_idleControlBlock,
  .cb_size = sizeof(bluetooth_tx_idleControlBlock),
};
/* Definitions for serial_servo_rx_complete */
osSemaphoreId_t serial_servo_rx_completeHandle;
const osSemaphoreAttr_t serial_servo_rx_complete_attributes = {
  .name = "serial_servo_rx_complete"
};
/* Definitions for sbus_data_ready_event_ */
osEventFlagsId_t sbus_data_ready_event_Handle;
osStaticEventGroupDef_t sbus_data_ready_event_ControlBlock;
const osEventFlagsAttr_t sbus_data_ready_event__attributes = {
  .name = "sbus_data_ready_event_",
  .cb_mem = &sbus_data_ready_event_ControlBlock,
  .cb_size = sizeof(sbus_data_ready_event_ControlBlock),
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void imu_task_entry(void *argument);
void packet_tx_task_entry(void *argument);
void packet_rx_task_entry(void *argument);
void sbus_rx_task_entry(void *argument);
void gui_task_entry(void *argument);
void app_task_entry(void *argument);
void bluetooth_task_entry(void *argument);
void oled_task_entry(void *argument);
void button_timer_callback(void *argument);
void lvgl_timer_callback(void *argument);
void buzzer_timer_callback(void *argument);
void battery_check_timer_callback(void *argument);

extern void MX_USB_HOST_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void vApplicationIdleHook(void);
void vApplicationTickHook(void);

/* USER CODE BEGIN 2 */
void vApplicationIdleHook( void )
{
    /* vApplicationIdleHook() will only be called if configUSE_IDLE_HOOK is set
    to 1 in FreeRTOSConfig.h. It will be called on each iteration of the idle
    task. It is essential that code added to this hook function never attempts
    to block in any way (for example, call xQueueReceive() with a block time
    specified, or call vTaskDelay()). If the application makes use of the
    vTaskDelete() API function (as this demo application does) then it is also
    important that vApplicationIdleHook() is permitted to return to its calling
    function, because it is the responsibility of the idle task to clean up
    memory allocated by the kernel to any task that has since been deleted. */
}
/* USER CODE END 2 */

/* USER CODE BEGIN 3 */
void vApplicationTickHook( void )
{
    /* This function will be called by each tick interrupt if
    configUSE_TICK_HOOK is set to 1 in FreeRTOSConfig.h. User code can be
    added here, but the tick hook is called from an interrupt context, so
    code must not attempt to block, and only the interrupt safe FreeRTOS API
    functions can be used (those that end in FromISR()). */
    lv_tick_inc(1);
}
/* USER CODE END 3 */

#ifdef STARTUP_DIAGNOSTICS
void rtos_startup_failure(uint32_t reason)
    __attribute__((noreturn));
void rtos_startup_failure(uint32_t reason)
{
    startup_diag_fault(reason);
}
#else
void rtos_startup_failure(uint32_t reason)
    __attribute__((noreturn));
void rtos_startup_failure(uint32_t reason)
{
    (void)reason;
    /* Keep interrupts enabled so motor watchdog and safety deadlines continue. */
    for(;;) { __WFI(); }
}
#endif

void vApplicationMallocFailedHook(void)
{
    ++rtos_malloc_failure_count;
    startup_diag_note(STARTUP_FAULT_MALLOC);
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *task_name)
{
    (void)task;
    (void)task_name;
    rtos_startup_failure(STARTUP_FAULT_STACK_OVERFLOW);
}

void rtos_require_object(const void *object)
{
    if(object == NULL) rtos_startup_failure(STARTUP_FAULT_RTOS_OBJECT);
}

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */
  /* Create the mutex(es) */
  /* Shared I2C2 mutex remains available when optional OLED support is off. */
  i2c_bus_mutexHandle = osMutexNew(&i2c_bus_mutex_attributes);
  rtos_require_object(i2c_bus_mutexHandle);

  /* USER CODE BEGIN RTOS_MUTEX */
    /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* Create the semaphores(s) */
  /* creation of packet_tx_idle */
  packet_tx_idleHandle = osSemaphoreNew(1, 1, &packet_tx_idle_attributes);
  rtos_require_object(packet_tx_idleHandle);

  /* creation of packet_rx_not_empty */
  packet_rx_not_emptyHandle = osSemaphoreNew(1, 1, &packet_rx_not_empty_attributes);
  rtos_require_object(packet_rx_not_emptyHandle);

  /* creation of mpu6050_data_ready */
  mpu6050_data_readyHandle = osSemaphoreNew(1, 0, &mpu6050_data_ready_attributes);

  /* creation of sbus_data_ready_01_ */
  sbus_data_ready_01_Handle = osSemaphoreNew(1, 1, &sbus_data_ready_01__attributes);
  rtos_require_object(sbus_data_ready_01_Handle);

  /* creation of spi_tx_finished */
  spi_tx_finishedHandle = osSemaphoreNew(1, 1, &spi_tx_finished_attributes);
  rtos_require_object(spi_tx_finishedHandle);

  /* creation of bluetooth_tx_idle */
  bluetooth_tx_idleHandle = osSemaphoreNew(1, 1, &bluetooth_tx_idle_attributes);
  rtos_require_object(bluetooth_tx_idleHandle);

  /* creation of serial_servo_rx_complete */
  serial_servo_rx_completeHandle = osSemaphoreNew(1, 1, &serial_servo_rx_complete_attributes);
  rtos_require_object(serial_servo_rx_completeHandle);

  controller_readyHandle = osSemaphoreNew(1, 0, &controller_ready_attributes);
  rtos_require_object(controller_readyHandle);

  /* USER CODE BEGIN RTOS_SEMAPHORES */
    /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* Create the timer(s) */
  /* creation of button_timer */
  button_timerHandle = osTimerNew(button_timer_callback, osTimerPeriodic, NULL, &button_timer_attributes);
  rtos_require_object(button_timerHandle);

  /* creation of lvgl_timer */
  lvgl_timerHandle = osTimerNew(lvgl_timer_callback, osTimerPeriodic, NULL, &lvgl_timer_attributes);
  rtos_require_object(lvgl_timerHandle);

  /* creation of buzzer_timer */
  buzzer_timerHandle = osTimerNew(buzzer_timer_callback, osTimerPeriodic, NULL, &buzzer_timer_attributes);
  rtos_require_object(buzzer_timerHandle);

  /* creation of battery_check_timer */
  battery_check_timerHandle = osTimerNew(battery_check_timer_callback, osTimerPeriodic, NULL, &battery_check_timer_attributes);
  rtos_require_object(battery_check_timerHandle);

  /* USER CODE BEGIN RTOS_TIMERS */
    /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of packet_tx_queue */
  packet_tx_queueHandle = osMessageQueueNew (64, sizeof(void*), &packet_tx_queue_attributes);
  rtos_require_object(packet_tx_queueHandle);

  static osStaticMessageQDef_t imu_command_queue_control;
  static uint32_t imu_command_queue_storage[
    (4u * sizeof(ImuCommand) + sizeof(uint32_t) - 1u) / sizeof(uint32_t)];
  static const osMessageQueueAttr_t imu_command_queue_attributes = {
    .name = "imu_commands",
    .cb_mem = &imu_command_queue_control,
    .cb_size = sizeof(imu_command_queue_control),
    .mq_mem = imu_command_queue_storage,
    .mq_size = sizeof(imu_command_queue_storage),
  };
  imu_command_queueHandle = osMessageQueueNew(4, sizeof(ImuCommand), &imu_command_queue_attributes);

  /* creation of lvgl_event_queue */
  lvgl_event_queueHandle = osMessageQueueNew (16, 32, &lvgl_event_queue_attributes);
  rtos_require_object(lvgl_event_queueHandle);

  /* creation of moving_ctrl_queue */
  moving_ctrl_queueHandle = osMessageQueueNew (32, sizeof(char), &moving_ctrl_queue_attributes);
  rtos_require_object(moving_ctrl_queueHandle);

  /* creation of bluetooth_tx_queue */
  bluetooth_tx_queueHandle = osMessageQueueNew (8, 8, &bluetooth_tx_queue_attributes);
  rtos_require_object(bluetooth_tx_queueHandle);

  /* This is core synchronization: create and validate before any task. */
  sbus_data_ready_event_Handle = osEventFlagsNew(&sbus_data_ready_event__attributes);
  rtos_require_object(sbus_data_ready_event_Handle);

  /* USER CODE BEGIN RTOS_QUEUES */
    /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);
  rtos_require_object(defaultTaskHandle);

  /* creation of packet_tx_task */
  packet_tx_taskHandle = osThreadNew(packet_tx_task_entry, NULL, &packet_tx_task_attributes);
  rtos_require_object(packet_tx_taskHandle);

  /* creation of packet_rx_task */
  packet_rx_taskHandle = osThreadNew(packet_rx_task_entry, NULL, &packet_rx_task_attributes);
  rtos_require_object(packet_rx_taskHandle);

  /* creation of sbus_rx_task */
  sbus_rx_taskHandle = osThreadNew(sbus_rx_task_entry, NULL, &sbus_rx_task_attributes);
  rtos_require_object(sbus_rx_taskHandle);

  /* creation of gui_task */
  gui_taskHandle = osThreadNew(gui_task_entry, NULL, &gui_task_attributes);
  rtos_require_object(gui_taskHandle);

  /* creation of app_task */
  app_taskHandle = osThreadNew(app_task_entry, NULL, &app_task_attributes);
  rtos_require_object(app_taskHandle);

  /* creation of bluetooth_task */
  bluetooth_taskHandle = osThreadNew(bluetooth_task_entry, NULL, &bluetooth_task_attributes);
  rtos_require_object(bluetooth_taskHandle);

#if ENABLE_OLED
  /* OLED support remains available on controller variants with the display. */
  oled_taskHandle = osThreadNew(oled_task_entry, NULL, &oled_task_attributes);
  rtos_require_object(oled_taskHandle);
#endif

  /* Optional IMU task is static and created only after all core task stacks. */
  imu_startup_policy_init(&imu_startup_policy);
  if(mpu6050_data_readyHandle != NULL) {
    imu_taskHandle = osThreadNew(imu_task_entry, NULL, &imu_task_attributes);
  }
  imu_startup_policy_set_task_allocated(&imu_startup_policy,
      mpu6050_data_readyHandle != NULL && imu_taskHandle != NULL);

  /* USER CODE BEGIN RTOS_THREADS */
#ifdef SCHEDULER_BLINK_PROBE
    osThreadId_t probe = osThreadNew(scheduler_probe_entry, NULL,
                                   &scheduler_probe_attributes);
    rtos_require_object(probe);
#endif
    /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
    /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

#ifdef STARTUP_DIAGNOSTICS
  startup_diag_mark(STARTUP_STAGE_RTOS_OBJECTS);
#endif

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* init code for USB_HOST */
  MX_USB_HOST_Init();
  /* USER CODE BEGIN StartDefaultTask */
    /* Infinite loop */
    for(;;) {
        osDelay(1);
    }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_imu_task_entry */
/**
* @brief Function implementing the imu_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_imu_task_entry */
__weak void imu_task_entry(void *argument)
{
  /* USER CODE BEGIN imu_task_entry */
    /* Infinite loop */
    for(;;) {
        osDelay(1);
    }
  /* USER CODE END imu_task_entry */
}

/* USER CODE BEGIN Header_packet_tx_task_entry */
/**
* @brief Function implementing the packet_tx_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_packet_tx_task_entry */
__weak void packet_tx_task_entry(void *argument)
{
  /* USER CODE BEGIN packet_tx_task_entry */
    /* Infinite loop */
    for(;;) {
        osDelay(1);
    }
  /* USER CODE END packet_tx_task_entry */
}

/* USER CODE BEGIN Header_packet_rx_task_entry */
/**
* @brief Function implementing the packet_rx_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_packet_rx_task_entry */
__weak void packet_rx_task_entry(void *argument)
{
  /* USER CODE BEGIN packet_rx_task_entry */
    /* Infinite loop */
    for(;;) {
        osDelay(1);
    }
  /* USER CODE END packet_rx_task_entry */
}

/* USER CODE BEGIN Header_sbus_rx_task_entry */
/**
* @brief Function implementing the sbus_rx_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_sbus_rx_task_entry */
__weak void sbus_rx_task_entry(void *argument)
{
  /* USER CODE BEGIN sbus_rx_task_entry */
    /* Infinite loop */
    for(;;) {
        osDelay(1);
    }
  /* USER CODE END sbus_rx_task_entry */
}

/* USER CODE BEGIN Header_gui_task_entry */
/**
* @brief Function implementing the gui_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_gui_task_entry */
__weak void gui_task_entry(void *argument)
{
  /* USER CODE BEGIN gui_task_entry */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END gui_task_entry */
}

/* USER CODE BEGIN Header_app_task_entry */
/**
* @brief Function implementing the app_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_app_task_entry */
__weak void app_task_entry(void *argument)
{
  /* USER CODE BEGIN app_task_entry */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END app_task_entry */
}

/* USER CODE BEGIN Header_bluetooth_task_entry */
/**
* @brief Function implementing the bluetooth_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_bluetooth_task_entry */
__weak void bluetooth_task_entry(void *argument)
{
  /* USER CODE BEGIN bluetooth_task_entry */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END bluetooth_task_entry */
}

/* USER CODE BEGIN Header_oled_task_entry */
/**
* @brief Function implementing the oled_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_oled_task_entry */
__weak void oled_task_entry(void *argument)
{
  /* USER CODE BEGIN oled_task_entry */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END oled_task_entry */
}

/* button_timer_callback function */
__weak void button_timer_callback(void *argument)
{
  /* USER CODE BEGIN button_timer_callback */

  /* USER CODE END button_timer_callback */
}

/* lvgl_timer_callback function */
__weak void lvgl_timer_callback(void *argument)
{
  /* USER CODE BEGIN lvgl_timer_callback */

  /* USER CODE END lvgl_timer_callback */
}

/* buzzer_timer_callback function */
__weak void buzzer_timer_callback(void *argument)
{
  /* USER CODE BEGIN buzzer_timer_callback */

  /* USER CODE END buzzer_timer_callback */
}

/* battery_check_timer_callback function */
__weak void battery_check_timer_callback(void *argument)
{
  /* USER CODE BEGIN battery_check_timer_callback */

  /* USER CODE END battery_check_timer_callback */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

