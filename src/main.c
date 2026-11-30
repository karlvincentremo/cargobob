#include <stdint.h>

#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

#ifdef CARGOBOB_SPARK1_HW11_SENSORS
#include "aht21_probe.h"
#include "sensor_probe.h"
#endif

typedef enum {
    SENSORS_UNCONFIGURED
} SensorStatus;

typedef struct {
    uint32_t sequence;
    uint32_t uptime_ms;
    SensorStatus status;
} AcquisitionStatus;

static QueueHandle_t latest_status;

// Inspect these in the debugger until the board's diagnostic UART is verified.
volatile AcquisitionStatus cargobob_last_status;
volatile uint32_t cargobob_control_cycles;
volatile uint32_t cargobob_boot_error;

static void acquire(void *argument)
{
    (void)argument;
    TickType_t wake = xTaskGetTickCount();
    AcquisitionStatus status = { .status = SENSORS_UNCONFIGURED };

    for (;;) {
        ++status.sequence;
        status.uptime_ms = HAL_GetTick();
        xQueueOverwrite(latest_status, &status);
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(2000));
    }
}

static void control(void *argument)
{
    (void)argument;
    TickType_t wake = xTaskGetTickCount();

    for (;;) {
        // Button and output GPIO initialization awaits the verified pin map.
        ++cargobob_control_cycles;
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(50));
    }
}

static void communicate(void *argument)
{
    (void)argument;
    TickType_t wake = xTaskGetTickCount();
    AcquisitionStatus status;

    for (;;) {
        // Consume acquisition status locally until Wi-Fi and MQTT are configured.
        if (xQueueReceive(latest_status, &status, 0) == pdPASS) {
            cargobob_last_status = status;
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(5000));
    }
}

static void stop(uint32_t error)
{
    taskDISABLE_INTERRUPTS();
    cargobob_boot_error = error;
    for (;;) {}
}

void vApplicationMallocFailedHook(void)
{
    stop(4);
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    (void)name;
    stop(5);
}

void SysTick_Handler(void)
{
    extern void xPortSysTickHandler(void);
    HAL_IncTick();
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) {
        xPortSysTickHandler();
    }
}

int main(void)
{
    if (HAL_Init() != HAL_OK) {
        stop(1);
    }
    HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);

    latest_status = xQueueCreate(1, sizeof(AcquisitionStatus));
    if (latest_status == NULL ||
        xTaskCreate(acquire, "Acquire", 256, NULL, 2, NULL) != pdPASS ||
        xTaskCreate(control, "Control", 256, NULL, 3, NULL) != pdPASS ||
        xTaskCreate(communicate, "Communicate", 384, NULL, 1, NULL) != pdPASS) {
        stop(2);
    }

#ifdef CARGOBOB_SPARK1_HW11_SENSORS
    if (xTaskCreate(SensorProbeTask, "I2C2Sensors", 384, NULL, 1, NULL) != pdPASS ||
        xTaskCreate(Aht21Task, "AHT21", 384, NULL, 1, NULL) != pdPASS) {
        stop(6);
    }
#endif

    vTaskStartScheduler();
    stop(3);
    return 1;
}
