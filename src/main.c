#include <stdint.h>
#include <string.h>

#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "sensor_samples.h"

#include "cargobob_network.h"

#ifdef CARGOBOB_SPARK1_HW11_SENSORS
#include "aht21_probe.h"
#include "sensor_probe.h"
#endif

static QueueHandle_t latest_snapshot;

#ifdef CARGOBOB_SPARK1_HW11_SENSORS
static QueueHandle_t latest_environment;
static QueueHandle_t latest_optical_motion;

void publish_environment_sample(const EnvironmentalSample *sample)
{
    xQueueOverwrite(latest_environment, sample);
}

void publish_optical_motion_sample(const OpticalMotionSample *sample)
{
    xQueueOverwrite(latest_optical_motion, sample);
}
#endif

// Inspect the snapshots consumed by each task in the debugger.
volatile SensorSnapshot cargobob_control_snapshot;
volatile SensorSnapshot cargobob_telemetry_snapshot;
volatile uint32_t cargobob_control_cycles;
volatile uint32_t cargobob_boot_error;

static void acquire(void *argument)
{
    (void)argument;
    TickType_t wake = xTaskGetTickCount();
    SensorSnapshot snapshot = {0};

    for (;;) {
#ifdef CARGOBOB_SPARK1_HW11_SENSORS
        xQueuePeek(latest_environment, &snapshot.environment, 0);
        xQueuePeek(latest_optical_motion, &snapshot.optical_motion, 0);
#endif
        ++snapshot.sequence;
        snapshot.uptime_ms = HAL_GetTick();
        xQueueOverwrite(latest_snapshot, &snapshot);
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(2000));
    }
}

#ifdef CARGOBOB_SPARK1_HW11_SENSORS
enum {
    OPENING_LIGHT_THRESHOLD = 25,
    OPENING_PROXIMITY_THRESHOLD = 60,
    OPENING_NEAR_ZERO_THRESHOLD = 20,
    OPENING_CONFIRMATION_SAMPLES = 2,
    OPENING_MAX_SAMPLE_GAP_MS = 3000,
    OPENING_BUZZER_HZ = 2000,
    OPENING_BUZZER_PULSE_MS = 500,
    MUTE_BUTTON_DEBOUNCE_MS = 50
};

// Spark-1 red LED on PF12. SET is the working assumption for off.
static const uint16_t opening_led_pin = GPIO_PIN_12;
static const GPIO_PinState opening_led_off = GPIO_PIN_SET;
static const GPIO_PinState opening_led_on = GPIO_PIN_RESET;
volatile OpeningState cargobob_opening_state = WAITING_FOR_COVER;
static uint8_t matching_opening_samples;

static void initialize_opening_led(void)
{
    __HAL_RCC_GPIOF_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOF, opening_led_pin, opening_led_off);
    GPIO_InitTypeDef led = {
        .Pin = opening_led_pin,
        .Mode = GPIO_MODE_OUTPUT_PP,
        .Speed = GPIO_SPEED_FREQ_LOW
    };
    HAL_GPIO_Init(GPIOF, &led);
}

// Spark-1 buzzer input uses PB0, which supports TIM3 channel 3 (AF2).
static TIM_HandleTypeDef buzzer_timer = { .Instance = TIM3 };
static uint32_t buzzer_phase_started_ms;
volatile bool cargobob_buzzer_ready;
volatile bool cargobob_buzzer_active;
volatile bool cargobob_alarm_muted;

static void initialize_mute_button(void)
{
    __HAL_RCC_GPIOC_CLK_ENABLE();
    GPIO_InitTypeDef button = {
        .Pin = GPIO_PIN_5, // Spark-1 KEY_UP
        .Mode = GPIO_MODE_INPUT,
        .Pull = GPIO_PULLUP
    };
    HAL_GPIO_Init(GPIOC, &button);
}

static bool mute_button_pressed(uint32_t now)
{
    static bool previous_raw_pressed;
    static bool stable_pressed;
    static uint32_t changed_ms;

    const bool raw_pressed = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_5) == GPIO_PIN_RESET;
    if (raw_pressed != previous_raw_pressed) {
        previous_raw_pressed = raw_pressed;
        changed_ms = now;
    }
    if (raw_pressed == stable_pressed || now - changed_ms < MUTE_BUTTON_DEBOUNCE_MS) {
        return false;
    }
    stable_pressed = raw_pressed;
    return stable_pressed;
}

static bool initialize_opening_buzzer(void)
{
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    uint32_t timer_clock = HAL_RCC_GetPCLK1Freq();
    if ((RCC->CFGR & RCC_CFGR_PPRE1) != 0u) {
        timer_clock *= 2u;
    }
    buzzer_timer.Init.Period = timer_clock / OPENING_BUZZER_HZ - 1u;
    TIM_OC_InitTypeDef channel = {
        .OCMode = TIM_OCMODE_PWM1,
        .Pulse = 0,
        .OCPolarity = TIM_OCPOLARITY_HIGH
    };
    if (HAL_TIM_PWM_Init(&buzzer_timer) != HAL_OK ||
        HAL_TIM_PWM_ConfigChannel(&buzzer_timer, &channel, TIM_CHANNEL_3) != HAL_OK ||
        HAL_TIM_PWM_Start(&buzzer_timer, TIM_CHANNEL_3) != HAL_OK) {
        return false;
    }

    GPIO_InitTypeDef buzzer = {
        .Pin = GPIO_PIN_0,
        .Mode = GPIO_MODE_AF_PP,
        .Speed = GPIO_SPEED_FREQ_LOW,
        .Alternate = GPIO_AF2_TIM3
    };
    HAL_GPIO_Init(GPIOB, &buzzer);
    return true;
}

static void set_opening_buzzer(bool active, uint32_t now)
{
    const uint32_t duty = active ? (buzzer_timer.Init.Period + 1u) / 2u : 0u;
    __HAL_TIM_SET_COMPARE(&buzzer_timer, TIM_CHANNEL_3, duty);
    cargobob_buzzer_active = active;
    buzzer_phase_started_ms = now;
}

static void mute_opening_alarm(uint32_t now)
{
    cargobob_alarm_muted = true;
    if (cargobob_buzzer_ready) {
        set_opening_buzzer(false, now);
    }
}

#ifdef CARGOBOB_WIFI_MQTT
static AlarmStatus alarm_status(void)
{
    const OpeningState state = cargobob_opening_state;
    const bool muted = cargobob_alarm_muted;
    return (AlarmStatus) {
        .state = state,
        .muted = muted,
        .buzzer_enabled = cargobob_buzzer_ready && state == OPENING_ALERT && !muted
    };
}

static void handle_remote_command(uint32_t now)
{
    static struct {
        AlarmCommand command;
        AlarmResult result;
    } recent[8];
    static unsigned next_recent;

    AlarmCommand command;
    if (!cargobob_receive_command(&command)) {
        return;
    }
    for (unsigned index = 0; index < sizeof recent / sizeof recent[0]; ++index) {
        if (strcmp(command.id, recent[index].command.id) == 0) {
            const AlarmResult result = command.action == recent[index].command.action ?
                                       recent[index].result : ALARM_COMMAND_INVALID_ACTION;
            cargobob_acknowledge_command(&command, result, alarm_status());
            return;
        }
    }

    AlarmResult result = ALARM_COMMAND_APPLIED;
    switch (command.action) {
    case ALARM_COMMAND_ARM:
        if (cargobob_opening_state == OPENING_DISARMED) {
            matching_opening_samples = 0;
            cargobob_opening_state = WAITING_FOR_COVER;
        }
        break;
    case ALARM_COMMAND_DISARM:
        matching_opening_samples = 0;
        cargobob_opening_state = OPENING_DISARMED;
        cargobob_alarm_muted = false;
        HAL_GPIO_WritePin(GPIOF, opening_led_pin, opening_led_off);
        if (cargobob_buzzer_ready) {
            set_opening_buzzer(false, now);
        }
        break;
    case ALARM_COMMAND_MUTE:
        if (cargobob_opening_state == OPENING_ALERT) {
            mute_opening_alarm(now);
        } else {
            result = ALARM_COMMAND_NO_ALERT;
        }
        break;
    default:
        result = ALARM_COMMAND_INVALID_ACTION;
        break;
    }
    recent[next_recent].command = command;
    recent[next_recent].result = result;
    next_recent = (next_recent + 1u) % (sizeof recent / sizeof recent[0]);
    cargobob_acknowledge_command(&command, result, alarm_status());
}
#endif

static void check_opening(const OpticalMotionSample *sample)
{
    static bool have_previous;
    static uint32_t previous_ms;

    if (cargobob_opening_state == OPENING_DISARMED) {
        return;
    }

    // Control can see the same optical reading in many snapshots.
    if (have_previous && sample->completed_ms == previous_ms) {
        return;
    }
    if (!have_previous || sample->completed_ms - previous_ms > OPENING_MAX_SAMPLE_GAP_MS) {
        matching_opening_samples = 0;
    }
    have_previous = true;
    previous_ms = sample->completed_ms;

    const bool waiting_for_open = cargobob_opening_state == OPENING_ARMED;
    const bool looks_open = sample->proximity_raw <= OPENING_NEAR_ZERO_THRESHOLD ||
                            (sample->light_raw >= OPENING_LIGHT_THRESHOLD &&
                             sample->proximity_raw <= OPENING_PROXIMITY_THRESHOLD);
    const bool looks_covered = sample->light_raw < OPENING_LIGHT_THRESHOLD &&
                               sample->proximity_raw > OPENING_PROXIMITY_THRESHOLD;
    if (!sample->light_valid || !sample->proximity_valid ||
        !(waiting_for_open ? looks_open : looks_covered)) {
        matching_opening_samples = 0;
        return;
    }
    if (++matching_opening_samples < OPENING_CONFIRMATION_SAMPLES) {
        return;
    }
    matching_opening_samples = 0;
    cargobob_opening_state = waiting_for_open ? OPENING_ALERT : OPENING_ARMED;
    cargobob_alarm_muted = false;
    HAL_GPIO_WritePin(GPIOF, opening_led_pin,
                      waiting_for_open ? opening_led_on : opening_led_off);
    if (cargobob_buzzer_ready) {
        set_opening_buzzer(waiting_for_open, HAL_GetTick());
    }
}
#endif

static void control(void *argument)
{
    (void)argument;
    TickType_t wake = xTaskGetTickCount();

    SensorSnapshot snapshot;
    for (;;) {
        if (xQueuePeek(latest_snapshot, &snapshot, 0) == pdPASS) {
            cargobob_control_snapshot = snapshot;
#ifdef CARGOBOB_SPARK1_HW11_SENSORS
            check_opening(&snapshot.optical_motion);
#endif
        }
#ifdef CARGOBOB_SPARK1_HW11_SENSORS
        const uint32_t now = HAL_GetTick();
#ifdef CARGOBOB_WIFI_MQTT
        handle_remote_command(now);
#endif
        if (mute_button_pressed(now) && cargobob_opening_state == OPENING_ALERT) {
            mute_opening_alarm(now);
        }
        if (cargobob_buzzer_ready && cargobob_opening_state == OPENING_ALERT &&
            !cargobob_alarm_muted && now - buzzer_phase_started_ms >= OPENING_BUZZER_PULSE_MS) {
            set_opening_buzzer(!cargobob_buzzer_active, now);
        }
#endif
        ++cargobob_control_cycles;
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(50));
    }
}

static void communicate(void *argument)
{
    (void)argument;
    SensorSnapshot snapshot;
#ifdef CARGOBOB_WIFI_MQTT
    cargobob_network_init();
    uint32_t last_publish_ms = HAL_GetTick() - 5000u;
#else
    TickType_t wake = xTaskGetTickCount();
#endif

    for (;;) {
#ifdef CARGOBOB_WIFI_MQTT
        cargobob_network_poll();
        const uint32_t now = HAL_GetTick();
        if (now - last_publish_ms >= 5000u &&
            xQueuePeek(latest_snapshot, &snapshot, 0) == pdPASS) {
            last_publish_ms = now;
            cargobob_telemetry_snapshot = snapshot;
            taskENTER_CRITICAL();
            const AlarmStatus status = alarm_status();
            taskEXIT_CRITICAL();
            cargobob_network_publish(&snapshot, status);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
#else
        if (xQueuePeek(latest_snapshot, &snapshot, 0) == pdPASS) {
            cargobob_telemetry_snapshot = snapshot;
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(5000));
#endif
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

#ifdef CARGOBOB_WIFI_MQTT
    const uint16_t communication_stack_words = 1536;
    if (!cargobob_command_queues_init()) {
        stop(7);
    }
#else
    const uint16_t communication_stack_words = 384;
#endif
    latest_snapshot = xQueueCreate(1, sizeof(SensorSnapshot));
    if (latest_snapshot == NULL ||
        xTaskCreate(acquire, "Acquire", 256, NULL, 2, NULL) != pdPASS ||
        xTaskCreate(control, "Control", 256, NULL, 3, NULL) != pdPASS ||
        xTaskCreate(communicate, "Communicate", communication_stack_words, NULL, 1, NULL) != pdPASS) {
        stop(2);
    }

#ifdef CARGOBOB_SPARK1_HW11_SENSORS
    initialize_opening_led();
    initialize_mute_button();
    cargobob_buzzer_ready = initialize_opening_buzzer();
    latest_environment = xQueueCreate(1, sizeof(EnvironmentalSample));
    latest_optical_motion = xQueueCreate(1, sizeof(OpticalMotionSample));
    if (latest_environment == NULL || latest_optical_motion == NULL ||
        xTaskCreate(SensorProbeTask, "I2C2Sensors", 384, NULL, 1, NULL) != pdPASS ||
        xTaskCreate(Aht21Task, "AHT21", 384, NULL, 1, NULL) != pdPASS) {
        stop(6);
    }
#endif

    vTaskStartScheduler();
    stop(3);
    return 1;
}
