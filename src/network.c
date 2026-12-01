#include "cargobob_network.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "stm32f4xx_hal.h"
#include "lwip/apps/mqtt.h"
#include "lwip/dhcp.h"
#include "lwip/etharp.h"
#include "lwip/init.h"
#include "lwip/timeouts.h"
#include "netif/ethernet.h"
#include "rw007.h"

#if __has_include("network_config.h")
#include "network_config.h"
#else
#include "network_config.example.h"
#endif

enum {
    FRAME_SIZE = 1520,
    FRAME_QUEUE_LENGTH = 4,
    WIFI_RETRY_MS = 5000,
    DHCP_TIMEOUT_MS = 30000,
    MQTT_RETRY_MS = 5000,
    COMMAND_QUEUE_SIZE = 8,
    COMMAND_PAYLOAD_MAX = CARGOBOB_COMMAND_ID_MAX + sizeof(" disarm") - 1
};

typedef enum {
    NETWORK_CONFIG_REQUIRED,
    NETWORK_WIFI_JOIN,
    NETWORK_DHCP,
    NETWORK_MQTT_WAIT,
    NETWORK_ONLINE,
    NETWORK_FAULT
} NetworkState;

volatile NetworkState cargobob_network_state;
volatile uint32_t cargobob_mqtt_telemetry_sent;
volatile uint32_t cargobob_mqtt_status_sent;

static struct netif wifi_netif;
static mqtt_client_t *client;
static ip_addr_t broker;
static uint32_t wifi_retry_at;
static uint32_t dhcp_started_at;
static uint32_t mqtt_retry_at;
static bool configured;
static bool connecting;
static bool wifi_link;
static bool status_valid;
static unsigned last_status;
static bool command_subscribed;
static bool subscribe_pending;
static uint32_t subscribe_retry_at;
static size_t command_size;
static char incoming_command[COMMAND_PAYLOAD_MAX + 1];

typedef struct {
    AlarmCommand command;
    AlarmResult result;
    AlarmStatus status;
} AlarmAcknowledgment;

static QueueHandle_t command_queue;
static QueueHandle_t acknowledgment_queue;

static uint8_t frames[FRAME_QUEUE_LENGTH][FRAME_SIZE];
static uint16_t frame_sizes[FRAME_QUEUE_LENGTH];
static uint8_t frame_head;
static uint8_t frame_count;

static const struct mqtt_connect_client_info_t broker_info = {
    .client_id = CARGOBOB_MQTT_CLIENT_ID,
    .client_user = sizeof(CARGOBOB_MQTT_USERNAME) > 1 ? CARGOBOB_MQTT_USERNAME : NULL,
    .client_pass = sizeof(CARGOBOB_MQTT_PASSWORD) > 1 ? CARGOBOB_MQTT_PASSWORD : NULL,
    .keep_alive = 20,
    .will_topic = CARGOBOB_MQTT_TOPIC_ROOT "/status",
    .will_msg = "{\"online\":false}",
    .will_qos = 1,
    .will_retain = 1
};

u32_t sys_now(void)
{
    return HAL_GetTick();
}

void cargobob_network_assert(void)
{
    cargobob_network_state = NETWORK_FAULT;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

static err_t queue_frame(struct netif *interface, struct pbuf *packet)
{
    (void)interface;
    if (frame_count == FRAME_QUEUE_LENGTH || packet->tot_len > FRAME_SIZE) {
        return ERR_MEM;
    }
    const unsigned slot = (frame_head + frame_count) % FRAME_QUEUE_LENGTH;
    if (pbuf_copy_partial(packet, frames[slot], packet->tot_len, 0) != packet->tot_len) {
        return ERR_IF;
    }
    frame_sizes[slot] = packet->tot_len;
    ++frame_count;
    return ERR_OK;
}

static void receive_frame(const uint8_t *data, size_t size)
{
    if (!wifi_link) {
        return;
    }
    struct pbuf *packet = pbuf_alloc(PBUF_RAW, (u16_t)size, PBUF_POOL);
    if (packet) {
        if (pbuf_take(packet, data, (u16_t)size) != ERR_OK ||
            wifi_netif.input(packet, &wifi_netif) != ERR_OK) {
            pbuf_free(packet);
        }
    }
}

static err_t initialize_interface(struct netif *interface)
{
    interface->name[0] = 'w';
    interface->name[1] = 'l';
    interface->hostname = CARGOBOB_MQTT_CLIENT_ID;
    interface->hwaddr_len = ETH_HWADDR_LEN;
    interface->mtu = 1500;
    interface->flags = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP | NETIF_FLAG_ETHERNET;
    interface->output = etharp_output;
    interface->linkoutput = queue_frame;
    return ERR_OK;
}

bool cargobob_command_queues_init(void)
{
    command_queue = xQueueCreate(COMMAND_QUEUE_SIZE, sizeof(AlarmCommand));
    acknowledgment_queue = xQueueCreate(COMMAND_QUEUE_SIZE, sizeof(AlarmAcknowledgment));
    if (!command_queue || !acknowledgment_queue) {
        return false;
    }
    return true;
}

bool cargobob_receive_command(AlarmCommand *command)
{
    // Leave space for this command's acknowledgment before applying it.
    return uxQueueSpacesAvailable(acknowledgment_queue) > 0 &&
           xQueueReceive(command_queue, command, 0) == pdTRUE;
}

void cargobob_acknowledge_command(const AlarmCommand *command, AlarmResult result, AlarmStatus status)
{
    const AlarmAcknowledgment acknowledgment = { *command, result, status };
    xQueueSend(acknowledgment_queue, &acknowledgment, 0);
}

static void command_started(void *context, const char *topic, u32_t length)
{
    (void)context;
    command_size = strcmp(topic, CARGOBOB_MQTT_TOPIC_ROOT "/cmd/alarm") == 0 &&
                   length > 0 && length <= COMMAND_PAYLOAD_MAX ? 0 : sizeof incoming_command;
}

static void command_data(void *context, const u8_t *payload, u16_t length, u8_t flags)
{
    (void)context;
    if (command_size > COMMAND_PAYLOAD_MAX ||
        length > COMMAND_PAYLOAD_MAX - command_size) {
        command_size = sizeof incoming_command;
        return;
    }
    memcpy(incoming_command + command_size, payload, length);
    command_size += length;
    if (!(flags & MQTT_DATA_FLAG_LAST)) {
        return;
    }
    // Prevent embedded NULs from hiding additional payload bytes.
    if (memchr(incoming_command, '\0', command_size)) {
        return;
    }
    incoming_command[command_size] = '\0';
    const char *separator = strchr(incoming_command, ' ');
    const size_t id_size = separator ? (size_t)(separator - incoming_command) : command_size;
    if (id_size == 0 || id_size > CARGOBOB_COMMAND_ID_MAX) {
        return;
    }
    for (size_t index = 0; index < id_size; ++index) {
        const char c = incoming_command[index];
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
              (c >= '0' && c <= '9') || c == '-' || c == '_')) {
            return;
        }
    }
    AlarmCommand command = {0};
    memcpy(command.id, incoming_command, id_size);
    const char *action = separator ? separator + 1 : "";
    if (strcmp(action, "arm") == 0) {
        command.action = ALARM_COMMAND_ARM;
    } else if (strcmp(action, "disarm") == 0) {
        command.action = ALARM_COMMAND_DISARM;
    } else if (strcmp(action, "mute") == 0) {
        command.action = ALARM_COMMAND_MUTE;
    }
    // The Control task serializes valid and invalid requests and captures actual state.
    xQueueSend(command_queue, &command, 0);
}

static void command_subscription_changed(void *context, err_t result)
{
    (void)context;
    subscribe_pending = false;
    command_subscribed = result == ERR_OK;
}

static const char *json_bool(bool value)
{
    return value ? "true" : "false";
}

static const char *state_name(OpeningState state)
{
    switch (state) {
    case WAITING_FOR_COVER: return "waiting_for_cover";
    case OPENING_ARMED: return "armed";
    case OPENING_ALERT: return "alert";
    case OPENING_DISARMED: return "disarmed";
    }
    return "unknown";
}

static bool is_armed(AlarmStatus status)
{
    return status.state == OPENING_ARMED || status.state == OPENING_ALERT;
}

static void publish_pending_acknowledgment(void)
{
    AlarmAcknowledgment acknowledgment;
    if (xQueuePeek(acknowledgment_queue, &acknowledgment, 0) != pdTRUE) {
        return;
    }
    static const char *const actions[] = { "invalid", "arm", "disarm", "mute" };
    static const char *const results[] = { "applied", "no_active_alert", "invalid_action" };
    const AlarmStatus status = acknowledgment.status;
    char payload[256];
    const int size = snprintf(payload, sizeof payload,
        "{\"id\":\"%s\",\"requested\":\"%s\",\"accepted\":%s,\"result\":\"%s\","
        "\"state\":\"%s\",\"armed\":%s,\"opening\":%s,\"muted\":%s,\"buzzer_enabled\":%s}",
        acknowledgment.command.id, actions[acknowledgment.command.action],
        json_bool(acknowledgment.result == ALARM_COMMAND_APPLIED), results[acknowledgment.result],
        state_name(status.state), json_bool(is_armed(status)), json_bool(status.state == OPENING_ALERT),
        json_bool(status.muted), json_bool(status.buzzer_enabled));
    if (size <= 0 || (size_t)size >= sizeof payload) {
        xQueueReceive(acknowledgment_queue, &acknowledgment, 0);
    } else if (mqtt_publish(client, CARGOBOB_MQTT_TOPIC_ROOT "/ack",
                            payload, (u16_t)size, 1, 0, NULL, NULL) == ERR_OK) {
        xQueueReceive(acknowledgment_queue, &acknowledgment, 0);
    }
}

static void mqtt_changed(mqtt_client_t *instance, void *context, mqtt_connection_status_t state)
{
    (void)instance;
    (void)context;
    connecting = false;
    status_valid = false;
    command_subscribed = subscribe_pending = false;
    subscribe_retry_at = HAL_GetTick();
    mqtt_retry_at = HAL_GetTick() + MQTT_RETRY_MS;
    cargobob_network_state = state == MQTT_CONNECT_ACCEPTED ? NETWORK_ONLINE : NETWORK_MQTT_WAIT;
}

static void stop_link(uint32_t now)
{
    if (mqtt_client_is_connected(client) || connecting) {
        // The pinned lwIP implementation closes TCP without emitting MQTT DISCONNECT.
        mqtt_disconnect(client);
    }
    connecting = status_valid = wifi_link = false;
    command_subscribed = subscribe_pending = false;
    netif_set_link_down(&wifi_netif);
    dhcp_stop(&wifi_netif);
    netif_set_addr(&wifi_netif, IP4_ADDR_ANY4, IP4_ADDR_ANY4, IP4_ADDR_ANY4);
    frame_head = frame_count = 0;
    wifi_retry_at = now + WIFI_RETRY_MS;
    cargobob_network_state = NETWORK_WIFI_JOIN;
}

void cargobob_network_init(void)
{
    if (!CARGOBOB_WIFI_SSID[0] || !ipaddr_aton(CARGOBOB_MQTT_IPV4, &broker) ||
        !CARGOBOB_MQTT_CLIENT_ID[0] || !CARGOBOB_MQTT_TOPIC_ROOT[0]) {
        cargobob_network_state = NETWORK_CONFIG_REQUIRED;
        return;
    }
    lwip_init();
    client = mqtt_client_new();
    if (!client || !netif_add_noaddr(&wifi_netif, NULL, initialize_interface, ethernet_input)) {
        cargobob_network_state = NETWORK_FAULT;
        return;
    }
    mqtt_set_inpub_callback(client, command_started, command_data, NULL);
    netif_set_default(&wifi_netif);
    netif_set_up(&wifi_netif);
    rw007_set_receiver(receive_frame);
    wifi_retry_at = HAL_GetTick();
    configured = true;
}

void cargobob_network_poll(void)
{
    if (!configured) {
        return;
    }
    uint32_t now = HAL_GetTick();
    if (!wifi_link) {
        if ((int32_t)(now - wifi_retry_at) < 0) {
            return;
        }
        cargobob_network_state = NETWORK_WIFI_JOIN;
        uint8_t mac[6];
        if (!rw007_join(CARGOBOB_WIFI_SSID, CARGOBOB_WIFI_PASSWORD, mac)) {
            wifi_retry_at = HAL_GetTick() + WIFI_RETRY_MS;
            return;
        }
        memcpy(wifi_netif.hwaddr, mac, sizeof mac);
        wifi_link = true;
        netif_set_link_up(&wifi_netif);
        dhcp_started_at = HAL_GetTick();
        if (dhcp_start(&wifi_netif) != ERR_OK) {
            stop_link(dhcp_started_at);
            return;
        }
    }

    rw007_poll();
    if (!rw007_link_up()) {
        stop_link(HAL_GetTick());
        return;
    }
    if (frame_count) {
        const uint8_t slot = frame_head;
        // Remove before sending. A received frame may enqueue another packet.
        frame_head = (uint8_t)((frame_head + 1u) % FRAME_QUEUE_LENGTH);
        --frame_count;
        rw007_send(frames[slot], frame_sizes[slot]);
    }
    sys_check_timeouts();
    now = HAL_GetTick();
    if (!dhcp_supplied_address(&wifi_netif)) {
        cargobob_network_state = NETWORK_DHCP;
        if (now - dhcp_started_at >= DHCP_TIMEOUT_MS) {
            stop_link(now);
        }
        return;
    }
    dhcp_started_at = now;
    if (!mqtt_client_is_connected(client) && !connecting &&
        (int32_t)(now - mqtt_retry_at) >= 0) {
        cargobob_network_state = NETWORK_MQTT_WAIT;
        mqtt_retry_at = now + MQTT_RETRY_MS;
        connecting = mqtt_client_connect(client, &broker, CARGOBOB_MQTT_PORT,
                                         mqtt_changed, NULL, &broker_info) == ERR_OK;
    }
    if (mqtt_client_is_connected(client)) {
        if (!command_subscribed && !subscribe_pending && (int32_t)(now - subscribe_retry_at) >= 0) {
            subscribe_retry_at = now + MQTT_RETRY_MS;
            subscribe_pending = mqtt_subscribe(client, CARGOBOB_MQTT_TOPIC_ROOT "/cmd/alarm", 1,
                                               command_subscription_changed, NULL) == ERR_OK;
        }
        publish_pending_acknowledgment();
    }
}

void cargobob_network_publish(const SensorSnapshot *sample, AlarmStatus alarm)
{
    if (!configured || !wifi_link || !dhcp_supplied_address(&wifi_netif) ||
        !mqtt_client_is_connected(client)) {
        return;
    }

    char json[480];
    const unsigned status = (unsigned)alarm.state | (alarm.muted ? 4u : 0u) |
                            (alarm.buzzer_enabled ? 8u : 0u);
    if (!status_valid || status != last_status) {
        const int length = snprintf(json, sizeof json,
            "{\"online\":true,\"state\":\"%s\",\"armed\":%s,\"opening\":%s,"
            "\"muted\":%s,\"buzzer_enabled\":%s}",
            state_name(alarm.state), json_bool(is_armed(alarm)), json_bool(alarm.state == OPENING_ALERT),
            json_bool(alarm.muted), json_bool(alarm.buzzer_enabled));
        if (length > 0 && (size_t)length < sizeof json &&
            mqtt_publish(client, CARGOBOB_MQTT_TOPIC_ROOT "/status",
                         json, (u16_t)length, 1, 1, NULL, NULL) == ERR_OK) {
            status_valid = true;
            last_status = status;
            ++cargobob_mqtt_status_sent;
        }
    }

    const EnvironmentalSample *env = &sample->environment;
    const OpticalMotionSample *optical = &sample->optical_motion;
    // Consumers must check validity before interpreting values for a failed read.
    const int length = snprintf(json, sizeof json,
        "{\"seq\":%" PRIu32 ",\"uptime_ms\":%" PRIu32
        ",\"env_ms\":%" PRIu32 ",\"env_valid\":%s,\"temp_centi_c\":%" PRId32
        ",\"humidity_centi_pct\":%" PRIu32 ",\"optical_motion_ms\":%" PRIu32
        ",\"light_valid\":%s,\"light_raw\":%" PRIu32 ",\"proximity_valid\":%s"
        ",\"proximity_raw\":%" PRIu32 ",\"object_near\":%s,\"motion_valid\":%s"
        ",\"accel_raw\":[%" PRId32 ",%" PRId32 ",%" PRId32 "]"
        ",\"gyro_raw\":[%" PRId32 ",%" PRId32 ",%" PRId32 "]}",
        sample->sequence, sample->uptime_ms, env->completed_ms, json_bool(env->valid),
        env->temperature_centi_c, env->humidity_centi_pct, optical->completed_ms,
        json_bool(optical->light_valid), optical->light_raw, json_bool(optical->proximity_valid),
        optical->proximity_raw, json_bool(optical->object_near), json_bool(optical->motion_valid),
        optical->accel_raw[0], optical->accel_raw[1], optical->accel_raw[2],
        optical->gyro_raw[0], optical->gyro_raw[1], optical->gyro_raw[2]);
    if (length > 0 && (size_t)length < sizeof json &&
        mqtt_publish(client, CARGOBOB_MQTT_TOPIC_ROOT "/telemetry",
                     json, (u16_t)length, 0, 0, NULL, NULL) == ERR_OK) {
        ++cargobob_mqtt_telemetry_sent;
    }
}
