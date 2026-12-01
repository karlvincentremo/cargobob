/*
 * RW007 protocol based on spi_wifi_rw007.c and spi_wifi_rw007.h:
 * Copyright (C) 2018, Real-Thread Information Technology Ltd
 * SPDX-License-Identifier: Apache-2.0
 */
#include "rw007.h"

#include <string.h>
#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"

enum {
    FRAME_MAX = 1520,
    PACKET_HEADER = 8,
    PACKET_MAX = FRAME_MAX + PACKET_HEADER,
    COMMAND_TIMEOUT_MS = 3000,
    EVENT_TIMEOUT_MS = 100,
    LINK_CHECK_INTERVAL_MS = 8000,
    LINK_CHECK_FAILURE_LIMIT = 2,
    SSID_MAX = 32,
    PASSWORD_MAX = 31,
    PACKET_ETHERNET = 1,
    PACKET_COMMAND = 4,
    PACKET_RESPONSE = 5,
    PACKET_EVENT = 6,
    CMD_INIT = 0,
    CMD_MODE = 1,
    CMD_MAC = 2,
    CMD_SCAN = 6,
    CMD_JOIN = 7,
    CMD_GET_RSSI = 13,
    EVENT_CONNECTED = 1,
    EVENT_CONNECT_FAILED = 2,
    EVENT_DISCONNECTED = 3,
    EVENT_SCAN_REPORT = 9,
    EVENT_SCAN_DONE = 10
};

// Wire layout used by the RW007 V2.0.1 board example on 32-bit STM32.
typedef struct {
    uint32_t security;
    uint32_t band;
    uint32_t data_rate;
    int16_t channel;
    int16_t rssi;
    uint8_t ssid_length;
    char ssid[SSID_MAX + 1];
    uint8_t bssid[6];
    uint8_t hidden;
} AccessPoint;

_Static_assert(sizeof(AccessPoint) == 60, "Unexpected RW007 scan result layout");
_Static_assert(offsetof(AccessPoint, bssid) == 50, "Unexpected RW007 BSSID offset");

static SPI_HandleTypeDef spi = { .Instance = SPI2 };
static uint8_t tx_data[PACKET_MAX];
static uint8_t rx_data[PACKET_MAX];
static uint16_t sequence;
static bool pending_rx;
static bool connected;
static int32_t station_rssi;
static uint32_t last_link_check_ms;
static unsigned link_check_failures;
static bool scan_done;
static bool ap_found;
static AccessPoint selected_ap;
static const char *scan_ssid;
static size_t scan_ssid_length;
static bool scan_open_network;
static uint32_t expected_command;
static bool command_received;
static bool command_ok;
static uint8_t received_mac[6];
static Rw007Receive receiver;

static uint16_t read16(const uint8_t *bytes)
{
    return (uint16_t)(bytes[0] | ((uint16_t)bytes[1] << 8));
}

static uint32_t read32(const uint8_t *bytes)
{
    return ((uint32_t)read16(bytes + 2) << 16) | read16(bytes);
}

static void write16(uint8_t *bytes, uint16_t value)
{
    bytes[0] = (uint8_t)value;
    bytes[1] = (uint8_t)(value >> 8);
}

static void write32(uint8_t *bytes, uint32_t value)
{
    write16(bytes, (uint16_t)value);
    write16(bytes + 2, (uint16_t)(value >> 16));
}

static void chip_select(GPIO_PinState level)
{
    HAL_GPIO_WritePin(GPIOF, GPIO_PIN_10, level);
}

static bool doorbell(void)
{
    return __HAL_GPIO_EXTI_GET_FLAG(GPIO_PIN_11) != RESET ||
           HAL_GPIO_ReadPin(GPIOG, GPIO_PIN_11) == GPIO_PIN_RESET;
}

static void wait_for_doorbell(void)
{
    const uint32_t start = HAL_GetTick();
    while (!doorbell() && HAL_GetTick() - start < EVENT_TIMEOUT_MS) {
        vTaskDelay(1);
    }
}

// No networking callback is invoked until the entire SPI transaction is done.
static bool exchange(uint16_t send_length, uint16_t *received_length)
{
    uint8_t request[16] = {0};
    uint8_t response[16];
    *received_length = 0;
    pending_rx = false;
    if (++sequence >= 65534u) {
        sequence = 1;
    }
    request[1] = 0x11; // Master command phase, receive buffer available.
    write16(request + 4, sequence);
    write16(request + 6, send_length);
    write32(request + 8, 0x67452301);
    write32(request + 12, 0xEFCDAB89);

    chip_select(GPIO_PIN_RESET);
    const HAL_StatusTypeDef first =
        HAL_SPI_TransmitReceive(&spi, request, response, sizeof response, 25);
    __HAL_GPIO_EXTI_CLEAR_FLAG(GPIO_PIN_11);
    chip_select(GPIO_PIN_SET);
    if (first != HAL_OK || (response[1] >> 4) != 3 ||
        read32(response + 8) != 0x98BADCFE || read32(response + 12) != 0x10325476) {
        return false;
    }

    wait_for_doorbell();
    __HAL_GPIO_EXTI_CLEAR_FLAG(GPIO_PIN_11);
    request[1] = 0x21; // Master data phase.
    chip_select(GPIO_PIN_RESET);
    bool ok = HAL_SPI_TransmitReceive(&spi, request, response, sizeof response, 25) == HAL_OK;
    ok = ok && (response[1] >> 4) == 4 && read16(response + 4) == sequence &&
         read32(response + 8) == 0x98BADCFE && read32(response + 12) == 0x10325476;
    if (!ok) {
        chip_select(GPIO_PIN_SET);
        return false;
    }

    const uint16_t receive_length = read16(response + 6);
    const uint16_t accepted_length = (response[1] & 1u) ? send_length : 0;
    if (receive_length > PACKET_MAX) {
        chip_select(GPIO_PIN_SET);
        return false;
    }
    const uint16_t length = receive_length > accepted_length ? receive_length : accepted_length;
    const uint16_t clocks = (uint16_t)((length + 3u) & ~3u);
    if (clocks != 0) {
        // Zero all padding, including bytes clocked only to receive a frame.
        memset(tx_data + accepted_length, 0, clocks - accepted_length);
        ok = HAL_SPI_TransmitReceive(&spi, tx_data, rx_data, clocks, 25) == HAL_OK;
    }
    chip_select(GPIO_PIN_SET);
    wait_for_doorbell();
    __HAL_GPIO_EXTI_CLEAR_FLAG(GPIO_PIN_11);
    pending_rx = (response[2] >> 4) != 0;
    if (ok) {
        *received_length = receive_length;
    }
    return ok && accepted_length == send_length;
}

static void dispatch(uint16_t received_length)
{
    if (received_length < PACKET_HEADER) {
        return;
    }
    const uint32_t length = read32(rx_data);
    const uint32_t type = read32(rx_data + 4);
    const uint8_t *payload = rx_data + PACKET_HEADER;
    if (length > (uint32_t)(received_length - PACKET_HEADER)) {
        return;
    }
    if (type == PACKET_ETHERNET && receiver && connected && length >= 14) {
        receiver(payload, length);
        return;
    }
    if (length < 12) {
        return;
    }
    const uint32_t id = read32(payload);
    if (type == PACKET_RESPONSE && id == expected_command) {
        command_received = true;
        command_ok = read32(payload + 8) == 0;
        if (id == CMD_MAC && command_ok) {
            command_ok = length >= 18;
            if (command_ok) {
                memcpy(received_mac, payload + 12, sizeof received_mac);
            }
        } else if (id == CMD_GET_RSSI && command_ok) {
            command_ok = length >= 16;
            if (command_ok) {
                station_rssi = (int32_t)read32(payload + 12);
            }
        }
    }
    if (type != PACKET_EVENT) {
        return;
    }
    switch (id) {
    case EVENT_CONNECTED:
        connected = true;
        break;
    case EVENT_CONNECT_FAILED:
    case EVENT_DISCONNECTED:
        connected = false;
        break;
    case EVENT_SCAN_DONE:
        scan_done = true;
        break;
    case EVENT_SCAN_REPORT:
        if (scan_ssid && length >= 12 + sizeof(AccessPoint)) {
            AccessPoint candidate;
            memcpy(&candidate, payload + 12, sizeof candidate);
            const bool compatible = scan_open_network ? candidate.security == 0 :
                                    (candidate.security & 0x00400004u) == 0x00400004u;
            if (compatible && candidate.ssid_length == scan_ssid_length &&
                memcmp(candidate.ssid, scan_ssid, scan_ssid_length) == 0 &&
                (!ap_found || candidate.rssi > selected_ap.rssi)) {
                selected_ap = candidate;
                ap_found = true;
            }
        }
        break;
    }
}

static bool transfer(uint16_t send_length)
{
    uint16_t received_length;
    const bool sent = exchange(send_length, &received_length);
    dispatch(received_length);
    return sent;
}

static bool command(uint32_t id, const void *data, size_t length)
{
    expected_command = id;
    command_received = false;
    for (unsigned attempt = 0; attempt < 3; ++attempt) {
        write32(tx_data, (uint32_t)length + 8);
        write32(tx_data + 4, PACKET_COMMAND);
        write32(tx_data + 8, id);
        write32(tx_data + 12, (uint32_t)length);
        if (length) {
            memcpy(tx_data + 16, data, length);
        }
        if (transfer((uint16_t)(length + 16))) {
            break;
        }
        vTaskDelay(1);
    }
    const uint32_t start = HAL_GetTick();
    while (!command_received && HAL_GetTick() - start < COMMAND_TIMEOUT_MS) {
        rw007_poll();
        vTaskDelay(1);
    }
    return command_received && command_ok;
}

static bool reset_module(void)
{
    __HAL_RCC_SPI2_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();

    GPIO_InitTypeDef pin = { .Mode = GPIO_MODE_OUTPUT_PP, .Speed = GPIO_SPEED_FREQ_HIGH };
    // The flash shares SPI2. Keep it deselected while the RW007 owns the bus.
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
    pin.Pin = GPIO_PIN_12;
    HAL_GPIO_Init(GPIOB, &pin);
    chip_select(GPIO_PIN_SET);
    pin.Pin = GPIO_PIN_10;
    HAL_GPIO_Init(GPIOF, &pin);
    HAL_GPIO_WritePin(GPIOG, GPIO_PIN_15, GPIO_PIN_RESET);
    pin.Pin = GPIO_PIN_15;
    HAL_GPIO_Init(GPIOG, &pin);

    pin.Mode = GPIO_MODE_AF_PP;
    pin.Alternate = GPIO_AF5_SPI2;
    pin.Pin = GPIO_PIN_13;
    HAL_GPIO_Init(GPIOB, &pin);
    pin.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    HAL_GPIO_Init(GPIOC, &pin);
    pin.Mode = GPIO_MODE_INPUT;
    pin.Pull = GPIO_PULLDOWN;
    pin.Pin = GPIO_PIN_11;
    HAL_GPIO_Init(GPIOG, &pin);

    spi.Init = (SPI_InitTypeDef) {
        .Mode = SPI_MODE_MASTER, .Direction = SPI_DIRECTION_2LINES,
        .DataSize = SPI_DATASIZE_8BIT, .CLKPolarity = SPI_POLARITY_LOW,
        .CLKPhase = SPI_PHASE_1EDGE, .NSS = SPI_NSS_SOFT,
        .BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8, .FirstBit = SPI_FIRSTBIT_MSB
    };
    if (HAL_SPI_Init(&spi) != HAL_OK) {
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    HAL_GPIO_WritePin(GPIOG, GPIO_PIN_15, GPIO_PIN_SET);
    const uint32_t start = HAL_GetTick();
    while (HAL_GPIO_ReadPin(GPIOG, GPIO_PIN_11) == GPIO_PIN_RESET) {
        if (HAL_GetTick() - start >= 1500) {
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    vTaskDelay(pdMS_TO_TICKS(200));
    // Latch the falling edge in EXTI even if it is shorter than a task tick.
    // Leave the NVIC interrupt disabled. The communications task polls the flag.
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    pin.Mode = GPIO_MODE_IT_FALLING;
    pin.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOG, &pin);
    __HAL_GPIO_EXTI_CLEAR_FLAG(GPIO_PIN_11);
    return true;
}

bool rw007_join(const char *ssid, const char *password, uint8_t mac[6])
{
    struct {
        AccessPoint ap;
        char password[32];
    } request = {0};
    const size_t ssid_length = strlen(ssid);
    const size_t password_length = strlen(password);
    if (ssid_length == 0 || ssid_length > SSID_MAX || password_length > PASSWORD_MAX) {
        return false;
    }
    const uint32_t station = 1;
    connected = pending_rx = false;
    if (!reset_module() || !command(CMD_INIT, NULL, 0) ||
        !command(CMD_MODE, &station, sizeof station) || !command(CMD_MAC, NULL, 0)) {
        return false;
    }
    memcpy(mac, received_mac, sizeof received_mac);
    scan_ssid = ssid;
    scan_ssid_length = ssid_length;
    scan_open_network = password_length == 0;
    scan_done = ap_found = false;
    if (command(CMD_SCAN, NULL, 0)) {
        const uint32_t start = HAL_GetTick();
        while (!scan_done && HAL_GetTick() - start < 8000) {
            rw007_poll();
            vTaskDelay(1);
        }
    }
    scan_ssid = NULL;
    if (!ap_found) {
        return false;
    }
    request.ap = selected_ap;
    memcpy(request.password, password, password_length);
    if (!command(CMD_JOIN, &request, sizeof request)) {
        return false;
    }
    const uint32_t start = HAL_GetTick();
    while (!connected && HAL_GetTick() - start < 12000) {
        rw007_poll();
        vTaskDelay(1);
    }
    last_link_check_ms = HAL_GetTick();
    link_check_failures = 0;
    return connected;
}

void rw007_poll(void)
{
    if (pending_rx || doorbell()) {
        transfer(0);
    }
}

bool rw007_send(const uint8_t *frame, size_t size)
{
    if (!connected || size > FRAME_MAX) {
        return false;
    }
    write32(tx_data, (uint32_t)size);
    write32(tx_data + 4, PACKET_ETHERNET);
    memcpy(tx_data + PACKET_HEADER, frame, size);
    return transfer((uint16_t)(size + PACKET_HEADER));
}

bool rw007_link_up(void)
{
    if (connected && HAL_GetTick() - last_link_check_ms >= LINK_CHECK_INTERVAL_MS) {
        last_link_check_ms = HAL_GetTick();
        // A reset module can stop sending disconnect events. Confirm association
        // with a reply carrying a valid 2.4 GHz station signal measurement.
        if (command(CMD_GET_RSSI, NULL, 0) && station_rssi >= -127 && station_rssi <= -2) {
            link_check_failures = 0;
        } else if (++link_check_failures >= LINK_CHECK_FAILURE_LIMIT) {
            connected = false;
        }
    }
    return connected;
}

void rw007_set_receiver(Rw007Receive receive)
{
    receiver = receive;
}
