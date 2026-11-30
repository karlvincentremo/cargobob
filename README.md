# CargoBob

CargoBob is a BCA182 Project 2 starter for monitoring cargo condition and tampering on the RT-Spark (Spark-1) STM32F407 board.

## Build

Open this folder in VS Code with the PlatformIO extension installed and select **PlatformIO > Build**, or run `pio run` from the project folder. The build uses STM32CubeF4 HAL and its bundled FreeRTOS kernel, GCC Cortex-M4F port, and heap_4 allocator.

The `black_f407zg` PlatformIO manifest, 16 MHz clock assumption, and ST-LINK settings are provisional. Verify the exact MCU, board revision, oscillator and clock setup, memory layout, startup files, and debugger against the assigned board before uploading. The default build leaves peripheral GPIO and buses unconfigured.

## Firmware starter

| Task | Period | Priority | Stack (words) | Current behavior |
| --- | --- | --- | --- | --- |
| Acquire | 2 s | 2 | 256 | Combines the latest completed probe cycles into a sensor snapshot |
| Control | 50 ms | 3 | 256 | Reads the shared snapshot and increments a debugger counter |
| Communicate | 5 s | 1 | 384 | Reads the shared snapshot for future MQTT publishing |

Each probe publishes its latest completed cycle to a one-entry queue. The acquisition task combines the two results, preserving their separate completion times and validity flags. Control and communications both peek at the combined queue, so neither consumes the other's data. Inspect `cargobob_control_snapshot`, `cargobob_telemetry_snapshot`, and `cargobob_boot_error` in the debugger. Use validity flags before reading the corresponding values. The default build has no sensor readings. The optional profile below exposes sensor diagnostics in the debugger. The Spark-1 profiles drive the red LED and buzzer for the opening test. The Wi-Fi profile adds MQTT publishing.

## Board inventory to verify

| Component from the brief | CargoBob use | Pending physical verification |
| --- | --- | --- |
| AHT10 | Temperature and relative humidity | Fitted part, bus instance, pins, and address |
| AP3216C | Light and proximity changes to flag a possible opening | Fitted part, bus instance, pins, and address |
| ICM20608 | Acceleration and gyroscope axes for impact, motion, and orientation | Fitted part, bus, pins, address or chip select, and installed axis orientation |
| Pushbuttons, LED/RGB, and buzzer | Acknowledge locally and indicate alarm state | GPIOs, active levels, and startup state |
| LCD, LED matrix, and IR receiver | Inspect for status or input use | Fitment, interfaces, pins, and driver availability |
| Wi-Fi and diagnostic serial | MQTT and bring-up logs | Module, interface, pins, and compatible drivers |
| RTC, SPI Flash, and microSD | Inspect for timestamps, settings, or buffering | Fitment, buses, pin assignments, and available media |

Record the schematic or board evidence and results for each item. Add a verified HAL/LL board layer before connecting actuators or initializing buses.

## Local opening alert bench test

Three trials with the board covered and uncovered gave these valid readings:

| Condition | Light raw | Proximity raw |
| --- | --- | --- |
| Covered | 0 | 112–134 |
| Uncovered | 52–54 | 0–12 |

The Spark-1 bench firmware starts in `WAITING_FOR_COVER`. Two distinct valid
optical samples with light below 25 and proximity above 60 arm the test.
Two consecutive valid samples with light at least 25 and proximity at most
60 trigger `OPENING_ALERT`. Covering the board again for two valid samples
clears the LED and rearms it. An invalid or ambiguous sample breaks the
confirmation streak. The same optical sample counts only once.

Watch `cargobob_opening_state` and the onboard red PF12 LED. The test uses
active-low LED logic, modeled on the contributor's startup output level.
Confirm LED polarity on the actual board during the first run. Automatic
arming and clearing are for the bench test. Remote commands are still pending.

An opening starts a repeating 2 kHz buzzer alarm with half a second
of sound followed by half a second of silence. The buzzer uses PB0
(TIM3 channel 3); TIM3 is reserved by this profile. The alarm stops when
two valid covered samples clear the opening alert. Keep the debugger
running to hear it. If it is silent, inspect
`cargobob_buzzer_ready` and `cargobob_opening_state`. Verify the buzzer on
the actual board.

Press the onboard **KEY_UP** button (PC5, active-low) to mute the buzzer
during the current opening alert. Hold it for about a quarter second during
the bench test so the firmware can register a stable press. Muting keeps
the opening state and LED indication active. Cover the board again to clear
the alert and rearm the buzzer for the next opening. In Watch, check
`cargobob_alarm_muted` after pressing KEY_UP.

## Planned data and control flow

The sensor task will read and validate all fitted sensors, sampling the IMU faster than the environmental sensors. Thresholds and persistence will be set from closed-box, open-box, stationary, and controlled-motion measurements. CargoBob will start disarmed with outputs off once the output driver is integrated. KEY_UP mutes the current alarm. New alarms after rearming can sound again.

The Wi-Fi profile publishes to `telemetry` and `status`. Remote control via `cmd/alarm` and `ack` remains planned. The intended commands are `arm`, `disarm`, and `mute`, with validation and an acknowledgment of the applied state.

An MQTT subscriber will validate telemetry and write timestamped measurements to InfluxDB. Use a reliable device timestamp when available or the ingestion receipt time with the device sequence and uptime preserved. Grafana will show temperature, humidity, light, proximity, motion, alarm events, connectivity, last received data, and requested versus applied output state.

## Wi-Fi and MQTT bring-up

The experimental `cargobob_spark1_wifi` profile uses the onboard RW007
through STM32 HAL SPI2. It uses the pinned lwIP 2.2.1 IPv4/DHCP and MQTT
client in the existing FreeRTOS communications task. Local sensing and
alarms retain their own tasks during retries. The regular
`cargobob_spark1_hw11` profile remains the standalone bench build.

1. Copy `include/network_config.example.h` to `include/network_config.h`.
   Fill in the 2.4 GHz WPA2-AES Wi-Fi credentials and the private broker's
   numeric IPv4 address, port, and optional broker credentials. Choose a
   unique client ID and topic root. The RW007 interface used here supports
   up to 31 password bytes. The local file is ignored by Git. With the
   example defaults, the Wi-Fi profile leaves networking idle.
2. Use a lab LAN and a broker reachable from that Wi-Fi network. The
   development MQTT transport is plaintext; keep it on a trusted private
   network. The board needs DHCP and the broker needs to listen on its LAN
   address. Use the broker's LAN address in the header.
3. Build the profile with `pio run -e cargobob_spark1_wifi`. The first
   build fetches the pinned lwIP dependency. Select this environment
   explicitly before uploading or debugging.
4. Subscribe with an MQTT client to the configured topic root followed by
   `/#`. The firmware attempts a publish every five seconds. Open, mute,
   and cover the box to exercise the status messages.

| Topic suffix | Payload |
| --- | --- |
| `telemetry` | Sequence, uptime and probe completion times in ms, temperature and humidity in hundredths, raw optical and motion readings, and validity flags. Ignore values whose validity flags are false. Divide the temperature and humidity fields by 100 for degrees Celsius and percent RH. |
| `status` | Retained online, armed, opening, and muted state. The broker's last will reports offline if it loses the connection. |

In the debugger, watch `cargobob_network_state`, `cargobob_mqtt_telemetry_sent`,
and `cargobob_mqtt_status_sent`. The counters show publishes accepted by the
local MQTT client. Verify arrival with a broker subscriber. If the connection
fails, use the network state to determine whether the failure is during
association, DHCP, or MQTT. Physical board and broker testing is still pending.

The SPI wiring comes from the
[Spark-1 MQTT board project](https://github.com/RT-Thread-Studio/sdk-bsp-stm32f407-spark/tree/4c284fc3efb2b4c64d16973b032bcab5518a4523/projects/05_iot_mqtt).
SPI2 uses PB13 for SCK, PC2 for MISO, and PC3 for MOSI. PF10 is Wi-Fi CS,
PG11 is INT/BUSY, and PG15 is reset. PB12 keeps the shared SPI NOR flash
deselected. The protocol implementation is based on the
[RW007 host driver](https://github.com/RT-Thread-packages/rw007/tree/94df57f856bc2e8661022a379aa1c3d6a3bc5149).
See `third_party` for license information.

## Verification to record

- Confirm the target and test a PlatformIO upload and scheduler execution.
- Exercise the sensors with controlled environmental, light, proximity, and motion changes. Record readings with units and timestamps.
- Verify local acknowledgement, at least two MQTT control actions, visible or audible output changes, and acknowledgements that report actual state. Include invalid commands and record command latency.
- Disconnect Wi-Fi or the broker and verify local responsiveness and recovery. Verify InfluxDB logging and Grafana history during a sustained run.
- Record test conditions, expected and observed results, pass/fail status, and hardware limitations in the project repository.

## Spark-1 HW1.1 sensor diagnostics

Adapted from the [RT-Spark firmware branch at commit 03def455](https://github.com/msyennna/rt-spark-edge-ai-consumer-product/tree/03def455632edebfbc782ec7682f83c1780c21d1). Its sensor test notes describe observations on the contributor's board. Confirm your MCU, board revision, pins, and fitted parts before uploading. The assignment lists AHT10, while the reference board notes identify AHT21. A shared address alone is insufficient to identify the fitted part.

Build this profile with `pio run -e cargobob_spark1_hw11`. It runs two additional priority-1 FreeRTOS tasks, each with a 384-word stack and a two-second diagnostic period. Error code 6 in `cargobob_boot_error` indicates probe queue or task creation failed. Probe readings feed the acquisition queue and are visible in the debugger. The Wi-Fi profile also publishes them.

| Sensor | Contributor's reference wiring | Debugger evidence and calibration status |
| --- | --- | --- |
| AHT21 | PE0 SCL, PE1 SDA, software I2C, address 0x38 | Check `g_aht_sample_valid` and `g_aht_crc_ok` before reading `g_aht_temperature_centi_c` and `g_aht_humidity_centi_pct`. Divide each by 100. The internal calibration flag was observed. Accuracy against a reference instrument remains unverified. |
| AP3216C | PF1 SCL, PF0 SDA, I2C2, address 0x1E | Check `g_ap3216c_sample_valid` and `g_ap3216c_ps_valid` before using raw light/proximity counts. The 60/120 proximity thresholds were for bench testing. Repeat near/away trials in the CargoBob enclosure before choosing alarm thresholds. |
| ICM20608 | PF1 SCL, PF0 SDA, I2C2, address 0x68 | Check `g_icm20608_whoami` for 0xAF and `g_imu_sample_valid` before using the raw `g_accel_*` and `g_gyro_*` values. No axis offsets or motion thresholds were validated. |

The diagnostic sample period is too slow to characterize brief impacts. Test the assigned board for repeatable samples and establish a faster IMU period before implementing impact alerts. Confirm redistribution terms with the contributor before publishing the adapted code.
