# CargoBob

CargoBob is a BCA182 Project 2 starter for monitoring cargo condition and tampering on the RT-Spark (Spark-1) STM32F407 board.

## Build

Open this folder in VS Code with the PlatformIO extension installed and select **PlatformIO > Build**, or run `pio run` from the project folder. The build uses STM32CubeF4 HAL and its bundled FreeRTOS kernel, GCC Cortex-M4F port, and heap_4 allocator.

The `black_f407zg` PlatformIO manifest, 16 MHz clock assumption, and ST-LINK settings are provisional. Verify the exact MCU, board revision, oscillator and clock setup, memory layout, startup files, and debugger against the assigned board before uploading. The default build leaves peripheral GPIO and buses unconfigured.

## Firmware starter

| Task | Period | Priority | Stack (words) | Current behavior |
| --- | --- | --- | --- | --- |
| Acquire | 2 s | 2 | 256 | Places an unconfigured status, sample sequence, and uptime in a one-entry queue |
| Control | 50 ms | 3 | 256 | Increments a debugger counter for scheduler bring-up |
| Communicate | 5 s | 1 | 384 | Moves the newest acquisition status to a debugger variable |

The one-entry queue keeps acquisition independent of the communications rate. Inspect `cargobob_last_status`, `cargobob_control_cycles`, and `cargobob_boot_error` in the debugger once the target is verified. The default build has no sensor readings. The optional profile below exposes sensor diagnostics in the debugger. Actuator control and networking are pending.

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

## Planned data and control flow

The sensor task will read and validate all fitted sensors, sampling the IMU faster than the environmental sensors. Thresholds and persistence will be set from closed-box, open-box, stationary, and controlled-motion measurements. CargoBob will start disarmed with outputs off once the output driver is integrated. A local button will acknowledge and mute the current alarm. New alarms after rearming can sound again.

Use the topic prefix `bca182/<group-id>/cargobob/<device-id>` with `telemetry`, `status`, `cmd/alarm`, and `ack` suffixes. The planned commands are `arm`, `disarm`, and `mute`. Validate the command ID and action, reject malformed commands, and acknowledge the actual applied mode and output state. Keep credentials local and scope broker permissions to the assigned device.

An MQTT subscriber will validate telemetry and write timestamped measurements to InfluxDB. Use a reliable device timestamp when available or the ingestion receipt time with the device sequence and uptime preserved. Grafana will show temperature, humidity, light, proximity, motion, alarm events, connectivity, last received data, and requested versus applied output state.

## Verification to record

- Confirm the target and test a PlatformIO upload and scheduler execution.
- Exercise the sensors with controlled environmental, light, proximity, and motion changes. Record readings with units and timestamps.
- Verify local acknowledgement, at least two MQTT control actions, visible or audible output changes, and acknowledgements that report actual state. Include invalid commands and record command latency.
- Disconnect Wi-Fi or the broker and verify local responsiveness and recovery. Verify InfluxDB logging and Grafana history during a sustained run.
- Record test conditions, expected and observed results, pass/fail status, and hardware limitations in the project repository.

## Spark-1 HW1.1 sensor diagnostics

Adapted from the [RT-Spark firmware branch at commit 03def455](https://github.com/msyennna/rt-spark-edge-ai-consumer-product/tree/03def455632edebfbc782ec7682f83c1780c21d1). Its sensor test notes describe observations on the contributor's board. Confirm your MCU, board revision, pins, and fitted parts before uploading. The assignment lists AHT10, while the reference board notes identify AHT21. A shared address alone is insufficient to identify the fitted part.

Build this profile with `pio run -e cargobob_spark1_hw11`. It runs two additional priority-1 FreeRTOS tasks, each with a 384-word stack and a two-second diagnostic period. Error code 6 in `cargobob_boot_error` indicates probe task creation failed. Probe readings remain debugger diagnostics until they are connected to CargoBob's acquisition and alarm logic.

| Sensor | Contributor's reference wiring | Debugger evidence and calibration status |
| --- | --- | --- |
| AHT21 | PE0 SCL, PE1 SDA, software I2C, address 0x38 | Check `g_aht_sample_valid` and `g_aht_crc_ok` before reading `g_aht_temperature_centi_c` and `g_aht_humidity_centi_pct`. Divide each by 100. The internal calibration flag was observed. Accuracy against a reference instrument remains unverified. |
| AP3216C | PF1 SCL, PF0 SDA, I2C2, address 0x1E | Check `g_ap3216c_sample_valid` and `g_ap3216c_ps_valid` before using raw light/proximity counts. The 60/120 proximity thresholds were for bench testing. Repeat near/away trials in the CargoBob enclosure before choosing alarm thresholds. |
| ICM20608 | PF1 SCL, PF0 SDA, I2C2, address 0x68 | Check `g_icm20608_whoami` for 0xAF and `g_imu_sample_valid` before using the raw `g_accel_*` and `g_gyro_*` values. No axis offsets or motion thresholds were validated. |

The diagnostic sample period is too slow to characterize brief impacts. Test the assigned board for repeatable samples and establish a faster IMU period before implementing impact alerts. Confirm redistribution terms with the contributor before publishing the adapted code.
