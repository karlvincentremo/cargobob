# CargoBob

CargoBob is a BCA182 Project 2 prototype that monitors a package using the
onboard sensors of the RT-Spark Spark-1 HW1.1 STM32F407 board. It detects
possible box openings, sounds a local alarm, and streams cargo conditions
and handling data to Grafana.

## What works

- Temperature and relative humidity from the AHT21.
- Package opening detection using the AP3216C light and proximity sensor.
- Rotation activity and estimated tilt from level using the ICM20608.
- Repeating buzzer alarm, local mute with **KEY_UP**, and remote MQTT
  commands with acknowledgments from the board.
- Live telemetry and alarm history through **CargoBob → MQTT → InfluxDB → Grafana**.
- Automatic recovery after broker interruption or a reset of the onboard
  Wi-Fi module. Local sensing and alarm control continue during reconnection.

## Build and upload

Open the project in VS Code with PlatformIO, or run the commands from
the project folder with PlatformIO Core on your path.

| Environment | Use |
| --- | --- |
| `cargobob_f407zg` | Generic STM32F407 build with board-specific I/O disabled |
| `cargobob_spark1_hw11` | Spark-1 sensors, local alarm, and debugger inspection |
| `cargobob_spark1_wifi` | Spark-1 sensors, local alarm, Wi-Fi, and MQTT control |

```powershell
pio run -e cargobob_spark1_wifi
pio run -e cargobob_spark1_wifi -t upload
```

Use a USB data cable connected to **USB DBG** for onboard ST-LINK upload.
The Spark-1 profiles use the provisional `black_f407zg` manifest with the
16 MHz clock assumed by this build. Confirm the target and pinout before
using the firmware on a different board revision.

### Configure Wi-Fi and MQTT

1. Copy `include/network_config.example.h` to `include/network_config.h`.
   Enter the 2.4 GHz WPA2-AES network, Wi-Fi password, private broker IPv4
   address, and broker credentials. Choose a unique client ID and topic
   root. The RW007 host interface here supports a Wi-Fi password of up to
   31 bytes. Networking stays idle with the blank template.
2. Start an authenticated MQTT broker reachable from the board. Allow the
   device account to publish telemetry, status, and acknowledgments and
   subscribe to commands. Give command publishing to the operator account
   and reject retained commands at the broker. Use a trusted lab LAN for
   this plaintext MQTT connection.
3. Build and upload the Wi-Fi profile. Subscribe to `<topic-root>/#` to
   inspect live readings. If the board cannot reach a PC-hosted broker,
   check that both devices are on the same Wi-Fi and the broker is bound to
   the PC address used in the header.

The filled-in header is ignored by Git. Keep broker passwords, database
tokens, and recorded telemetry in your local setup.

## Alarm and MQTT control

At power-up the board waits for the cover. Two distinct valid optical
samples with light below 25 and proximity above 60 arm detection.
Two consecutive valid samples trigger the alert when proximity is at most
20, or when light is at least 25 and proximity is at most 60. The proximity-only
condition handles an opening in a dark room. The thresholds are raw counts
tuned for the prototype enclosure.

To test, cover the board for about six seconds, then uncover it and listen
for repeating beeps. Hold **KEY_UP** briefly to silence the current opening
while the alert stays active. Re-covering clears the alert and rearms it.

| Topic suffix | Purpose |
| --- | --- |
| `telemetry` | Sample sequence, board uptime, sensor completion times, readings, and validity flags. The Wi-Fi firmware attempts a publish every five seconds. |
| `status` | Retained online, alarm mode, armed, opening, muted, and buzzer-enabled state. The broker last will reports the device offline after a lost connection. |
| `cmd/alarm` | Publish a request ID followed by one space and `arm`, `disarm`, or `mute`. Use QoS 1 without retain and a unique ID of 1–36 ASCII letters, digits, hyphens, or underscores. |
| `ack` | Board response with `id`, `requested`, `accepted`, `result`, `state`, `armed`, `opening`, `muted`, and `buzzer_enabled`. Match the request ID to confirm the action. |

For example, send `demo-01 disarm` to `<topic-root>/cmd/alarm`.
Disarm clears the alert and disables automatic rearming. Arm enables
detection again, starting with cover confirmation if disarmed. Mute is
accepted during an active alert.

## InfluxDB and Grafana

The local MQTT reader uses the PC's receipt time for InfluxDB timestamps
and keeps board uptime and sample sequence as fields. Start the broker
and InfluxDB first, then start the MQTT reader and Grafana. The dashboard
uses a read-only token scoped to the CargoBob bucket.

| Measurement | Data |
| --- | --- |
| `cargo_telemetry` | Temperature in °C, relative humidity in %, light and proximity counts, accelerometer and gyroscope axes, and rotation magnitude |
| `cargo_status` | Device connection and alarm state |
| `cargo_command` | Requested command, board result and resulting state, and whether the buzzer is enabled |

The dashboard shows fresh readings, armed and alarm status, tilt in
degrees, rotation activity, and recent remote commands with the actual
board response. Tilt is estimated from the accelerometer relative to the
board's face-up position. Motion can temporarily affect that estimate.
The local broker, ingestion, database, and dashboard installations are
maintained separately from this firmware repository.

## Firmware and hardware

CargoBob uses STM32CubeF4 HAL and FreeRTOS with PlatformIO. The sensor
tasks publish complete samples and validity flags to one-entry queues.
Acquisition combines them, and both control and communications can read
the latest snapshot. The communications task owns lwIP and forwards
commands to control through a separate queue.

| Task | Timing | Priority | Stack (words) |
| --- | --- | ---: | ---: |
| AHT21 and I2C2 probes | 2 s | 1 each | 384 each |
| Acquire | 2 s | 2 | 256 |
| Control | 50 ms | 3 | 256 |
| Communicate | 10 ms poll in the Wi-Fi profile, 5 s telemetry interval | 1 | 1536 Wi-Fi, 384 bench |

| Hardware | Use and verification |
| --- | --- |
| AHT21 | Temperature and humidity verified on the assigned board. Software I2C on PE0/PE1, address `0x38`. The brief lists AHT10. The Spark-1 HW1.1 reference and tested driver use AHT21. |
| AP3216C | Ambient light and proximity verified. I2C2 on PF1/PF0, address `0x1E`. |
| ICM20608 | Acceleration, rotation, and tilt verified. Same I2C2 bus, address `0x68`. The current sample period is suited to deliberate handling tests. Brief impacts would need faster sampling. |
| KEY_UP and buzzer | Local mute and repeating alarm verified. PC5 is the active-low button. PB0 uses TIM3 channel 3 for the buzzer. |
| Red LED | Firmware drives PF12 during the alert. Its physical behavior and assumed active-low polarity still need a separate check. |
| RW007 Wi-Fi | SPI2 uses PB13 for SCK, PC2 for MISO, and PC3 for MOSI. PF10 selects the module, PG11 is INT/BUSY, and PG15 resets the module. PB12 keeps shared SPI flash deselected. |
| LCD, LED matrix, IR, RTC, SPI flash, and microSD | The final board inventory and any relevant fitment or usage checks remain to be recorded. |

For bring-up, inspect `cargobob_boot_error`, `cargobob_control_snapshot`,
`cargobob_network_state`, and `cargobob_mqtt_telemetry_sent` in the debugger.
Verify MQTT delivery with a subscriber, then confirm it reaches Grafana.

## Verification status

Hardware tests covered all three sensors, the local alarm and mute button,
remote arm and disarm acknowledgments, remote mute during an opening,
rejection of invalid commands, broker access restrictions, and telemetry
recovery after broker and Wi-Fi module interruptions. Grafana showed the
change during rotation and a return toward level after tilting.

Remaining submission checks are a sustained run, active-alarm remote
disarm, separate red LED verification, and final hardware inventory and
demo evidence.

## References

- [RT-Spark sensor code and diagnostic notes](https://github.com/msyennna/rt-spark-edge-ai-consumer-product/tree/03def455632edebfbc782ec7682f83c1780c21d1)
- [Spark-1 MQTT board example](https://github.com/RT-Thread-Studio/sdk-bsp-stm32f407-spark/tree/4c284fc3efb2b4c64d16973b032bcab5518a4523/projects/05_iot_mqtt)
- [RW007 host driver](https://github.com/RT-Thread-packages/rw007/tree/94df57f856bc2e8661022a379aa1c3d6a3bc5149)
- [Third-party license files](third_party)
