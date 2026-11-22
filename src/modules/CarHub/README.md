# CarHub module

The car's always-on gateway between its ESP-NOW connectors and BLE sensors and the Meshtastic mesh, so the car can be checked and controlled from a phone (through a Meshtastic node such as a RAK WisMesh Tag) or Home Assistant, over LoRa. The car side is described in [TOYOTA.md](https://github.com/SzymonPobiega/Tpms/blob/master/TOYOTA.md) of the Tpms repo.

It runs on a LilyGO T-Beam (ESP32, 868 MHz), alongside the rest of Meshtastic.

## What it does

- **ESP-NOW.** Receives the connectors' packets (`BmsPacket`, `GyroAnglePacket`, `TpmsPacket`, `HeaterPacket`), which they send it as a copy of what goes to the dashboard. Sends `HeaterCommandPacket`s to the heater connector.
- **BLE, while the ignition is off.** The BMS, gyro and TPMS connectors are on ignition power, so with the ignition off the module reads the sensors itself: the JBD BMS every minute, the WT901 gyro every 10 minutes (it runs on its own battery), and a 3-minute TPMS scan every hour. It never touches a sensor whose connector it heard in the last 30 s (5 min for TPMS), and holds each connection only for one reading, so a connector that starts with the ignition gets its sensor on its next retry. The BLE work runs in its own FreeRTOS task, so slow connects don't stall Meshtastic.
- **Text API.** Direct messages to this node, answered with direct messages (below).
- **Alerts** to the admin nodes as direct messages: ignition on / off, heater started / stopped / error, heater connector silent, morning run started / skipped / failed, house battery under 20 %.

## Text API

Accepted only as PKI-encrypted direct messages from a node whose public key is one of this node's admin keys (`security.admin_key`), so the sender is authenticated. Anyone else gets "not authorized". Commands are case-insensitive.

| Command | Reply |
| --- | --- |
| `help` | The command list |
| `s`, `status` | Ignition, battery, heater, attitude, tyres, GPS position, each with its age |
| `bat` | House battery in detail (Ah, temperature, source) |
| `heat` | Heater state, setting, voltage, temperatures, morning run and the connector's clock |
| `heat on`, `heat off` | Starts / stops the heater; the reply comes when the connector confirms |
| `heat level 1-6`, `heat temp 5-35` | Switches the mode if needed and steps the setting until the heater reports it |
| `morning HH:MM`, `morning on`, `morning off` | Morning run time / arming (the connector runs it) |
| `gyro` | Pitch and roll |
| `tyres` | Pressures by wheel; `tyres scan` starts a TPMS scan now (ignition off) |
| `pos` | GPS position with a map link |
| `hub` | Uptime, memory, ESP-NOW and BLE counters, when each connector was last heard, the last BLE error |
| `alerts on`, `alerts off` | Turns the alerts on / off (until the next restart) |

Every value carries its age (`now`, `45s`, `12m`, `3h`), so stale readings are obvious. Replies are split into messages of at most 120 characters: on the bench, single long messages (over 1.5 s on air) were sometimes lost.

## Build

PlatformIO, from PowerShell (ESP-IDF refuses to build from Git Bash / MSYS):

```powershell
pio run -e tbeam-carhub-toyota -t upload --upload-port COM30
```

| Environment | Use |
| --- | --- |
| `tbeam-carhub-toyota` | The Toyota |
| `tbeam-carhub-toyota-bench` | Desk testing: the heater connector and the BMS are replaced by a spare ESP32 running the bench rig, `src/CarHubRig` in the Tpms repo |

`carhub_base` in `variants/esp32/tbeam/platformio.ini` differs from the stock `tbeam` build in four ways, all needed:

- **BLE central and observer roles on** (`CONFIG_BT_NIMBLE_ROLE_CENTRAL`, `..._OBSERVER`, 3 connections). Stock Meshtastic compiles them out.
- **PSRAM on** (`CONFIG_SPIRAM_BOOT_INIT` and friends). The stock T-Beam build leaves the board's 4 MB PSRAM unused; without it only one of BLE and Wi-Fi fits in internal RAM.
- **Meshtastic's own Bluetooth (the phone link) off**: `setBluetoothEnable()` is a no-op under `CARHUB`, and the BLE memory is not released (`main-esp32.cpp`). Starting both crashes NimBLE. Configure the node over USB (`meshtastic --port COMx ...`).
- **Meshtastic's Wi-Fi must stay off**: ESP-NOW uses the radio on the car's fixed channel.

The vehicle profile (connector and sensor addresses, TPMS IDs) is in `CarHubVehicle.h`; the packet layouts in `CarHubContracts.h` are a copy of `src/Shared/Contracts.hpp` from the Tpms repo. Keep both in sync with that repo.

## Setup

```powershell
meshtastic --port COM30 --set lora.region EU_868
meshtastic --port COM30 --set-owner "Toyota" --set-owner-short "TOYO"
# the phone's node (e.g. the WisMesh Tag): its public key, from the app or `meshtastic --info` on that node
meshtastic --port COM30 --set security.admin_key base64:<public key>
```

Opening the T-Beam's USB serial port resets it.
