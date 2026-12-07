# VolvoHub module

The Volvo camper's always-on gateway between its ESP-NOW boards and the Meshtastic mesh, so the camper can be checked and its lights switched from a phone (through a Meshtastic node) over LoRa. The car side is described in [VOLVO.md](https://github.com/SzymonPobiega/esp32-car/blob/master/VOLVO.md) of the esp32-car repo.

It runs on a LilyGO T3 V1.6.1 (ESP32-PICO-D4, SX1276, 868 MHz), alongside the rest of Meshtastic. It is the Volvo's counterpart of the Toyota's [CarHub](../CarHub/README.md), with one difference: it uses no BLE. The connectors in the Volvo sit behind a relay; the hub switches that relay on to get readings, instead of reading the sensors itself.

## What it does

- **Power relay** on GPIO 13 (HIGH = on, like the VolvoControlPanel's GPIO 6). On 1 minute after boot, then every 30 minutes for 3 minutes (`schedule` changes this until the next restart). `fresh` and light commands switch it on for 5 minutes; `wake` and `power on|off` switch it by hand.
- **ESP-NOW**, on the car's channel 1. Broadcasts it hears as they are: `BmsPacket`, `CurrentPacket`, `PowerStationPacket` (PowerConnector), `RedarcPacket` (RedarcConnector), `LightsStatusPacket` (Shelly connector), `WorkLightsStatusPacket` (work lights LilyGO). The TPMS and gyro connectors send to the VolvoMonitor by unicast, so they also send a copy to `Vehicle::CARHUB_MAC` (the T3's MAC, in the esp32-car repo's `Volvo.hpp`). Light commands go out as `LightsSwitchPacket` to the Shelly connector and `WorkLightsSwitchPacket` to the work lights LilyGO, resent every 4 s until the controller's status broadcast confirms them.
- **Text API**: direct messages to this node, answered with direct messages (below).
- **Alerts** to the admin nodes as direct messages: boards powered or unpowered by something else (ignition relay, control panel), no board answering a wake, house battery under 20 %.

Boards heard while the hub's relay has been off for 20 s are taken to be powered by the ignition or the control panel.

## Text API

Accepted only as PKI-encrypted direct messages from a node whose public key is one of this node's admin keys (`security.admin_key`). Anyone else gets "not authorized". Commands are case-insensitive.

| Command | Reply |
| --- | --- |
| `help` | The command list |
| `s`, `status` | Board power, battery, charger, attitude, tyres, lights: the last stored readings, each with its age, at once (the scheduled wakes keep them at most 30 min old). Never wakes the boards. The readings are kept in memory, so they are gone after a restart until the next wake |
| `fresh` | The same, with current readings: with readings older than 2 min it wakes the boards for 5 min and answers when the power and gyro connectors have reported (at most 75 s) |
| `bat` | Battery in detail, REDARC (DC in, solar, output), 24 V current sensor, R600 |
| `gyro`, `tyres`, `lights` | One line each |
| `light 1-4 on\|off` | Interior light zone (Shelly); the reply comes when the Shelly connector confirms |
| `work 1-4 on\|off` | Exterior work light; the reply comes when the LilyGO confirms |
| `wake [min]` | Boards on for 1-60 min (default 3) |
| `power on [min]`, `power off` | Holds the boards on for 1-720 min (default 60) / switches them off now |
| `schedule [every for]` | Shows or sets the periodic wake, in minutes (until restart) |
| `hub` | Uptime, memory, ESP-NOW counter, relay, schedule, when each board was last heard |
| `alerts on\|off` | Turns the alerts on / off (until the next restart) |
| `ha` | The status as key=value pairs for Home Assistant (below). Never wakes the boards |

Replies are split into messages of at most 120 characters, as on the CarHub.

### `ha`: machine-readable status

Three lines, `ha1`, `ha2`, `ha3`, of space-separated `key=value` pairs, packed into as few mesh messages as fit; a parser splits each message on whitespace and keeps every token with an `=`. Ages are in seconds; a missing value is `-`. Keys shared with the CarHub's `ha` mean the same. It answers from the cached readings at once and never wakes the boards. The Home Assistant package is `src/HomeAssistant/packages/volvo_hub.yaml` in the esp32-car repo.

| Line | Key | Value |
| --- | --- | --- |
| `ha1` | `ign` | `1` if the boards are powered by something other than the hub (ignition relay, control panel) |
| | `pw` | Board power: `off`, `woken` (the hub's timed relay), `held` (`power on`), `ext` (as `ign`) |
| | `v`, `a`, `soc`, `bt`, `ba` | House battery volts, amps (negative = discharging), state of charge %, temperature °C, age |
| | `p`, `r`, `ga` | Pitch and roll in degrees, their age |
| `ha2` | `cs` | REDARC stage number (0 not charging, 3 boost, 4 absorption, 7 float, ...: see `RedarcPacket`) |
| | `cv`, `ca` | REDARC output volts, amps |
| | `da`, `sa`, `ra` | REDARC DC input (alternator) amps, solar amps, age of the reading |
| | `xa`, `xv` | 24 V side current sensor amps, volts |
| | `li`, `lia` | Interior zones on, as a bitmask (1 = zone 1, 2 = zone 2, 4 = zone 3, 8 = zone 4), age |
| | `lo`, `loa` | Exterior work lights on, same bitmask, age |
| `ha3` | `fl`, `fr`, `ml`, `mr`, `rl`, `rr` | Tyre pressures in bar (front, mid, rear axle) |
| | `ta` | Age of the oldest tyre reading |

```
ha1 ign=0 pw=off v=13.28 a=-0.92 soc=93 bt=1.0 ba=420 p=1.2 r=-0.4 ga=430
ha2 cs=0 cv=13.30 ca=0.00 da=0.00 sa=0.00 ra=425 xa=- xv=- li=5 lo=0 lia=428 loa=431
ha3 fl=1.63 fr=1.66 ml=1.70 mr=1.68 rl=1.75 rr=1.67 ta=900
```

## Build

PlatformIO, from PowerShell (ESP-IDF refuses to build from Git Bash / MSYS):

```powershell
pio run -e tlora-v2-1-1_6-volvohub -t upload --upload-port COM3
```

`tlora-v2-1-1_6-volvohub` is the stock T3 build plus `-D VOLVOHUB`, which also changes two things in `src/platform/esp32/main-esp32.cpp`:

- **Meshtastic's Bluetooth (the phone link) is off** and its memory is released to the heap. The T3 has no PSRAM: with both NimBLE and Wi-Fi (ESP-NOW) started, NimBLE aborts at init for lack of memory (seen 2026-12-06, a reboot loop). Configure the node over USB (`meshtastic --port COMx ...`) or remotely from an admin node; reach it from a phone over LoRa through another node.
- **Meshtastic's Wi-Fi must stay off**: ESP-NOW uses the radio on the car's fixed channel.

The vehicle profile (relay pin, light controller MACs, TPMS IDs) is in `VolvoHubVehicle.h`; the packet layouts come from `../CarHub/CarHubContracts.h`, a copy of `src/Shared/Contracts.hpp` from the esp32-car repo. Keep both in sync with that repo.

## Wiring

T3 GPIO 13 drives the relay module's input. GPIO 13 is also the T3's SD slot chip select: keep the slot empty. Until the module starts (about a second after power-up) the pin floats, so give the relay input a pull-down if it must stay off during boot.

On the bench, `src/RelayProbe` in the esp32-car repo stands in for the relay: a spare ESP32 that logs its GPIO 34 (wired to the T3's GPIO 13, common ground).

## Setup

```powershell
meshtastic --port COM3 --set lora.region EU_868
meshtastic --port COM3 --set-owner "Volvo" --set-owner-short "VOLV"
# the phone's node: its public key, from the app or `meshtastic --info` on that node
meshtastic --port COM3 --set security.admin_key base64:<public key>
```

Settings made from the app over Bluetooth before this firmware went on (region, owner) are kept: the upload only replaces the app image.
