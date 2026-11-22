#pragma once
// ESP-NOW side of the CarHub: receives the connectors' packets into the state table and sends
// heater commands. Runs on the ESP32's Wi-Fi radio, so Meshtastic's own Wi-Fi must stay off.
#include "CarHubContracts.h"

namespace CarHub
{
namespace EspNowLink
{

// Wi-Fi STA on the car's ESP-NOW channel; call after BleWorker::begin() (BLE needs the larger
// contiguous memory block, so it starts first)
bool begin();

bool sendHeaterCommand(const Contracts::HeaterCommandPacket &cmd);

uint32_t packetsReceived();

} // namespace EspNowLink
} // namespace CarHub
