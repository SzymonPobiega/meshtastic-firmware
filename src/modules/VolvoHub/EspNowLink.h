#pragma once
// ESP-NOW side of the VolvoHub: receives the connectors' packets into the state table and sends
// light commands. Runs on the ESP32's Wi-Fi radio, so Meshtastic's own Wi-Fi must stay off.
#include <stdint.h>

namespace VolvoHub
{
namespace EspNowLink
{

// Wi-Fi STA on the car's ESP-NOW channel
bool begin();

// zone / input 1-4
bool sendInteriorLight(int zone, bool on);
bool sendExteriorLight(int input, bool on);

uint32_t packetsReceived();

} // namespace EspNowLink
} // namespace VolvoHub
