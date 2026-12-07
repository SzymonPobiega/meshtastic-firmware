#pragma once
// The Volvo's profile for the VolvoHub module. Values copied from github.com/SzymonPobiega/esp32-car,
// src/Shared/Vehicles/Volvo.hpp (keep in sync).
#include <stdint.h>

namespace VolvoHubVehicle
{

inline constexpr const char *NAME = "Volvo";

// The car's ESP-NOW network (Shared/ModemProtocol.hpp ESPNOW_CHANNEL)
inline constexpr uint8_t ESPNOW_CHANNEL = 1;

// Drives the relay that powers the headless ESP boards (HIGH = on, as on the VolvoControlPanel).
// T3 V1.6.1: GPIO 13 is the SD slot's CS line, unused by Meshtastic; keep the slot empty.
inline constexpr int RELAY_GPIO = 13;

// Commands go to these (unicast); their status comes back as broadcasts
inline constexpr uint8_t SHELLY_BRIDGE_MAC[] = {0xD4, 0xE9, 0xF4, 0xA8, 0x7E, 0x34};    // interior lights
inline constexpr uint8_t LILYGO_WORKLIGHT_MAC[] = {0xE0, 0x8C, 0xFE, 0x75, 0xDA, 0x54}; // exterior lights

// TPMS sensor IDs in the dashboard's gauge order, and their wheels (three axles)
inline constexpr uint32_t TPMS_SENSORS[] = {8924691, 9580339, 9449267, 6499363, 14692163, 2240579};
inline constexpr const char *TPMS_WHEELS[] = {"FL", "FR", "ML", "MR", "RL", "RR"};

inline constexpr int TPMS_COUNT = sizeof(TPMS_SENSORS) / sizeof(TPMS_SENSORS[0]);
static_assert(sizeof(TPMS_WHEELS) / sizeof(TPMS_WHEELS[0]) == TPMS_COUNT, "one wheel name per TPMS sensor");

} // namespace VolvoHubVehicle
