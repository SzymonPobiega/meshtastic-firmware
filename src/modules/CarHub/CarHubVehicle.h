#pragma once
// Vehicle profile of the CarHub module, chosen with -D CARHUB_VEHICLE_<NAME>. Values copied from
// github.com/SzymonPobiega/esp32-car, src/Shared/Vehicles/<Name>.hpp (keep in sync).
#include <stdint.h>

namespace CarHubVehicle
{
#if defined(CARHUB_VEHICLE_TOYOTA)

inline constexpr const char *NAME = "Toyota";

// The car's ESP-NOW network (Shared/ModemProtocol.hpp ESPNOW_CHANNEL)
inline constexpr uint8_t ESPNOW_CHANNEL = 1;

// Always powered: receives HeaterCommandPackets from the CarHub
#ifdef CARHUB_BENCH // the bench rig (a spare ESP32) stands in for the heater connector and the BMS
inline constexpr uint8_t HEATER_CONNECTOR_MAC[] = {0x38, 0x3E, 0x51, 0x59, 0x1D, 0xF0};
#else
inline constexpr uint8_t HEATER_CONNECTOR_MAC[] = {0xD4, 0xE9, 0xF4, 0xE6, 0xCC, 0x90};
#endif

// BLE sensors, read directly while their (ignition-powered) connectors are off
#ifdef CARHUB_BENCH
inline constexpr const char *BMS_BLE_MAC = "38:3e:51:59:1d:f2";
#else
inline constexpr const char *BMS_BLE_MAC = "A5:C2:37:2B:DC:A1"; // JBD BMS, public address
#endif
inline constexpr const char *GYRO_BLE_MAC = "db:dd:a8:10:0b:fa"; // WitMotion WT901BLE68, random address

// TPMS sensor IDs and their wheels, in the dashboard's gauge order
inline constexpr uint32_t TPMS_SENSORS[] = {7549971, 1126691, 14554163, 4592707};
inline constexpr const char *TPMS_WHEELS[] = {"FL", "FR", "RL", "RR"};

#else
#error "CarHub: define the vehicle, e.g. -D CARHUB_VEHICLE_TOYOTA"
#endif

inline constexpr int TPMS_COUNT = sizeof(TPMS_SENSORS) / sizeof(TPMS_SENSORS[0]);
static_assert(sizeof(TPMS_WHEELS) / sizeof(TPMS_WHEELS[0]) == TPMS_COUNT, "one wheel name per TPMS sensor");
} // namespace CarHubVehicle
