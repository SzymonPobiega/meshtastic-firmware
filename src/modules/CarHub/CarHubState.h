#pragma once
// The car's latest readings. Written by the ESP-NOW callback (Wi-Fi task) and the BLE task,
// read by the module thread: always under stateMux, or through snapshot().
#include "CarHubContracts.h"
#include "CarHubVehicle.h"
#include <Arduino.h>

namespace CarHub
{

enum class Source : uint8_t { None, EspNow, Ble };

struct Battery {
    bool valid;
    Source source;
    uint32_t at; // millis() of the reading
    Contracts::BmsPacket value;
};

struct Attitude {
    bool valid;
    Source source;
    uint32_t at;
    int16_t roll;  // centi-degrees
    int16_t pitch; // centi-degrees
};

struct Tyre {
    bool valid;
    Source source;
    uint32_t at;
    uint32_t pressure; // Pa
    int16_t temp;      // centi-degrees
};

struct Heater {
    bool valid;
    uint32_t at;
    Contracts::HeaterPacket value;
};

// Last ESP-NOW packet from a connector; the ignition-powered ones only talk with the ignition on
struct Heard {
    bool ever;
    uint32_t at;
    uint32_t count;
};

struct State {
    Battery battery;
    Attitude attitude;
    Heater heater;
    Tyre tyres[CarHubVehicle::TPMS_COUNT];
    Heard bmsConnector, gyroConnector, tpmsConnector, heaterConnector;
};

extern portMUX_TYPE stateMux;
extern State state;

State snapshot();

// True if the connector sent something within windowMs
inline bool heardWithin(const Heard &h, uint32_t now, uint32_t windowMs)
{
    return h.ever && now - h.at < windowMs;
}

inline void markHeard(Heard &h, uint32_t now)
{
    h.ever = true;
    h.at = now;
    h.count++;
}

} // namespace CarHub
