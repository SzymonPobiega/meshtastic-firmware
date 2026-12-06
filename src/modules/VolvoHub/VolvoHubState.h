#pragma once
// The Volvo's latest readings. Written by the ESP-NOW callback (Wi-Fi task), read by the module
// thread: always under stateMux, or through snapshot().
#include "../CarHub/CarHubContracts.h"
#include "VolvoHubVehicle.h"
#include <Arduino.h>

namespace VolvoHub
{

// One reading of a packet type: the packet as received and when (millis())
template <typename T> struct Reading {
    bool valid;
    uint32_t at;
    T value;
};

struct Tyre {
    bool valid;
    uint32_t at;
    uint32_t pressure; // Pa
    int16_t temp;      // centi-degrees
};

// Last ESP-NOW packet from a connector
struct Heard {
    bool ever;
    uint32_t at;
    uint32_t count;
};

struct State {
    Reading<Contracts::BmsPacket> battery;
    Reading<Contracts::CurrentPacket> current;
    Reading<Contracts::RedarcPacket> redarc;
    Reading<Contracts::PowerStationPacket> station;
    Reading<Contracts::GyroAnglePacket> attitude;
    Reading<Contracts::LightsStatusPacket> lights;     // interior (Shelly)
    Reading<Contracts::WorkLightsStatusPacket> work;   // exterior (work lights LilyGO)
    Tyre tyres[VolvoHubVehicle::TPMS_COUNT];
    Heard power, redarcConnector, gyro, tpms, shelly, worklights;
    uint32_t lastAnyAt; // last packet from any connector
    bool anyEver;
};

extern portMUX_TYPE stateMux;
extern State state;

State snapshot();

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

} // namespace VolvoHub
