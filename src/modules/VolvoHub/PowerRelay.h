#pragma once
// The relay that powers the Volvo's headless ESP boards (connectors, light controllers), driven
// from VolvoHubVehicle::RELAY_GPIO. On for a window after each periodic wake, for on-demand
// requests (status, light commands), or held on by the "power on" command.
#include <stdint.h>

namespace VolvoHub
{
namespace PowerRelay
{

void begin();
void tick(uint32_t now);

// Keeps the relay on until at least now + ms
void wakeFor(uint32_t now, uint32_t ms, const char *reason);
// "power on [min]" / "power off": a hold overrides the schedule until it ends
void holdFor(uint32_t now, uint32_t ms);
void off(uint32_t now);

bool isOn();
uint32_t onSince();      // millis() when it last switched on
uint32_t offSince();     // millis() when it last switched off
uint32_t remainingMs(uint32_t now);
uint32_t nextWakeInMs(uint32_t now);
bool held();

// Periodic wake: every everyMin, for forMin (RAM only; back to the defaults on restart)
void setSchedule(uint32_t everyMin, uint32_t forMin);
uint32_t scheduleEveryMin();
uint32_t scheduleForMin();

} // namespace PowerRelay
} // namespace VolvoHub
