#include "configuration.h"
#ifdef VOLVOHUB
#include "PowerRelay.h"
#include "VolvoHubVehicle.h"
#include <Arduino.h>

namespace VolvoHub
{
namespace PowerRelay
{

static const uint32_t FIRST_WAKE_MS = 60 * 1000; // after boot, so a fresh hub has readings soon
static const uint32_t MINUTE = 60 * 1000;

static uint32_t everyMin = 30, forMin = 3;
static bool on = false, isHeld = false;
static uint32_t until = 0, nextWake = FIRST_WAKE_MS;
static uint32_t lastOn = 0, lastOff = 0;

// Wrap-safe "a is at or after b"
static bool reached(uint32_t a, uint32_t b)
{
    return (int32_t)(a - b) >= 0;
}

static void drive(bool value, uint32_t now, const char *reason)
{
    if (value == on)
        return;
    on = value;
    digitalWrite(VolvoHubVehicle::RELAY_GPIO, value ? HIGH : LOW);
    if (value)
        lastOn = now;
    else
        lastOff = now;
    LOG_INFO("VolvoHub: relay %s (%s)", value ? "ON" : "off", reason);
}

void begin()
{
    pinMode(VolvoHubVehicle::RELAY_GPIO, OUTPUT);
    digitalWrite(VolvoHubVehicle::RELAY_GPIO, LOW);
    on = false;
    nextWake = millis() + FIRST_WAKE_MS;
}

void tick(uint32_t now)
{
    if (reached(now, nextWake)) {
        nextWake = now + everyMin * MINUTE;
        wakeFor(now, forMin * MINUTE, "scheduled wake");
    }
    if (on && reached(now, until)) {
        isHeld = false;
        drive(false, now, "window over");
    }
}

void wakeFor(uint32_t now, uint32_t ms, const char *reason)
{
    uint32_t end = now + ms;
    if (!on || reached(end, until))
        until = end;
    drive(true, now, reason);
}

void holdFor(uint32_t now, uint32_t ms)
{
    isHeld = true;
    until = now + ms;
    drive(true, now, "power on command");
}

void off(uint32_t now)
{
    isHeld = false;
    until = now;
    drive(false, now, "power off command");
}

bool isOn()
{
    return on;
}

uint32_t onSince()
{
    return lastOn;
}

uint32_t offSince()
{
    return lastOff;
}

uint32_t remainingMs(uint32_t now)
{
    return on && !reached(now, until) ? until - now : 0;
}

uint32_t nextWakeInMs(uint32_t now)
{
    return reached(now, nextWake) ? 0 : nextWake - now;
}

bool held()
{
    return isHeld;
}

void setSchedule(uint32_t every, uint32_t forM)
{
    everyMin = every;
    forMin = forM;
    nextWake = millis() + everyMin * MINUTE;
}

uint32_t scheduleEveryMin()
{
    return everyMin;
}

uint32_t scheduleForMin()
{
    return forMin;
}

} // namespace PowerRelay
} // namespace VolvoHub
#endif
