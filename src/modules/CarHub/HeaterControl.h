#pragma once
// Heater commands over ESP-NOW, the same HeaterCommandPackets the dashboard sends. One operation
// at a time; each command is resent until the connector acknowledges its seq in HeaterPacket.
// CarHub seqs are negative, so they never repeat the dashboard's last (positive) one, which
// the connector would ignore as a duplicate.
//
// The HCalory heater only has "up" and "down" for its setting, so setSetting() switches the mode
// if needed and then steps until the reported setting matches.
#include <Arduino.h>

namespace CarHub
{
namespace HeaterControl
{

// Called from tick() when an operation ends; text is the reply for the requester
typedef void (*DoneFn)(uint32_t requester, bool ok, const char *text);
void onDone(DoneFn fn);

bool busy();

// HEATER_CMD_* with its argument; false if another operation is running
bool start(int16_t command, int16_t arg, uint32_t requester);

// mode HEATER_MODE_LEVEL (target 1-6) or HEATER_MODE_THERMOSTAT (target deg C)
bool setSetting(int16_t mode, int16_t target, uint32_t requester);

void tick(uint32_t now);

} // namespace HeaterControl
} // namespace CarHub
