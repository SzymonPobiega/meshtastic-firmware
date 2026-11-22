#include "configuration.h"
#ifdef CARHUB
#include "HeaterControl.h"
#include "CarHubState.h"
#include "EspNowLink.h"

namespace CarHub
{
namespace HeaterControl
{

using namespace Contracts;

static const uint32_t RESEND_MS = 1500;
static const int MAX_SENDS = 5;
static const uint32_t SETTLE_MS = 4000; // the next status reports a changed setting / mode
static const int MAX_STEPS = 25;

enum class Phase : uint8_t { Idle, Sending, Settling };

static DoneFn doneFn = nullptr;
static int16_t nextSeq = -1;

// The operation
static bool setting = false; // false: a single command
static int16_t targetMode = 0, targetValue = 0;
static uint32_t requester = 0;
static int steps = 0;

// The command in flight
static Phase phase = Phase::Idle;
static HeaterCommandPacket packet;
static uint32_t sentAt = 0, settleFrom = 0;
static int sends = 0;
static int16_t settleBaseline = 0;

static void finish(bool ok, const char *text)
{
    phase = Phase::Idle;
    setting = false;
    LOG_INFO("CarHub heater: %s", text);
    if (doneFn)
        doneFn(requester, ok, text);
}

static void send(int16_t command, int16_t arg, uint32_t now)
{
    packet = {TYPE_HEATER_COMMAND, nextSeq, command, arg};
    nextSeq = nextSeq <= -30000 ? -1 : nextSeq - 1;
    sends = 0;
    phase = Phase::Sending;
    sentAt = now - RESEND_MS; // sends at once
}

void onDone(DoneFn fn)
{
    doneFn = fn;
}

bool busy()
{
    return phase != Phase::Idle;
}

bool start(int16_t command, int16_t arg, uint32_t who)
{
    if (busy())
        return false;
    requester = who;
    setting = false;
    send(command, arg, millis());
    return true;
}

bool setSetting(int16_t mode, int16_t target, uint32_t who)
{
    if (busy())
        return false;
    requester = who;
    setting = true;
    targetMode = mode;
    targetValue = target;
    steps = 0;
    phase = Phase::Settling; // decides the first step from the current status
    settleFrom = 0;
    return true;
}

static const char *ackText(int16_t result)
{
    switch (result) {
    case HEATER_ACK_NO_LINK:
        return "heater not connected";
    case HEATER_ACK_FAILED:
        return "heater rejected the command";
    default:
        return "unknown result";
    }
}

// Picks the next command of a setSetting() operation, or finishes it
static void nextStep(const Heater &h, uint32_t now)
{
    const HeaterPacket &v = h.value;
    char text[80];
    if (!h.valid || v.link != HEATER_LINK_OK) {
        finish(false, "Heater not connected");
        return;
    }
    if (v.mode != targetMode) {
        if (steps++ >= MAX_STEPS) {
            finish(false, "Heater: mode did not change");
            return;
        }
        send(targetMode == HEATER_MODE_LEVEL ? HEATER_CMD_MODE_LEVEL : HEATER_CMD_MODE_THERMOSTAT, 0, now);
        settleBaseline = v.mode;
        return;
    }
    if (v.setting == targetValue) {
        snprintf(text, sizeof(text), "OK: heater %s %d%s", targetMode == HEATER_MODE_LEVEL ? "level" : "thermostat",
                 targetValue, targetMode == HEATER_MODE_LEVEL ? "" : "C");
        finish(true, text);
        return;
    }
    if (steps++ >= MAX_STEPS) {
        snprintf(text, sizeof(text), "Heater stopped at %d (wanted %d)", v.setting, targetValue);
        finish(false, text);
        return;
    }
    send(v.setting < targetValue ? HEATER_CMD_UP : HEATER_CMD_DOWN, 0, now);
    settleBaseline = v.setting;
}

void tick(uint32_t now)
{
    if (phase == Phase::Idle)
        return;
    Heater h;
    portENTER_CRITICAL(&stateMux);
    h = state.heater;
    portEXIT_CRITICAL(&stateMux);

    if (phase == Phase::Sending) {
        // Acknowledged: the status carries our seq (and arrived after we sent it)
        if (h.valid && h.value.ack_seq == packet.seq && sends > 0 && (int32_t)(h.at - sentAt) >= 0) {
            if (h.value.ack_result != HEATER_ACK_OK) {
                char text[80];
                snprintf(text, sizeof(text), "Heater: %s", ackText(h.value.ack_result));
                finish(false, text);
            } else if (!setting) {
                finish(true, "OK: sent to the heater");
            } else {
                phase = Phase::Settling;
                settleFrom = now;
            }
            return;
        }
        if (now - sentAt >= RESEND_MS) {
            if (sends >= MAX_SENDS) {
                finish(false, "No answer from the heater connector");
                return;
            }
            EspNowLink::sendHeaterCommand(packet);
            sends++;
            sentAt = now;
        }
        return;
    }

    // Settling: wait for the status to show the change, then take the next step
    bool first = settleFrom == 0;
    int16_t current = packet.command == HEATER_CMD_MODE_LEVEL || packet.command == HEATER_CMD_MODE_THERMOSTAT
                          ? h.value.mode
                          : h.value.setting;
    if (first || current != settleBaseline || now - settleFrom >= SETTLE_MS) {
        if (!first && current == settleBaseline) {
            finish(false, "Heater did not change its setting (is it running?)");
            return;
        }
        nextStep(h, now);
    }
}

} // namespace HeaterControl
} // namespace CarHub
#endif
