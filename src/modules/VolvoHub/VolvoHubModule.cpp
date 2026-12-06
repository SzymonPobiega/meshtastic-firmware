#include "configuration.h"
#ifdef VOLVOHUB
#include "VolvoHubModule.h"
#include "EspNowLink.h"
#include "MeshService.h"
#include "NodeDB.h"
#include "PowerRelay.h"
#include "VolvoHubState.h"
#include <algorithm>
#include <ctype.h>
#include <stdarg.h>

using namespace VolvoHub;
using namespace Contracts;

VolvoHubModule *volvoHubModule;

static const uint32_t SECOND = 1000, MINUTE = 60 * SECOND;
static const uint32_t ALERTS_AFTER_BOOT_MS = 90 * SECOND;
// "fresh" with readings younger than this answers at once instead of waking the boards
static const uint32_t STALE_MS = 2 * MINUTE;
// How long the boards stay on for an on-demand wake
static const uint32_t DEMAND_WAKE_MS = 5 * MINUTE;
// "fresh" after a wake: reply when the power and gyro connectors have reported, or after this
static const uint32_t STATUS_WAIT_MS = 75 * SECOND;
// A light controller heard within this window is up; a command waits this long for it to boot
static const uint32_t DEVICE_UP_MS = 10 * SECOND;
static const uint32_t DEVICE_BOOT_WAIT_MS = 90 * SECOND;
static const uint32_t LIGHT_RESEND_MS = 4 * SECOND, LIGHT_CONFIRM_MS = 15 * SECOND;
// Boards heard with the relay off for this long are powered by something else (ignition, panel)
static const uint32_t EXTERNAL_WINDOW_MS = 20 * SECOND;
static const int LOW_SOC = 20, LOW_SOC_CLEAR = 25;
static const size_t MAX_MESSAGE = 120; // text per mesh message: long LoRa packets get lost more often

static bool alertsOn = true;

// ---------- Text helpers ----------

struct Text {
    char buf[700];
    size_t len = 0;
    Text() { buf[0] = 0; }
    void add(const char *fmt, ...)
    {
        if (len >= sizeof(buf) - 1)
            return;
        va_list args;
        va_start(args, fmt);
        int n = vsnprintf(buf + len, sizeof(buf) - len, fmt, args);
        va_end(args);
        if (n > 0)
            len = std::min(sizeof(buf) - 1, len + (size_t)n);
    }
};

static const char *duration(uint32_t ms)
{
    static char out[8];
    uint32_t s = ms / 1000;
    if (s < 60)
        snprintf(out, sizeof(out), "%us", (unsigned)s);
    else if (s < 3600)
        snprintf(out, sizeof(out), "%um", (unsigned)(s / 60));
    else if (s < 2 * 86400)
        snprintf(out, sizeof(out), "%uh", (unsigned)(s / 3600));
    else
        snprintf(out, sizeof(out), "%ud", (unsigned)(s / 86400));
    return out;
}

static const char *age(uint32_t now, uint32_t at)
{
    return now - at < 10 * SECOND ? "now" : duration(now - at);
}

// Signed fixed-point value with `decimals` digits: fixed(-140, 2) -> "-1.40"
static const char *fixed(int32_t value, int decimals, char *out, size_t size)
{
    int32_t div = decimals == 1 ? 10 : decimals == 2 ? 100 : 1;
    const char *sign = value < 0 ? "-" : "";
    int32_t a = value < 0 ? -value : value;
    if (div == 1)
        snprintf(out, size, "%s%ld", sign, (long)a);
    else
        snprintf(out, size, "%s%ld.%0*ld", sign, (long)(a / div), decimals, (long)(a % div));
    return out;
}

static const char *redarcStage(int16_t stage)
{
    switch (stage) {
    case 0:
        return "not charging";
    case 1:
        return "desulphation";
    case 2:
        return "soft start";
    case 3:
        return "boost";
    case 4:
        return "absorption";
    case 5:
        return "battery test";
    case 6:
        return "equalise";
    case 7:
        return "float";
    case 8:
        return "maintenance";
    case 9:
        return "recovery";
    case 10:
        return "charge back";
    case 13:
        return "limp mode";
    default:
        return "?";
    }
}

static const char *cv(int16_t value, char *out, size_t size)
{
    return value == REDARC_NA ? "-" : fixed(value, 2, out, size);
}

// Boards powered by something other than this hub (ignition relay, control panel)
static bool externallyPowered(const State &s, uint32_t now)
{
    return !PowerRelay::isOn() && now - PowerRelay::offSince() > EXTERNAL_WINDOW_MS && s.anyEver &&
           now - s.lastAnyAt < EXTERNAL_WINDOW_MS;
}

// ---------- Report lines ----------

static void powerLine(Text &t, const State &s, uint32_t now)
{
    if (PowerRelay::isOn()) {
        t.add("Boards on (%s, %s left)\n", PowerRelay::held() ? "held" : "woken", duration(PowerRelay::remainingMs(now)));
    } else if (externallyPowered(s, now)) {
        t.add("Boards on (ignition or panel)\n");
    } else {
        t.add("Boards off, next wake in %s\n", duration(PowerRelay::nextWakeInMs(now)));
    }
}

static void batteryLine(Text &t, const State &s, uint32_t now, bool detail)
{
    if (!s.battery.valid) {
        t.add("Battery: no reading yet\n");
        return;
    }
    const BmsPacket &b = s.battery.value;
    char v[12], a[12], ah[12], c[12];
    t.add("Battery %sV %sA %d%%", fixed(b.volts, 2, v, sizeof v), fixed(b.amps, 2, a, sizeof a), b.soc_percent);
    if (detail)
        t.add(" %sAh %sC", fixed(b.remaining, 2, ah, sizeof ah), fixed(b.temp, 1, c, sizeof c));
    t.add(" (%s)\n", age(now, s.battery.at));
}

static void redarcLine(Text &t, const State &s, uint32_t now, bool detail)
{
    if (!s.redarc.valid) {
        if (detail)
            t.add("Charger: no reading yet\n");
        return;
    }
    const RedarcPacket &r = s.redarc.value;
    char a[12], b[12], c[12];
    t.add("Charger %s, out %sV %sA", redarcStage(r.stage), cv(r.out_cv, a, sizeof a), cv(r.out_ca, b, sizeof b));
    if (detail) {
        t.add(", DC in %sV %sA", cv(r.dc_in_cv, a, sizeof a), cv(r.dc_in_ca, b, sizeof b));
        t.add(", solar %sV %sA", cv(r.solar_cv, a, sizeof a), cv(r.solar_ca, c, sizeof c));
    } else {
        t.add(", solar %sA", cv(r.solar_ca, c, sizeof c));
    }
    t.add(" (%s)\n", age(now, s.redarc.at));
}

static void currentLine(Text &t, const State &s, uint32_t now)
{
    if (!s.current.valid)
        return;
    char a[12], v[12];
    t.add("24V side %sA %sV (%s)\n", fixed(s.current.value.deci_amps, 1, a, sizeof a),
          fixed(s.current.value.deci_volts, 1, v, sizeof v), age(now, s.current.at));
}

static void stationLine(Text &t, const State &s, uint32_t now)
{
    if (!s.station.valid)
        return;
    const PowerStationPacket &p = s.station.value;
    t.add("R600 %d%%, in %dW out %dW%s%s%s (%s)\n", p.soc_percent, p.input_w, p.output_w, p.outputs & PS_OUT_AC ? " AC" : "",
          p.outputs & PS_OUT_DC ? " DC" : "", p.outputs & PS_OUT_LIGHT ? " light" : "", age(now, s.station.at));
}

static void gyroLine(Text &t, const State &s, uint32_t now)
{
    if (!s.attitude.valid) {
        t.add("Gyro: no reading yet\n");
        return;
    }
    char p[12], r[12];
    t.add("Pitch %s, roll %s deg (%s)\n", fixed(s.attitude.value.pitch_deg / 10, 1, p, sizeof p),
          fixed(s.attitude.value.roll_deg / 10, 1, r, sizeof r), age(now, s.attitude.at));
}

static void tyresLine(Text &t, const State &s, uint32_t now)
{
    bool any = false;
    uint32_t oldest = now;
    t.add("Tyres");
    for (int i = 0; i < VolvoHubVehicle::TPMS_COUNT; i++) {
        const Tyre &ty = s.tyres[i];
        if (!ty.valid) {
            t.add(" %s --", VolvoHubVehicle::TPMS_WHEELS[i]);
            continue;
        }
        any = true;
        if ((int32_t)(ty.at - oldest) < 0)
            oldest = ty.at;
        char bar[12];
        t.add(" %s %s", VolvoHubVehicle::TPMS_WHEELS[i], fixed((int32_t)(ty.pressure / 1000), 2, bar, sizeof bar));
    }
    if (any)
        t.add(" bar (%s)\n", age(now, oldest));
    else
        t.add(": no reading yet\n");
}

static void zonesOn(Text &t, const int16_t (&z)[4])
{
    bool any = false;
    for (int i = 0; i < 4; i++) {
        if (z[i]) {
            t.add("%s%d", any ? "," : " ", i + 1);
            any = true;
        }
    }
    if (!any)
        t.add(" none");
}

static void lightsLine(Text &t, const State &s, uint32_t now)
{
    t.add("Lights on: inside");
    if (s.lights.valid) {
        const LightsStatusPacket &l = s.lights.value;
        int16_t z[4] = {l.zone1, l.zone2, l.zone3, l.zone4};
        zonesOn(t, z);
        t.add(" (%s)", age(now, s.lights.at));
    } else {
        t.add(" ?");
    }
    t.add(", outside");
    if (s.work.valid) {
        const WorkLightsStatusPacket &w = s.work.value;
        int16_t z[4] = {w.relay1, w.relay2, w.relay3, w.relay4};
        zonesOn(t, z);
        t.add(" (%s)", age(now, s.work.at));
    } else {
        t.add(" ?");
    }
    t.add("\n");
}

static void statusReport(Text &t, const State &s, uint32_t now)
{
    t.add("%s: ", VolvoHubVehicle::NAME);
    powerLine(t, s, now);
    batteryLine(t, s, now, false);
    redarcLine(t, s, now, false);
    gyroLine(t, s, now);
    tyresLine(t, s, now);
    lightsLine(t, s, now);
    if (!s.power.ever && !s.gyro.ever && !s.tpms.ever)
        t.add("No readings yet: 'fresh' wakes the boards\n");
}

static void hubReport(Text &t, const State &s, uint32_t now, bool espNowUp)
{
    t.add("Hub up %s, heap %uK (min %uK)\n", duration(now), (unsigned)(ESP.getFreeHeap() / 1024),
          (unsigned)(ESP.getMinFreeHeap() / 1024));
    t.add("ESP-NOW %s, %u packets\n", espNowUp ? "on" : "FAILED", (unsigned)EspNowLink::packetsReceived());
    powerLine(t, s, now);
    t.add("Wake every %um for %um\n", (unsigned)PowerRelay::scheduleEveryMin(), (unsigned)PowerRelay::scheduleForMin());
    const struct {
        const char *name;
        const Heard &h;
    } boards[] = {{"power", s.power}, {"redarc", s.redarcConnector}, {"gyro", s.gyro},
                  {"TPMS", s.tpms},   {"shelly", s.shelly},          {"work", s.worklights}};
    t.add("Heard:");
    for (auto &b : boards)
        t.add(" %s %s", b.name, b.h.ever ? age(now, b.h.at) : "never");
    t.add("\n");
}

// ---------- Machine-readable report (Home Assistant) ----------
// Three lines of key=value pairs, packed into as few mesh messages as fit, so a lost message only
// loses its own keys. Keys shared with the Toyota's CarHub mean the same. Ages are in seconds; a
// missing reading is "-". Answered from the cached readings: it never wakes the boards.
// Documented in README.md (the `ha` command).

static void haAge(Text &t, const char *key, bool valid, uint32_t now, uint32_t at)
{
    if (valid)
        t.add(" %s=%u", key, (unsigned)((now - at) / 1000));
    else
        t.add(" %s=-", key);
}

static void haCv(Text &t, const char *key, bool valid, int16_t value)
{
    char b[12];
    if (valid && value != REDARC_NA)
        t.add(" %s=%s", key, fixed(value, 2, b, sizeof b));
    else
        t.add(" %s=-", key);
}

static int zoneMask(int16_t z1, int16_t z2, int16_t z3, int16_t z4)
{
    return (z1 ? 1 : 0) | (z2 ? 2 : 0) | (z3 ? 4 : 0) | (z4 ? 8 : 0);
}

static void haReport(Text &t, const State &s, uint32_t now)
{
    char a[12], b[12], c[12];

    // ha1: board power, house battery, attitude
    bool external = externallyPowered(s, now);
    t.add("ha1 ign=%d pw=%s", external ? 1 : 0,
          PowerRelay::isOn() ? (PowerRelay::held() ? "held" : "woken") : external ? "ext" : "off");
    if (s.battery.valid) {
        const BmsPacket &bp = s.battery.value;
        t.add(" v=%s a=%s soc=%d bt=%s", fixed(bp.volts, 2, a, sizeof a), fixed(bp.amps, 2, b, sizeof b), bp.soc_percent,
              fixed(bp.temp, 1, c, sizeof c));
    } else {
        t.add(" v=- a=- soc=- bt=-");
    }
    haAge(t, "ba", s.battery.valid, now, s.battery.at);
    if (s.attitude.valid)
        t.add(" p=%s r=%s", fixed(s.attitude.value.pitch_deg / 10, 1, a, sizeof a),
              fixed(s.attitude.value.roll_deg / 10, 1, b, sizeof b));
    else
        t.add(" p=- r=-");
    haAge(t, "ga", s.attitude.valid, now, s.attitude.at);
    t.add("\n");

    // ha2: REDARC charger, 24 V current sensor, lights (zone bitmasks: 1 = zone 1 ... 8 = zone 4)
    const RedarcPacket &rd = s.redarc.value;
    if (s.redarc.valid)
        t.add("ha2 cs=%d", rd.stage);
    else
        t.add("ha2 cs=-");
    haCv(t, "cv", s.redarc.valid, rd.out_cv);
    haCv(t, "ca", s.redarc.valid, rd.out_ca);
    haCv(t, "da", s.redarc.valid, rd.dc_in_ca);
    haCv(t, "sa", s.redarc.valid, rd.solar_ca);
    haAge(t, "ra", s.redarc.valid, now, s.redarc.at);
    if (s.current.valid)
        t.add(" xa=%s xv=%s", fixed(s.current.value.deci_amps, 1, a, sizeof a), fixed(s.current.value.deci_volts, 1, b, sizeof b));
    else
        t.add(" xa=- xv=-");
    if (s.lights.valid)
        t.add(" li=%d", zoneMask(s.lights.value.zone1, s.lights.value.zone2, s.lights.value.zone3, s.lights.value.zone4));
    else
        t.add(" li=-");
    haAge(t, "lia", s.lights.valid, now, s.lights.at);
    if (s.work.valid)
        t.add(" lo=%d", zoneMask(s.work.value.relay1, s.work.value.relay2, s.work.value.relay3, s.work.value.relay4));
    else
        t.add(" lo=-");
    haAge(t, "loa", s.work.valid, now, s.work.at);
    t.add("\n");

    // ha3: tyres (bar, by wheel)
    t.add("ha3");
    bool anyTyre = false;
    uint32_t oldest = now;
    for (int i = 0; i < VolvoHubVehicle::TPMS_COUNT; i++) {
        const Tyre &ty = s.tyres[i];
        char key[4];
        snprintf(key, sizeof key, "%s", VolvoHubVehicle::TPMS_WHEELS[i]);
        for (char *k = key; *k; k++)
            *k = tolower((unsigned char)*k);
        if (!ty.valid) {
            t.add(" %s=-", key);
            continue;
        }
        anyTyre = true;
        if ((int32_t)(ty.at - oldest) < 0)
            oldest = ty.at;
        t.add(" %s=%s", key, fixed((int32_t)(ty.pressure / 1000), 2, a, sizeof a));
    }
    haAge(t, "ta", anyTyre, now, oldest);
    t.add("\n");
}

// ---------- Authorization ----------

static bool isAdminKey(const uint8_t *key)
{
    for (pb_size_t i = 0; i < config.security.admin_key_count; i++) {
        if (config.security.admin_key[i].size == 32 && memcmp(config.security.admin_key[i].bytes, key, 32) == 0)
            return true;
    }
    return false;
}

static bool fromAdmin(const meshtastic_MeshPacket &mp)
{
    return mp.pki_encrypted && mp.public_key.size == 32 && isAdminKey(mp.public_key.bytes);
}

// ---------- Requests that wait for the boards ----------

// "fresh" while the readings are stale: the boards are woken and the reply waits for them
static const int MAX_WAITING = 4;
static NodeNum statusWaiting[MAX_WAITING];
static int statusWaitingCount = 0;
static uint32_t statusWaitStarted = 0;

// One light command at a time: sent once its controller is up, confirmed by its status broadcast
static struct {
    bool active;
    bool exterior;
    int index; // 1-4
    bool on;
    NodeNum from;
    uint32_t startedAt;
    bool sent;
    uint32_t sentAt, lastSendAt;
} pendingLight;

static bool lightState(const State &s, bool exterior, int index, uint32_t after, bool &value)
{
    if (exterior) {
        if (!s.work.valid || (int32_t)(s.work.at - after) <= 0)
            return false;
        const WorkLightsStatusPacket &w = s.work.value;
        int16_t z[4] = {w.relay1, w.relay2, w.relay3, w.relay4};
        value = z[index - 1] != 0;
    } else {
        if (!s.lights.valid || (int32_t)(s.lights.at - after) <= 0)
            return false;
        const LightsStatusPacket &l = s.lights.value;
        int16_t z[4] = {l.zone1, l.zone2, l.zone3, l.zone4};
        value = z[index - 1] != 0;
    }
    return true;
}

void VolvoHubModule::tickPending(uint32_t now)
{
    State s = snapshot();

    if (statusWaitingCount > 0) {
        bool woken = PowerRelay::isOn() || externallyPowered(s, now);
        uint32_t since = statusWaitStarted;
        bool powerFresh = s.power.ever && (int32_t)(s.power.at - since) > 0;
        bool gyroFresh = s.gyro.ever && (int32_t)(s.gyro.at - since) > 0;
        if ((powerFresh && gyroFresh) || now - since > STATUS_WAIT_MS || !woken) {
            Text t;
            statusReport(t, s, now);
            for (int i = 0; i < statusWaitingCount; i++)
                sendText(statusWaiting[i], t.buf);
            statusWaitingCount = 0;
        }
    }

    if (pendingLight.active) {
        const char *what = pendingLight.exterior ? "Exterior" : "Interior";
        const Heard &device = pendingLight.exterior ? s.worklights : s.shelly;
        char text[100];
        if (!pendingLight.sent) {
            if (heardWithin(device, now, DEVICE_UP_MS)) {
                pendingLight.sent = true;
                pendingLight.sentAt = pendingLight.lastSendAt = now;
                pendingLight.exterior ? EspNowLink::sendExteriorLight(pendingLight.index, pendingLight.on)
                                      : EspNowLink::sendInteriorLight(pendingLight.index, pendingLight.on);
            } else if (now - pendingLight.startedAt > DEVICE_BOOT_WAIT_MS) {
                snprintf(text, sizeof text, "%s light %d: its controller did not come up", what, pendingLight.index);
                sendText(pendingLight.from, text);
                pendingLight.active = false;
            }
            return;
        }
        bool value;
        if (lightState(s, pendingLight.exterior, pendingLight.index, pendingLight.sentAt, value) && value == pendingLight.on) {
            snprintf(text, sizeof text, "%s light %d %s", what, pendingLight.index, value ? "on" : "off");
            sendText(pendingLight.from, text);
            pendingLight.active = false;
        } else if (now - pendingLight.sentAt > LIGHT_CONFIRM_MS) {
            snprintf(text, sizeof text, "%s light %d: no confirmation from its controller", what, pendingLight.index);
            sendText(pendingLight.from, text);
            pendingLight.active = false;
        } else if (now - pendingLight.lastSendAt > LIGHT_RESEND_MS) {
            pendingLight.lastSendAt = now;
            pendingLight.exterior ? EspNowLink::sendExteriorLight(pendingLight.index, pendingLight.on)
                                  : EspNowLink::sendInteriorLight(pendingLight.index, pendingLight.on);
        }
    }
}

// ---------- Module ----------

VolvoHubModule::VolvoHubModule()
    : SinglePortModule("VolvoHub", meshtastic_PortNum_TEXT_MESSAGE_APP), concurrency::OSThread("VolvoHub")
{
}

void VolvoHubModule::start()
{
    LOG_INFO("VolvoHub (%s): start, heap %u", VolvoHubVehicle::NAME, ESP.getFreeHeap());
    PowerRelay::begin();
    espNowUp = EspNowLink::begin();
    LOG_INFO("VolvoHub: ESP-NOW %s, heap %u", espNowUp ? "up" : "FAILED", ESP.getFreeHeap());
}

void VolvoHubModule::sendText(NodeNum to, const char *text)
{
    // One message per chunk of whole lines
    const char *p = text;
    while (*p) {
        size_t n = strlen(p);
        if (n > MAX_MESSAGE) {
            n = MAX_MESSAGE;
            for (size_t i = MAX_MESSAGE; i > 0; i--) {
                if (p[i - 1] == '\n') {
                    n = i;
                    break;
                }
            }
        }
        size_t len = n;
        while (len > 0 && p[len - 1] == '\n')
            len--;
        if (len > 0) {
            meshtastic_MeshPacket *mp = allocDataPacket();
            if (!mp)
                return;
            mp->to = to;
            mp->channel = 0;
            mp->want_ack = true;
            mp->decoded.payload.size = len;
            memcpy(mp->decoded.payload.bytes, p, len);
            service->sendToMesh(mp);
        }
        p += n;
    }
}

void VolvoHubModule::alert(const char *text)
{
    LOG_INFO("VolvoHub alert: %s", text);
    if (!alertsOn)
        return;
    // Every known node with an admin key
    for (size_t i = 0; i < nodeDB->getNumMeshNodes(); i++) {
        meshtastic_NodeInfoLite *n = nodeDB->getMeshNodeByIndex(i);
        if (!n || n->num == nodeDB->getNodeNum())
            continue;
        meshtastic_NodeInfoLite_public_key_t key;
        if (!nodeDB->copyPublicKey(n->num, key) || key.size != 32)
            continue;
        if (isAdminKey(key.bytes)) {
            char msg[120];
            snprintf(msg, sizeof msg, "%s: %s", VolvoHubVehicle::NAME, text);
            sendText(n->num, msg);
        }
    }
}

void VolvoHubModule::checkAlerts(uint32_t now)
{
    static bool primed = false;
    static bool wasExternal = false, batteryLow = false, wakeFailed = false, wasOn = false;

    State s = snapshot();
    bool external = externallyPowered(s, now);
    bool relayOn = PowerRelay::isOn();

    if (!primed) { // the first pass only records the current state
        if (now < ALERTS_AFTER_BOOT_MS)
            return;
        primed = true;
        wasExternal = external;
        wasOn = relayOn;
        batteryLow = s.battery.valid && s.battery.value.soc_percent < LOW_SOC;
        return;
    }

    char text[100];
    if (external != wasExternal) {
        wasExternal = external;
        alert(external ? "boards powered (ignition or panel)" : "boards unpowered");
    }
    // At the end of each wake window: did any board answer?
    if (wasOn && !relayOn) {
        bool answered = s.anyEver && (int32_t)(s.lastAnyAt - PowerRelay::onSince()) > 0;
        if (!answered && !wakeFailed) {
            wakeFailed = true;
            alert("no board answered the wake (relay or wiring?)");
        } else if (answered && wakeFailed) {
            wakeFailed = false;
            alert("boards answer the wake again");
        }
    }
    wasOn = relayOn;
    if (s.battery.valid) {
        int soc = s.battery.value.soc_percent;
        if (!batteryLow && soc < LOW_SOC) {
            batteryLow = true;
            snprintf(text, sizeof text, "house battery low, %d%%", soc);
            alert(text);
        } else if (batteryLow && soc >= LOW_SOC_CLEAR) {
            batteryLow = false;
        }
    }
}

int32_t VolvoHubModule::runOnce()
{
    if (!started) {
        started = true;
        start();
        return 1000;
    }
    uint32_t now = millis();
    PowerRelay::tick(now);
    tickPending(now);
    checkAlerts(now);
    return 250;
}

ProcessMessage VolvoHubModule::handleReceived(const meshtastic_MeshPacket &mp)
{
    // Only direct messages to us
    if (mp.to != nodeDB->getNodeNum() || mp.from == nodeDB->getNodeNum())
        return ProcessMessage::CONTINUE;

    if (!fromAdmin(mp)) {
        LOG_INFO("VolvoHub: ignored a message from 0x%08x (not an admin key, or not PKI)", mp.from);
        sendText(mp.from, "VolvoHub: not authorized. Add your node's public key as an admin key on this node "
                          "(meshtastic --set security.admin_key base64:...).");
        return ProcessMessage::CONTINUE;
    }

    char text[meshtastic_Constants_DATA_PAYLOAD_LEN + 1];
    size_t len = std::min((size_t)mp.decoded.payload.size, sizeof(text) - 1);
    memcpy(text, mp.decoded.payload.bytes, len);
    text[len] = 0;
    handleCommand(mp.from, text);
    return ProcessMessage::CONTINUE;
}

// ---------- Commands ----------

static const char *HELP = "VolvoHub commands:\n"
                          "s(tatus): last readings, fresh: wakes the boards first\n"
                          "bat, gyro, tyres, lights, hub\n"
                          "light 1-4 on|off (inside), work 1-4 on|off (outside)\n"
                          "wake [min], power on [min]|off\n"
                          "schedule [every-min for-min], alerts on|off\n"
                          "ha (machine-readable status)";

static bool parseInt(const char *s, int &out)
{
    if (!s || !*s)
        return false;
    char *end;
    long v = strtol(s, &end, 10);
    if (*end)
        return false;
    out = (int)v;
    return true;
}

void VolvoHubModule::handleCommand(NodeNum from, char *text)
{
    for (char *c = text; *c; c++)
        *c = tolower((unsigned char)*c);
    char *words[4] = {};
    int count = 0;
    for (char *tok = strtok(text, " \t\r\n"); tok && count < 4; tok = strtok(nullptr, " \t\r\n"))
        words[count++] = tok;
    if (count == 0)
        return;
    const char *cmd = words[0];
    LOG_INFO("VolvoHub: command '%s' from 0x%08x", cmd, from);

    uint32_t now = millis();
    State s = snapshot();
    Text t;
    int value, value2;

    if (!strcmp(cmd, "help") || !strcmp(cmd, "?")) {
        t.add("%s", HELP);
    } else if (!strcmp(cmd, "s") || !strcmp(cmd, "status")) {
        // The last stored readings, each with its age, at once (the boards are woken every 30 min)
        statusReport(t, s, now);
    } else if (!strcmp(cmd, "fresh")) {
        bool stale = !s.power.ever || now - s.power.at > STALE_MS;
        bool up = PowerRelay::isOn() || externallyPowered(s, now);
        if (stale && !up) {
            PowerRelay::wakeFor(now, DEMAND_WAKE_MS, "status request");
        }
        if (stale || (PowerRelay::isOn() && now - PowerRelay::onSince() < STATUS_WAIT_MS)) {
            if (statusWaitingCount == 0)
                statusWaitStarted = PowerRelay::isOn() ? PowerRelay::onSince() : now;
            bool already = false;
            for (int i = 0; i < statusWaitingCount; i++)
                already |= statusWaiting[i] == from;
            if (!already && statusWaitingCount < MAX_WAITING)
                statusWaiting[statusWaitingCount++] = from;
            sendText(from, "Waking the boards, status in about a minute");
            return;
        }
        statusReport(t, s, now);
    } else if (!strcmp(cmd, "bat") || !strcmp(cmd, "battery") || !strcmp(cmd, "power") && count == 1) {
        batteryLine(t, s, now, true);
        redarcLine(t, s, now, true);
        currentLine(t, s, now);
        stationLine(t, s, now);
    } else if (!strcmp(cmd, "gyro")) {
        gyroLine(t, s, now);
    } else if (!strcmp(cmd, "tyres") || !strcmp(cmd, "tires")) {
        tyresLine(t, s, now);
    } else if (!strcmp(cmd, "lights")) {
        lightsLine(t, s, now);
    } else if (!strcmp(cmd, "light") || !strcmp(cmd, "work")) {
        bool exterior = !strcmp(cmd, "work");
        if (count < 3 || !parseInt(words[1], value) || value < 1 || value > 4 ||
            (strcmp(words[2], "on") && strcmp(words[2], "off"))) {
            t.add("Usage: %s 1-4 on|off\n", cmd);
        } else if (pendingLight.active) {
            t.add("Busy with the previous light command, try again in a moment\n");
        } else {
            pendingLight = {true, exterior, value, !strcmp(words[2], "on"), from, now, false, 0, 0};
            const Heard &device = exterior ? s.worklights : s.shelly;
            if (!heardWithin(device, now, DEVICE_UP_MS)) {
                PowerRelay::wakeFor(now, DEMAND_WAKE_MS, "light command");
                sendText(from, "Waking the boards for the light command");
            }
            return; // tickPending replies when the controller confirms
        }
    } else if (!strcmp(cmd, "wake")) {
        int minutes = 3;
        if (count > 1 && (!parseInt(words[1], minutes) || minutes < 1 || minutes > 60)) {
            t.add("Usage: wake [1-60 min]\n");
        } else {
            PowerRelay::wakeFor(now, minutes * MINUTE, "wake command");
            t.add("Boards on for %s\n", duration(PowerRelay::remainingMs(now)));
        }
    } else if (!strcmp(cmd, "power")) {
        int minutes = 60;
        if (!strcmp(words[1], "off")) {
            PowerRelay::off(now);
            t.add("Boards off, next wake in %s\n", duration(PowerRelay::nextWakeInMs(now)));
        } else if (!strcmp(words[1], "on") && (count < 3 || (parseInt(words[2], minutes) && minutes >= 1 && minutes <= 720))) {
            PowerRelay::holdFor(now, minutes * MINUTE);
            t.add("Boards held on for %s\n", duration(minutes * MINUTE));
        } else {
            t.add("Usage: power on [1-720 min] | power off\n");
        }
    } else if (!strcmp(cmd, "schedule")) {
        if (count == 3 && parseInt(words[1], value) && parseInt(words[2], value2) && value >= 5 && value <= 24 * 60 &&
            value2 >= 1 && value2 < value) {
            PowerRelay::setSchedule(value, value2);
        } else if (count != 1) {
            t.add("Usage: schedule <every 5-1440 min> <for 1-.. min> (until restart)\n");
        }
        t.add("Wake every %um for %um, next in %s\n", (unsigned)PowerRelay::scheduleEveryMin(),
              (unsigned)PowerRelay::scheduleForMin(), duration(PowerRelay::nextWakeInMs(now)));
    } else if (!strcmp(cmd, "ha")) {
        haReport(t, s, now);
    } else if (!strcmp(cmd, "hub")) {
        hubReport(t, s, now, espNowUp);
    } else if (!strcmp(cmd, "alerts")) {
        if (count > 1)
            alertsOn = !strcmp(words[1], "on");
        t.add("Alerts %s\n", alertsOn ? "on" : "off");
    } else {
        t.add("Unknown command '%s'. Send 'help'.\n", cmd);
    }
    sendText(from, t.buf);
}
#endif
