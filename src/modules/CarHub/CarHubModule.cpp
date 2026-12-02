#include "configuration.h"
#ifdef CARHUB
#include "CarHubModule.h"
#include "BleWorker.h"
#include "CarHubState.h"
#include "EspNowLink.h"
#include "HeaterControl.h"
#include "MeshService.h"
#include "NodeDB.h"
#include "gps/RTC.h"
#include <ctype.h>
#include <algorithm>
#include <stdarg.h>

using namespace CarHub;
using namespace Contracts;

CarHubModule *carHubModule;

// A connector heard within this window counts as running (the ignition-powered ones)
static const uint32_t IGNITION_WINDOW_MS = 30 * 1000;
static const uint32_t HEATER_SILENT_MS = 60 * 1000;
static const uint32_t ALERTS_AFTER_BOOT_MS = 60 * 1000;
static const int LOW_SOC = 20, LOW_SOC_CLEAR = 25;
static const size_t MAX_MESSAGE = 120; // text per mesh message: long LoRa packets get lost more often

static bool alertsOn = true;

// ---------- Text helpers ----------

struct Text {
    char buf[600];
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

static const char *age(uint32_t now, uint32_t at)
{
    static char out[8];
    uint32_t s = (now - at) / 1000;
    if (s < 10)
        return "now";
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

static bool ignitionOn(const State &s, uint32_t now)
{
    return heardWithin(s.bmsConnector, now, IGNITION_WINDOW_MS) || heardWithin(s.gyroConnector, now, IGNITION_WINDOW_MS) ||
           heardWithin(s.tpmsConnector, now, IGNITION_WINDOW_MS);
}

static bool heaterRunning(int16_t st)
{
    return st == HEATER_STATE_IGNITION_RECEIVED || st == HEATER_STATE_IGNITION_STARTING || st == HEATER_STATE_IGNITING ||
           st == HEATER_STATE_RUNNING || st == HEATER_STATE_HEATING;
}

static const char *heaterStateName(int16_t st)
{
    switch (st) {
    case HEATER_STATE_OFF:
        return "off";
    case HEATER_STATE_COOLDOWN:
    case HEATER_STATE_COOLDOWN_STARTING:
    case HEATER_STATE_COOLDOWN_RECEIVED:
        return "cooling down";
    case HEATER_STATE_IGNITION_RECEIVED:
    case HEATER_STATE_IGNITION_STARTING:
    case HEATER_STATE_IGNITING:
        return "igniting";
    case HEATER_STATE_RUNNING:
        return "running";
    case HEATER_STATE_HEATING:
        return "heating";
    case HEATER_STATE_ERROR:
        return "ERROR";
    default:
        return "?";
    }
}

static const char *runStateName(int16_t rs)
{
    switch (rs) {
    case HEATER_RUN_IDLE:
        return "waiting";
    case HEATER_RUN_STARTING:
        return "starting";
    case HEATER_RUN_RUNNING:
        return "running";
    case HEATER_RUN_STOPPING:
        return "stopping";
    case HEATER_RUN_DONE:
        return "done";
    case HEATER_RUN_SKIPPED_LOW_BATTERY:
        return "skipped (low battery)";
    case HEATER_RUN_FAILED:
        return "failed";
    default:
        return "?";
    }
}

// ---------- Report lines ----------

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
    t.add(" (%s%s)\n", age(now, s.battery.at), detail ? (s.battery.source == Source::Ble ? ", BLE" : ", connector") : "");
}

static void heaterLine(Text &t, const State &s, uint32_t now, bool detail)
{
    if (!s.heater.valid || now - s.heater.at > HEATER_SILENT_MS) {
        t.add(s.heater.valid ? "Heater: connector silent (%s)\n" : "Heater: connector not heard yet\n",
              s.heater.valid ? age(now, s.heater.at) : "");
        return;
    }
    const HeaterPacket &h = s.heater.value;
    if (h.link != HEATER_LINK_OK) {
        t.add("Heater: %s\n", h.link == HEATER_LINK_RELEASED ? "released for the phone app" : "not connected");
    } else {
        char case_[12], cab[12];
        t.add("Heater %s, %s %d%s, %dV, case %sC, cabin %sC\n", heaterStateName(h.state),
              h.mode == HEATER_MODE_THERMOSTAT ? "thermostat" : "level", h.setting, h.mode == HEATER_MODE_THERMOSTAT ? "C" : "",
              h.volts / 10, fixed(h.case_temp, 1, case_, sizeof case_), fixed(h.cabin_temp, 1, cab, sizeof cab));
    }
    if (detail || h.run_armed) {
        t.add("Morning run %02d:%02d %s, %s", h.run_at / 60, h.run_at % 60, h.run_armed ? "armed" : "off",
              runStateName(h.run_state));
        if (detail) {
            if (h.clock == HEATER_CLOCK_OK && h.time >= 0)
                t.add(", clock %02d:%02d", h.time / 60, h.time % 60);
            else
                t.add(", clock %s", h.clock == HEATER_CLOCK_NONE ? "missing" : "not set");
        }
        t.add("\n");
    }
}

static void gyroLine(Text &t, const State &s, uint32_t now)
{
    if (!s.attitude.valid) {
        t.add("Gyro: no reading yet\n");
        return;
    }
    char p[12], r[12];
    t.add("Pitch %s, roll %s deg (%s)\n", fixed(s.attitude.pitch / 10, 1, p, sizeof p), fixed(s.attitude.roll / 10, 1, r, sizeof r),
          age(now, s.attitude.at));
}

static void tyresLine(Text &t, const State &s, uint32_t now)
{
    bool any = false;
    uint32_t oldest = now;
    t.add("Tyres");
    for (int i = 0; i < CarHubVehicle::TPMS_COUNT; i++) {
        const Tyre &ty = s.tyres[i];
        if (!ty.valid) {
            t.add(" %s --", CarHubVehicle::TPMS_WHEELS[i]);
            continue;
        }
        any = true;
        if ((int32_t)(ty.at - oldest) < 0)
            oldest = ty.at;
        char bar[12];
        t.add(" %s %s", CarHubVehicle::TPMS_WHEELS[i], fixed((int32_t)(ty.pressure / 1000), 2, bar, sizeof bar));
    }
    if (any)
        t.add(" bar (%s)\n", age(now, oldest));
    else
        t.add(" bar: no reading yet\n");
}

static void positionLine(Text &t, bool link)
{
    if (localPosition.latitude_i == 0 && localPosition.longitude_i == 0) {
        t.add("GPS: no fix yet\n");
        return;
    }
    char lat[16], lon[16];
    snprintf(lat, sizeof lat, "%.5f", localPosition.latitude_i * 1e-7);
    snprintf(lon, sizeof lon, "%.5f", localPosition.longitude_i * 1e-7);
    uint32_t nowEpoch = getTime();
    uint32_t fixAge = localPosition.time && nowEpoch > localPosition.time ? nowEpoch - localPosition.time : 0;
    t.add("GPS %s,%s", lat, lon);
    if (localPosition.time)
        t.add(" (%s)", age(fixAge * 1000, 0));
    t.add("\n");
    if (link)
        t.add("https://maps.google.com/?q=%s,%s\n", lat, lon);
}

static void hubReport(Text &t, const State &s, uint32_t now, bool bleUp, bool espNowUp)
{
    BleWorker::Stats b = BleWorker::stats();
    t.add("Hub up %s, heap %uK, psram %uK\n", age(now, 0), (unsigned)(ESP.getFreeHeap() / 1024),
          (unsigned)(ESP.getFreePsram() / 1024));
    t.add("ESP-NOW %s, %u packets; BLE %s\n", espNowUp ? "on" : "FAILED", (unsigned)EspNowLink::packetsReceived(),
          bleUp ? "on" : "FAILED");
    const struct {
        const char *name;
        const Heard &h;
    } connectors[] = {{"BMS", s.bmsConnector}, {"gyro", s.gyroConnector}, {"TPMS", s.tpmsConnector}, {"heater", s.heaterConnector}};
    t.add("Heard:");
    for (auto &c : connectors)
        t.add(" %s %s", c.name, c.h.ever ? age(now, c.h.at) : "never");
    t.add("\n");
    t.add("BLE reads: BMS %u/%u fail, gyro %u/%u fail, TPMS %u scans %u hits%s\n", (unsigned)b.bmsReads, (unsigned)b.bmsFailures,
          (unsigned)b.gyroReads, (unsigned)b.gyroFailures, (unsigned)b.tpmsScans, (unsigned)b.tpmsHits,
          b.scanning ? " (scanning)" : "");
    if (b.lastError[0])
        t.add("Last BLE error: %s\n", b.lastError);
}

// ---------- Machine-readable report (Home Assistant) ----------
// Three lines of key=value pairs, one mesh message each, so a lost message only loses its own keys.
// Ages are in seconds; a missing reading is "-". Documented in README.md (the `ha` command).

static void haAge(Text &t, const char *key, bool valid, uint32_t now, uint32_t at)
{
    if (valid)
        t.add(" %s=%u", key, (unsigned)((now - at) / 1000));
    else
        t.add(" %s=-", key);
}

static const char *haHeaterState(const State &s, uint32_t now)
{
    if (!s.heater.valid)
        return "none";
    if (now - s.heater.at > HEATER_SILENT_MS)
        return "silent";
    const HeaterPacket &h = s.heater.value;
    if (h.link == HEATER_LINK_RELEASED)
        return "released";
    if (h.link != HEATER_LINK_OK)
        return "nolink";
    if (h.mode == HEATER_MODE_IGNITION_FAILED)
        return "ignfail";
    switch (h.state) {
    case HEATER_STATE_OFF:
        return "off";
    case HEATER_STATE_COOLDOWN:
    case HEATER_STATE_COOLDOWN_STARTING:
    case HEATER_STATE_COOLDOWN_RECEIVED:
        return "cooldown";
    case HEATER_STATE_IGNITION_RECEIVED:
    case HEATER_STATE_IGNITION_STARTING:
    case HEATER_STATE_IGNITING:
        return "igniting";
    case HEATER_STATE_RUNNING:
        return "running";
    case HEATER_STATE_HEATING:
        return "heating";
    case HEATER_STATE_ERROR:
        return "error";
    default:
        return "unknown";
    }
}

static const char *haRunState(int16_t rs)
{
    switch (rs) {
    case HEATER_RUN_IDLE:
        return "waiting";
    case HEATER_RUN_STARTING:
        return "starting";
    case HEATER_RUN_RUNNING:
        return "running";
    case HEATER_RUN_STOPPING:
        return "stopping";
    case HEATER_RUN_DONE:
        return "done";
    case HEATER_RUN_SKIPPED_LOW_BATTERY:
        return "skipped";
    case HEATER_RUN_FAILED:
        return "failed";
    default:
        return "unknown";
    }
}

static void haReport(Text &t, const State &s, uint32_t now)
{
    char a[12], b[12], c[12];

    // ha1: ignition, house battery, attitude
    t.add("ha1 ign=%d", ignitionOn(s, now) ? 1 : 0);
    if (s.battery.valid) {
        const BmsPacket &bp = s.battery.value;
        t.add(" v=%s a=%s soc=%d bt=%s", fixed(bp.volts, 2, a, sizeof a), fixed(bp.amps, 2, b, sizeof b), bp.soc_percent,
              fixed(bp.temp, 1, c, sizeof c));
    } else {
        t.add(" v=- a=- soc=- bt=-");
    }
    haAge(t, "ba", s.battery.valid, now, s.battery.at);
    if (s.attitude.valid)
        t.add(" p=%s r=%s", fixed(s.attitude.pitch / 10, 1, a, sizeof a), fixed(s.attitude.roll / 10, 1, b, sizeof b));
    else
        t.add(" p=- r=-");
    haAge(t, "ga", s.attitude.valid, now, s.attitude.at);
    t.add("\n");

    // ha2: heater and morning run
    const HeaterPacket &h = s.heater.value;
    bool live = s.heater.valid && now - s.heater.at <= HEATER_SILENT_MS;
    bool linkOk = live && h.link == HEATER_LINK_OK;
    t.add("ha2 h=%s", haHeaterState(s, now));
    if (linkOk)
        t.add(" hm=%s hs=%d hx=%s hc=%s", h.mode == HEATER_MODE_THERMOSTAT ? "temp" : "level", h.setting,
              fixed(h.case_temp, 1, a, sizeof a), fixed(h.cabin_temp, 1, b, sizeof b));
    else
        t.add(" hm=- hs=- hx=- hc=-");
    haAge(t, "ha", s.heater.valid, now, s.heater.at);
    if (live)
        t.add(" ma=%02d:%02d mon=%d mr=%s", h.run_at / 60, h.run_at % 60, h.run_armed ? 1 : 0, haRunState(h.run_state));
    else
        t.add(" ma=- mon=- mr=-");
    t.add("\n");

    // ha3: tyres (bar, by wheel) and GPS
    t.add("ha3");
    bool anyTyre = false;
    uint32_t oldest = now;
    for (int i = 0; i < CarHubVehicle::TPMS_COUNT; i++) {
        const Tyre &ty = s.tyres[i];
        char key[4];
        snprintf(key, sizeof key, "%s", CarHubVehicle::TPMS_WHEELS[i]);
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
    if (localPosition.latitude_i != 0 || localPosition.longitude_i != 0) {
        t.add(" lat=%.5f lon=%.5f", localPosition.latitude_i * 1e-7, localPosition.longitude_i * 1e-7);
        uint32_t nowEpoch = getTime();
        if (localPosition.time && nowEpoch >= localPosition.time)
            t.add(" la=%u", (unsigned)(nowEpoch - localPosition.time));
        else
            t.add(" la=-");
    } else {
        t.add(" lat=- lon=- la=-");
    }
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

// ---------- Module ----------

static void heaterDone(uint32_t requester, bool, const char *text)
{
    if (carHubModule && requester)
        carHubModule->sendText(requester, text);
}

CarHubModule::CarHubModule()
    : SinglePortModule("CarHub", meshtastic_PortNum_TEXT_MESSAGE_APP), concurrency::OSThread("CarHub")
{
}

void CarHubModule::start()
{
    LOG_INFO("CarHub (%s): start, heap %u, psram %u", CarHubVehicle::NAME, ESP.getFreeHeap(), ESP.getFreePsram());
    bleUp = BleWorker::begin(); // BLE first: it needs the larger contiguous block
    espNowUp = EspNowLink::begin();
    HeaterControl::onDone(heaterDone);
    LOG_INFO("CarHub: BLE %s, ESP-NOW %s, heap %u", bleUp ? "up" : "FAILED", espNowUp ? "up" : "FAILED", ESP.getFreeHeap());
}

void CarHubModule::sendText(NodeNum to, const char *text)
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

void CarHubModule::alert(const char *text)
{
    LOG_INFO("CarHub alert: %s", text);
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
            snprintf(msg, sizeof msg, "%s: %s", CarHubVehicle::NAME, text);
            sendText(n->num, msg);
        }
    }
}

void CarHubModule::checkAlerts(uint32_t now)
{
    static bool primed = false;
    static bool wasIgnition = false, wasRunning = false, wasError = false, heaterSilent = false, batteryLow = false;
    static int16_t lastRunState = -1;

    State s = snapshot();
    bool ignition = ignitionOn(s, now);
    bool heaterFresh = s.heater.valid && now - s.heater.at < HEATER_SILENT_MS;
    const HeaterPacket &h = s.heater.value;
    bool linkOk = heaterFresh && h.link == HEATER_LINK_OK;
    bool running = linkOk && heaterRunning(h.state);
    bool error = linkOk && (h.state == HEATER_STATE_ERROR || h.mode == HEATER_MODE_IGNITION_FAILED);

    if (!primed) { // the first pass only records the current state
        if (now < ALERTS_AFTER_BOOT_MS)
            return;
        primed = true;
        wasIgnition = ignition;
        wasRunning = running;
        wasError = error;
        heaterSilent = !heaterFresh;
        lastRunState = heaterFresh ? h.run_state : -1;
        batteryLow = s.battery.valid && s.battery.value.soc_percent < LOW_SOC;
        return;
    }

    char text[100];
    if (ignition != wasIgnition) {
        wasIgnition = ignition;
        alert(ignition ? "ignition on" : "ignition off");
    }
    if (running != wasRunning) {
        wasRunning = running;
        snprintf(text, sizeof text, running ? "heater started" : "heater stopped (%s)", heaterStateName(h.state));
        alert(text);
    }
    if (error != wasError) {
        wasError = error;
        if (error)
            alert(h.mode == HEATER_MODE_IGNITION_FAILED ? "heater ignition FAILED" : "heater ERROR");
    }
    if (!heaterFresh != heaterSilent) {
        heaterSilent = !heaterFresh;
        alert(heaterSilent ? "heater connector silent" : "heater connector back");
    }
    if (heaterFresh && h.run_state != lastRunState) {
        if (lastRunState != -1 && (h.run_state == HEATER_RUN_STARTING || h.run_state == HEATER_RUN_SKIPPED_LOW_BATTERY ||
                                   h.run_state == HEATER_RUN_FAILED)) {
            snprintf(text, sizeof text, "morning run %s", runStateName(h.run_state));
            alert(text);
        }
        lastRunState = h.run_state;
    }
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

int32_t CarHubModule::runOnce()
{
    if (!started) {
        started = true;
        start();
        return 1000;
    }
    uint32_t now = millis();
    HeaterControl::tick(now);
    checkAlerts(now);
    return 250;
}

ProcessMessage CarHubModule::handleReceived(const meshtastic_MeshPacket &mp)
{
    // Only direct messages to us
    if (mp.to != nodeDB->getNodeNum() || mp.from == nodeDB->getNodeNum())
        return ProcessMessage::CONTINUE;

    if (!fromAdmin(mp)) {
        LOG_INFO("CarHub: ignored a message from 0x%08x (not an admin key, or not PKI)", mp.from);
        sendText(mp.from, "CarHub: not authorized. Add your node's public key as an admin key on this node "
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

static const char *HELP = "CarHub commands:\n"
                          "s(tatus), bat, heat, gyro, tyres, pos, hub\n"
                          "heat on|off, heat level 1-6, heat temp <C>\n"
                          "morning HH:MM|on|off\n"
                          "tyres scan, alerts on|off\n"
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

void CarHubModule::handleCommand(NodeNum from, char *text)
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
    LOG_INFO("CarHub: command '%s' from 0x%08x", cmd, from);

    uint32_t now = millis();
    State s = snapshot();
    Text t;

    if (!strcmp(cmd, "help") || !strcmp(cmd, "?")) {
        t.add("%s", HELP);
    } else if (!strcmp(cmd, "s") || !strcmp(cmd, "status")) {
        t.add("%s, ignition %s\n", CarHubVehicle::NAME, ignitionOn(s, now) ? "ON" : "off");
        batteryLine(t, s, now, false);
        heaterLine(t, s, now, false);
        gyroLine(t, s, now);
        tyresLine(t, s, now);
        positionLine(t, false);
    } else if (!strcmp(cmd, "ha")) {
        haReport(t, s, now);
    } else if (!strcmp(cmd, "bat") || !strcmp(cmd, "battery")) {
        batteryLine(t, s, now, true);
    } else if (!strcmp(cmd, "gyro")) {
        gyroLine(t, s, now);
    } else if (!strcmp(cmd, "pos") || !strcmp(cmd, "gps")) {
        positionLine(t, true);
    } else if (!strcmp(cmd, "hub")) {
        hubReport(t, s, now, bleUp, espNowUp);
    } else if (!strcmp(cmd, "tyres") || !strcmp(cmd, "tires")) {
        if (count > 1 && !strcmp(words[1], "scan")) {
            if (heardWithin(s.tpmsConnector, now, 5 * 60 * 1000)) {
                t.add("TPMS connector is running (ignition on): its readings are live\n");
            } else {
                BleWorker::requestTpmsScan();
                t.add("TPMS scan starting (3 min); ask 'tyres' afterwards\n");
            }
        } else {
            tyresLine(t, s, now);
        }
    } else if (!strcmp(cmd, "alerts")) {
        if (count > 1)
            alertsOn = !strcmp(words[1], "on");
        t.add("Alerts %s\n", alertsOn ? "on" : "off");
    } else if (!strcmp(cmd, "heat") || !strcmp(cmd, "heater")) {
        bool pending = true;
        int value;
        if (count == 1) {
            heaterLine(t, s, now, true);
            pending = false;
        } else if (HeaterControl::busy()) {
            t.add("Busy with the previous heater command, try again in a moment\n");
            pending = false;
        } else if (!strcmp(words[1], "on")) {
            HeaterControl::start(HEATER_CMD_START, 0, from);
        } else if (!strcmp(words[1], "off")) {
            HeaterControl::start(HEATER_CMD_STOP, 0, from);
        } else if (!strcmp(words[1], "level") && parseInt(words[2], value) && value >= 1 && value <= 6) {
            HeaterControl::setSetting(HEATER_MODE_LEVEL, value, from);
        } else if (!strcmp(words[1], "temp") && parseInt(words[2], value) && value >= 5 && value <= 35) {
            HeaterControl::setSetting(HEATER_MODE_THERMOSTAT, value, from);
        } else {
            t.add("Usage: heat | heat on|off | heat level 1-6 | heat temp 5-35\n");
            pending = false;
        }
        if (pending)
            return; // HeaterControl replies when the heater confirms
    } else if (!strcmp(cmd, "morning")) {
        int hh, mm;
        if (count < 2) {
            t.add("Usage: morning HH:MM | morning on | morning off\n");
        } else if (HeaterControl::busy()) {
            t.add("Busy with the previous heater command, try again in a moment\n");
        } else if (!strcmp(words[1], "on") || !strcmp(words[1], "off")) {
            HeaterControl::start(HEATER_CMD_RUN_ARM, !strcmp(words[1], "on") ? 1 : 0, from);
            return;
        } else if (sscanf(words[1], "%d:%d", &hh, &mm) == 2 && hh >= 0 && hh < 24 && mm >= 0 && mm < 60) {
            HeaterControl::start(HEATER_CMD_RUN_AT, hh * 60 + mm, from);
            return;
        } else {
            t.add("Usage: morning HH:MM | morning on | morning off\n");
        }
    } else {
        t.add("Unknown command '%s'. Send 'help'.\n", cmd);
    }
    sendText(from, t.buf);
}
#endif
