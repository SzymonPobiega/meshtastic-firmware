#include "configuration.h"
#ifdef VOLVOHUB
#include "EspNowLink.h"
#include "VolvoHubState.h"
#include <WiFi.h>
#include <esp_mac.h>
#include <esp_now.h>
#include <esp_wifi.h>

namespace VolvoHub
{
namespace EspNowLink
{

using namespace Contracts;

static volatile uint32_t received = 0;

static int tyreIndex(uint32_t sensorId)
{
    for (int i = 0; i < VolvoHubVehicle::TPMS_COUNT; i++) {
        if (VolvoHubVehicle::TPMS_SENSORS[i] == sensorId)
            return i;
    }
    return -1;
}

template <typename T> static bool take(Reading<T> &r, const uint8_t *data, int len, uint32_t now)
{
    if (len != (int)sizeof(T))
        return false;
    memcpy(&r.value, data, sizeof(T));
    r.valid = true;
    r.at = now;
    return true;
}

// Runs in the Wi-Fi task: copies the packet into the state table and nothing else
static void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    if (len < 2)
        return;
    int16_t type;
    memcpy(&type, data, sizeof(type));
    uint32_t now = millis();
    received++;

    portENTER_CRITICAL(&stateMux);
    bool known = true;
    switch (type) {
    case TYPE_BMS:
        if (take(state.battery, data, len, now))
            markHeard(state.power, now);
        break;
    case TYPE_CURRENT:
        if (take(state.current, data, len, now))
            markHeard(state.power, now);
        break;
    case TYPE_POWER_STATION:
        if (take(state.station, data, len, now))
            markHeard(state.power, now);
        break;
    case TYPE_REDARC:
        if (take(state.redarc, data, len, now))
            markHeard(state.redarcConnector, now);
        break;
    case TYPE_GYRO_ANGLE:
        if (take(state.attitude, data, len, now))
            markHeard(state.gyro, now);
        break;
    case TYPE_LIGHT_STATUS:
        if (take(state.lights, data, len, now))
            markHeard(state.shelly, now);
        break;
    case TYPE_WORKLIGHT_STATUS:
        if (take(state.work, data, len, now))
            markHeard(state.worklights, now);
        break;
    case TYPE_TPMS:
        if (len == sizeof(TpmsPacket)) {
            TpmsPacket p;
            memcpy(&p, data, sizeof(p));
            markHeard(state.tpms, now); // sensor ID 0 is the connector's ping
            int i = tyreIndex(p.sensorId);
            if (i >= 0)
                state.tyres[i] = {true, now, p.pressure, p.temp};
        }
        break;
    default:
        known = false; // other boards' traffic (switch commands, keepalives, the displays)
        break;
    }
    if (known) {
        state.anyEver = true;
        state.lastAnyAt = now;
    }
    portEXIT_CRITICAL(&stateMux);
}

static bool addPeer(const uint8_t *mac)
{
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = 0; // current channel
    peer.encrypt = false;
    return esp_now_add_peer(&peer) == ESP_OK;
}

bool begin()
{
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_channel(VolvoHubVehicle::ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

    esp_err_t err = esp_now_init();
    if (err != ESP_OK) {
        LOG_ERROR("VolvoHub: esp_now_init failed: %d", err);
        return false;
    }
    esp_now_register_recv_cb(onReceive);
    if (!addPeer(VolvoHubVehicle::SHELLY_BRIDGE_MAC) || !addPeer(VolvoHubVehicle::LILYGO_WORKLIGHT_MAC)) {
        LOG_ERROR("VolvoHub: adding the light controllers as peers failed");
        return false;
    }

    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    LOG_INFO("VolvoHub: ESP-NOW up on channel %u, MAC %02X:%02X:%02X:%02X:%02X:%02X", VolvoHubVehicle::ESPNOW_CHANNEL, mac[0],
             mac[1], mac[2], mac[3], mac[4], mac[5]);
    return true;
}

bool sendInteriorLight(int zone, bool on)
{
    LightsSwitchPacket p = {TYPE_LIGHT_SWITCH, (int16_t)zone, (int16_t)(on ? 1 : 0)};
    return esp_now_send(VolvoHubVehicle::SHELLY_BRIDGE_MAC, (const uint8_t *)&p, sizeof(p)) == ESP_OK;
}

bool sendExteriorLight(int input, bool on)
{
    WorkLightsSwitchPacket p = {TYPE_WORKLIGHT_SWITCH, (int16_t)input, (int16_t)(on ? 1 : 0)};
    return esp_now_send(VolvoHubVehicle::LILYGO_WORKLIGHT_MAC, (const uint8_t *)&p, sizeof(p)) == ESP_OK;
}

uint32_t packetsReceived()
{
    return received;
}

} // namespace EspNowLink
} // namespace VolvoHub
#endif
