#include "configuration.h"
#ifdef CARHUB
#include "EspNowLink.h"
#include "CarHubState.h"
#include <WiFi.h>
#include <esp_mac.h>
#include <esp_now.h>
#include <esp_wifi.h>

namespace CarHub
{
namespace EspNowLink
{

using namespace Contracts;

static volatile uint32_t received = 0;

static int tyreIndex(uint32_t sensorId)
{
    for (int i = 0; i < CarHubVehicle::TPMS_COUNT; i++) {
        if (CarHubVehicle::TPMS_SENSORS[i] == sensorId)
            return i;
    }
    return -1;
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
    switch (type) {
    case TYPE_BMS:
        if (len == sizeof(BmsPacket)) {
            memcpy(&state.battery.value, data, sizeof(BmsPacket));
            state.battery.valid = true;
            state.battery.source = Source::EspNow;
            state.battery.at = now;
            markHeard(state.bmsConnector, now);
        }
        break;
    case TYPE_GYRO_ANGLE:
        if (len == sizeof(GyroAnglePacket)) {
            GyroAnglePacket p;
            memcpy(&p, data, sizeof(p));
            state.attitude = {true, Source::EspNow, now, p.roll_deg, p.pitch_deg};
            markHeard(state.gyroConnector, now);
        }
        break;
    case TYPE_TPMS:
        if (len == sizeof(TpmsPacket)) {
            TpmsPacket p;
            memcpy(&p, data, sizeof(p));
            markHeard(state.tpmsConnector, now); // sensor ID 0 is the connector's ping
            int i = tyreIndex(p.sensorId);
            if (i >= 0)
                state.tyres[i] = {true, Source::EspNow, now, p.pressure, p.temp};
        }
        break;
    case TYPE_HEATER:
        if (len == sizeof(HeaterPacket)) {
            memcpy(&state.heater.value, data, sizeof(HeaterPacket));
            state.heater.valid = true;
            state.heater.at = now;
            markHeard(state.heaterConnector, now);
        }
        break;
    default:
        break;
    }
    portEXIT_CRITICAL(&stateMux);
}

bool begin()
{
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_channel(CarHubVehicle::ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

    esp_err_t err = esp_now_init();
    if (err != ESP_OK) {
        LOG_ERROR("CarHub: esp_now_init failed: %d", err);
        return false;
    }
    esp_now_register_recv_cb(onReceive);

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, CarHubVehicle::HEATER_CONNECTOR_MAC, 6);
    peer.channel = 0; // current channel
    peer.encrypt = false;
    err = esp_now_add_peer(&peer);
    if (err != ESP_OK) {
        LOG_ERROR("CarHub: adding the heater connector peer failed: %d", err);
        return false;
    }

    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    LOG_INFO("CarHub: ESP-NOW up on channel %u, MAC %02X:%02X:%02X:%02X:%02X:%02X", CarHubVehicle::ESPNOW_CHANNEL, mac[0],
             mac[1], mac[2], mac[3], mac[4], mac[5]);
    return true;
}

bool sendHeaterCommand(const HeaterCommandPacket &cmd)
{
    return esp_now_send(CarHubVehicle::HEATER_CONNECTOR_MAC, (const uint8_t *)&cmd, sizeof(cmd)) == ESP_OK;
}

uint32_t packetsReceived()
{
    return received;
}

} // namespace EspNowLink
} // namespace CarHub
#endif
