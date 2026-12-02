#include "configuration.h"
#ifdef CARHUB
#include "BleWorker.h"
#include "CarHubState.h"
#include <BLEDevice.h>
#include <algorithm>
#include <vector>

namespace CarHub
{
namespace BleWorker
{

using namespace Contracts;

// A connector heard within this window owns its sensor
static const uint32_t CONNECTOR_QUIET_MS = 30 * 1000;
static const uint32_t TPMS_CONNECTOR_QUIET_MS = 5 * 60 * 1000; // TPMS pings come every 5 s
static const uint32_t BMS_INTERVAL_MS = 60 * 1000;
static const uint32_t GYRO_INTERVAL_MS = 10 * 60 * 1000; // the WT901 runs on its own battery
static const uint32_t TPMS_INTERVAL_MS = 60 * 60 * 1000;
static const uint32_t TPMS_SCAN_S = 180;               // parked sensors advertise rarely
static const uint32_t FIRST_READ_DELAY_MS = 20 * 1000; // lets running connectors be heard first
static const uint32_t CONNECT_TIMEOUT_MS = 5000; // ignored by the NimBLE BLEClient: it always waits 30 s
static const uint32_t REPLY_TIMEOUT_MS = 1500;

static portMUX_TYPE statsMux = portMUX_INITIALIZER_UNLOCKED;
static Stats st = {};
static volatile bool tpmsRequested = false;
static BLEClient *client = nullptr;

static void setError(const char *text)
{
    portENTER_CRITICAL(&statsMux);
    strncpy(st.lastError, text, sizeof(st.lastError) - 1);
    st.lastError[sizeof(st.lastError) - 1] = 0;
    portEXIT_CRITICAL(&statsMux);
    LOG_WARN("CarHub BLE: %s", text);
}

static void count(uint32_t &counter)
{
    portENTER_CRITICAL(&statsMux);
    counter++;
    portEXIT_CRITICAL(&statsMux);
}

static bool waitFor(volatile bool &flag, uint32_t timeoutMs)
{
    uint32_t start = millis();
    while (!flag && millis() - start < timeoutMs)
        delay(20);
    return flag;
}

static bool connectTo(const char *mac, uint8_t type)
{
    if (!client)
        client = BLEDevice::createClient();
    BLEAddress addr(String(mac), type);
    return client->connect(addr, type, CONNECT_TIMEOUT_MS) && client->isConnected();
}

// Drops the connection and waits until the sensor is really free for its connector.
// Asks NimBLE rather than the client: when the link comes up but connect() still times out
// (the MTU exchange never finishes), the client keeps the link while isConnected() says false,
// so client->disconnect() does nothing. The sensor then stays taken by us, stops advertising
// and its connector can't reach it until it is power-cycled.
static void release(const char *mac, uint8_t type)
{
    BLEAddress addr(String(mac), type);
    ble_addr_t peer;
    memcpy(peer.val, addr.getNative(), 6);
    peer.type = type;
    ble_gap_conn_desc desc;
    if (ble_gap_conn_find_by_addr(&peer, &desc) != 0)
        return;
    if (client && client->isConnected())
        client->disconnect();
    else
        ble_gap_terminate(desc.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    uint32_t start = millis();
    while (ble_gap_conn_find_by_addr(&peer, &desc) == 0 && millis() - start < 2000)
        delay(20);
}

// ---------- JBD BMS (frames as in BmsConnector) ----------
// DD <cmd> <status> <len> <payload:len> <checksum:2> 77, checksum = 0x10000 - sum(status..payload)

static std::vector<uint8_t> bmsRx;
static volatile bool bmsGot = false;
static BmsPacket bmsReading;

static bool jbdChecksumOk(const uint8_t *f, size_t len)
{
    uint16_t sum = 0;
    for (size_t i = 2; i < len - 3; i++)
        sum += f[i];
    return ((uint16_t(f[len - 3]) << 8) | f[len - 2]) == (uint16_t)(0x10000 - sum);
}

// Basic info payload: 0..1 pack voltage (10 mV), 2..3 current (10 mA, signed), 4..5 remaining
// (10 mAh), 19 SOC, 22 NTC count, 23..24 first temperature (0.1 K)
static void onBmsNotify(BLERemoteCharacteristic *, uint8_t *data, size_t len, bool)
{
    bmsRx.insert(bmsRx.end(), data, data + len);
    if (bmsRx.size() > 512)
        bmsRx.clear();
    while (true) {
        auto start = std::find(bmsRx.begin(), bmsRx.end(), 0xDD);
        bmsRx.erase(bmsRx.begin(), start);
        if (bmsRx.size() < 4)
            return;
        size_t frameLen = bmsRx[3] + 7;
        if (bmsRx.size() < frameLen)
            return;
        const uint8_t *f = bmsRx.data();
        if (f[frameLen - 1] != 0x77 || !jbdChecksumOk(f, frameLen)) {
            LOG_DEBUG("CarHub BLE: BMS frame rejected (len %u, end %02x)", (unsigned)frameLen, f[frameLen - 1]);
            bmsRx.erase(bmsRx.begin());
            continue;
        }
        const uint8_t *pl = f + 4;
        if (f[1] == 0x03 && f[2] == 0x00 && f[3] >= 25 && !bmsGot) {
            bmsReading.type = TYPE_BMS;
            bmsReading.volts = (int16_t)((uint16_t(pl[0]) << 8) | pl[1]);
            bmsReading.amps = (int16_t)((uint16_t(pl[2]) << 8) | pl[3]);
            bmsReading.remaining = (int16_t)((uint16_t(pl[4]) << 8) | pl[5]);
            bmsReading.soc_percent = pl[19];
            bmsReading.temp = pl[22] > 0 ? (int16_t)(((uint16_t(pl[23]) << 8) | pl[24]) - 2731) : 0;
            bmsGot = true;
        }
        bmsRx.erase(bmsRx.begin(), bmsRx.begin() + frameLen);
    }
}

static void readBms()
{
    if (!connectTo(CarHubVehicle::BMS_BLE_MAC, BLE_ADDR_PUBLIC)) {
        count(st.bmsFailures);
        setError("BMS: no connection");
        release(CarHubVehicle::BMS_BLE_MAC, BLE_ADDR_PUBLIC);
        return;
    }
    BLERemoteService *svc = client->getService(BLEUUID("0000ff00-0000-1000-8000-00805f9b34fb"));
    BLERemoteCharacteristic *notify = svc ? svc->getCharacteristic(BLEUUID("0000ff01-0000-1000-8000-00805f9b34fb")) : nullptr;
    BLERemoteCharacteristic *write = svc ? svc->getCharacteristic(BLEUUID("0000ff02-0000-1000-8000-00805f9b34fb")) : nullptr;
    bool ok = false;
    if (notify && write && notify->canNotify()) {
        bmsRx.clear();
        bmsGot = false;
        notify->registerForNotify(onBmsNotify);
        static const uint8_t request[] = {0xDD, 0xA5, 0x03, 0x00, 0xFF, 0xFD, 0x77};
        for (int attempt = 0; attempt < 3 && !bmsGot; attempt++) {
            write->writeValue((uint8_t *)request, sizeof(request), !write->canWriteNoResponse());
            waitFor(bmsGot, REPLY_TIMEOUT_MS);
        }
        ok = bmsGot;
    }
    release(CarHubVehicle::BMS_BLE_MAC, BLE_ADDR_PUBLIC);

    if (!ok) {
        count(st.bmsFailures);
        setError(svc ? "BMS: no answer" : "BMS: FF00 service missing");
        return;
    }
    count(st.bmsReads);
    portENTER_CRITICAL(&stateMux);
    state.battery = {true, Source::Ble, millis(), bmsReading};
    portEXIT_CRITICAL(&stateMux);
}

// ---------- WitMotion WT901 (frames as in GyroConnector) ----------
// 20-byte frames 55 61 ..., roll / pitch at 14 / 16 (int16 LE, 180 / 32768 degrees)

static std::vector<uint8_t> gyroRx;
static volatile bool gyroGot = false;
static int16_t gyroRoll, gyroPitch;

static void onGyroNotify(BLERemoteCharacteristic *, uint8_t *data, size_t len, bool)
{
    gyroRx.insert(gyroRx.end(), data, data + len);
    if (gyroRx.size() > 512)
        gyroRx.clear();
    while (gyroRx.size() >= 20) {
        if (gyroRx[0] != 0x55 || (gyroRx[1] != 0x61 && gyroRx[1] != 0x71)) {
            gyroRx.erase(gyroRx.begin());
            continue;
        }
        if (gyroRx[1] == 0x61 && !gyroGot) {
            const uint8_t *f = gyroRx.data();
            int16_t r = (int16_t)(f[14] | (f[15] << 8));
            int16_t p = (int16_t)(f[16] | (f[17] << 8));
            gyroRoll = (int16_t)((int32_t)r * 18000 / 32768);
            gyroPitch = (int16_t)((int32_t)p * 18000 / 32768);
            gyroGot = true;
        }
        gyroRx.erase(gyroRx.begin(), gyroRx.begin() + 20);
    }
}

static void readGyro()
{
    if (!connectTo(CarHubVehicle::GYRO_BLE_MAC, BLE_ADDR_RANDOM)) {
        count(st.gyroFailures);
        setError("Gyro: no connection");
        release(CarHubVehicle::GYRO_BLE_MAC, BLE_ADDR_RANDOM);
        return;
    }
    // WitMotion's base UUID is ...-00805f9a34fb, not the Bluetooth one
    BLERemoteService *svc = client->getService(BLEUUID("0000ffe5-0000-1000-8000-00805f9a34fb"));
    BLERemoteCharacteristic *notify = svc ? svc->getCharacteristic(BLEUUID("0000ffe4-0000-1000-8000-00805f9a34fb")) : nullptr;
    bool ok = false;
    if (notify && notify->canNotify()) {
        gyroRx.clear();
        gyroGot = false;
        notify->registerForNotify(onGyroNotify);
        ok = waitFor(gyroGot, 3000);
    }
    release(CarHubVehicle::GYRO_BLE_MAC, BLE_ADDR_RANDOM);

    if (!ok) {
        count(st.gyroFailures);
        setError(svc ? "Gyro: no frames" : "Gyro: FFE5 service missing");
        return;
    }
    count(st.gyroReads);
    portENTER_CRITICAL(&stateMux);
    state.attitude = {true, Source::Ble, millis(), gyroRoll, gyroPitch};
    portEXIT_CRITICAL(&stateMux);
}

// ---------- TPMS adverts (layout as in TpmsConnector) ----------
// Name "TPMS...", payload >= 32 bytes: sensor ID 14..16, pressure (Pa) 17..20, temperature
// (centi-degrees) 21..22, little endian

class TpmsCallbacks : public BLEAdvertisedDeviceCallbacks
{
    void onResult(BLEAdvertisedDevice dev) override
    {
        if (!dev.haveName() || !dev.getName().startsWith("TPMS") || dev.getPayloadLength() < 32)
            return;
        const uint8_t *p = dev.getPayload();
        uint32_t id = p[14] | (p[15] << 8) | ((uint32_t)p[16] << 16);
        uint32_t pressure = p[17] | (p[18] << 8) | ((uint32_t)p[19] << 16) | ((uint32_t)p[20] << 24);
        int16_t temp = (int16_t)(p[21] | (p[22] << 8));
        for (int i = 0; i < CarHubVehicle::TPMS_COUNT; i++) {
            if (CarHubVehicle::TPMS_SENSORS[i] != id)
                continue;
            portENTER_CRITICAL(&stateMux);
            state.tyres[i] = {true, Source::Ble, millis(), pressure, temp};
            portEXIT_CRITICAL(&stateMux);
            count(st.tpmsHits);
        }
    }
};

static void scanTpms()
{
    portENTER_CRITICAL(&statsMux);
    st.scanning = true;
    st.tpmsScans++;
    portEXIT_CRITICAL(&statsMux);
    LOG_INFO("CarHub BLE: TPMS scan for %u s", (unsigned)TPMS_SCAN_S);

    static TpmsCallbacks callbacks;
    BLEScan *scan = BLEDevice::getScan();
    scan->setAdvertisedDeviceCallbacks(&callbacks, true);
    scan->setActiveScan(true);
    scan->setInterval(100);
    scan->setWindow(90);
    scan->start(TPMS_SCAN_S, false); // blocking: this is the worker's own task
    scan->clearResults();

    portENTER_CRITICAL(&statsMux);
    st.scanning = false;
    st.lastTpmsScanAt = millis();
    portEXIT_CRITICAL(&statsMux);
}

// ---------- Task ----------

static void task(void *)
{
    uint32_t boot = millis();
    // Each one first falls due shortly after FIRST_READ_DELAY_MS, then at its interval
    uint32_t lastBms = boot - BMS_INTERVAL_MS + FIRST_READ_DELAY_MS;
    uint32_t lastGyro = boot - GYRO_INTERVAL_MS + FIRST_READ_DELAY_MS + 15000;
    uint32_t lastTpms = boot - TPMS_INTERVAL_MS + FIRST_READ_DELAY_MS + 30000;

    for (;;) {
        delay(1000);
        uint32_t now = millis();
        State s = snapshot();

        if (now - lastBms >= BMS_INTERVAL_MS) {
            lastBms = now;
            if (!heardWithin(s.bmsConnector, now, CONNECTOR_QUIET_MS))
                readBms();
            continue;
        }
        if (now - lastGyro >= GYRO_INTERVAL_MS) {
            lastGyro = now;
            if (!heardWithin(s.gyroConnector, now, CONNECTOR_QUIET_MS))
                readGyro();
            continue;
        }
        if (tpmsRequested || now - lastTpms >= TPMS_INTERVAL_MS) {
            tpmsRequested = false;
            lastTpms = now;
            if (!heardWithin(s.tpmsConnector, now, TPMS_CONNECTOR_QUIET_MS))
                scanTpms();
        }
    }
}

bool begin()
{
    BLEDevice::init("");
    if (!BLEDevice::getInitialized()) {
        LOG_ERROR("CarHub: BLE init failed (free heap %u)", ESP.getFreeHeap());
        return false;
    }
    xTaskCreatePinnedToCore(task, "carhub-ble", 6144, nullptr, 1, nullptr, 1);
    LOG_INFO("CarHub: BLE up, free heap %u", ESP.getFreeHeap());
    return true;
}

void requestTpmsScan()
{
    tpmsRequested = true;
}

Stats stats()
{
    portENTER_CRITICAL(&statsMux);
    Stats copy = st;
    portEXIT_CRITICAL(&statsMux);
    return copy;
}

} // namespace BleWorker
} // namespace CarHub
#endif
