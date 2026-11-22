#pragma once
// BLE side of the CarHub: reads the BMS, the gyro and the TPMS sensors directly while their
// connectors are off (ignition off). Runs as its own FreeRTOS task, so a slow BLE connect never
// stalls Meshtastic's threads.
//
// Hand-over: the JBD BMS and the WT901 accept one connection at a time, and the connectors need
// it while the ignition is on. The worker never touches a sensor whose connector was heard over
// ESP-NOW recently, and holds each connection only for one short reading, so a connector that
// boots meanwhile gets the sensor on its next retry (a few seconds).
#include <Arduino.h>

namespace CarHub
{
namespace BleWorker
{

// Starts the BLE stack (before Wi-Fi: it needs the larger contiguous memory block) and the task
bool begin();

// Runs a TPMS scan as soon as the worker is free (and the TPMS connector is quiet)
void requestTpmsScan();

struct Stats {
    uint32_t bmsReads, bmsFailures;
    uint32_t gyroReads, gyroFailures;
    uint32_t tpmsScans, tpmsHits;
    uint32_t lastTpmsScanAt; // millis(); 0 = never
    bool scanning;
    char lastError[48];
};
Stats stats();

} // namespace BleWorker
} // namespace CarHub
