#pragma once
// CarHub: the car's always-on gateway between its ESP-NOW connectors / BLE sensors and the mesh.
//
// Text API: direct messages to this node, answered with direct messages. Only accepted from
// nodes whose public key is one of this node's admin keys (security.admin_key), and only when
// PKI-encrypted, so the sender is authenticated. "help" lists the commands.
//
// Alerts (heater started / stopped / error, morning run, low battery, ignition) go to the same
// admin nodes as direct messages.
#include "SinglePortModule.h"
#include "concurrency/OSThread.h"

class CarHubModule : public SinglePortModule, private concurrency::OSThread
{
  public:
    CarHubModule();

    // Replies longer than one message are split at line breaks
    void sendText(NodeNum to, const char *text);

  protected:
    int32_t runOnce() override;
    ProcessMessage handleReceived(const meshtastic_MeshPacket &mp) override;

  private:
    bool started = false;
    bool bleUp = false, espNowUp = false;
    void start();
    void handleCommand(NodeNum from, char *text);
    void checkAlerts(uint32_t now);
    void alert(const char *text);
};

extern CarHubModule *carHubModule;
