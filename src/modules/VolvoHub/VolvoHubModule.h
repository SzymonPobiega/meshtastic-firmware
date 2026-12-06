#pragma once
// VolvoHub: the Volvo's always-on gateway between its ESP-NOW boards and the mesh.
//
// Unlike the Toyota's CarHub it uses no BLE: it switches on the relay that powers the headless
// ESP boards (periodically, and on demand), listens to their ESP-NOW packets and sends them
// light commands. Meshtastic's own Bluetooth (the phone link) is off: NimBLE and Wi-Fi do not both fit without PSRAM.
//
// Text API: direct messages to this node, answered with direct messages. Only accepted from
// nodes whose public key is one of this node's admin keys (security.admin_key), and only when
// PKI-encrypted, so the sender is authenticated. "help" lists the commands.
#include "SinglePortModule.h"
#include "concurrency/OSThread.h"

class VolvoHubModule : public SinglePortModule, private concurrency::OSThread
{
  public:
    VolvoHubModule();

    // Replies longer than one message are split at line breaks
    void sendText(NodeNum to, const char *text);

  protected:
    int32_t runOnce() override;
    ProcessMessage handleReceived(const meshtastic_MeshPacket &mp) override;

  private:
    bool started = false;
    bool espNowUp = false;
    void start();
    void handleCommand(NodeNum from, char *text);
    void tickPending(uint32_t now);
    void checkAlerts(uint32_t now);
    void alert(const char *text);
};

extern VolvoHubModule *volvoHubModule;
