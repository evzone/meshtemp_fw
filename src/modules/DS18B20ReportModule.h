// DS18B20 reporter for a battery powered RP2040 SENSOR node
#pragma once
#include "configuration.h"

#if defined(HAS_DS18B20) && defined(__PLAT_RP2040__)

#include "MeshModule.h"
#include "concurrency/OSThread.h"

class DS18B20ReportModule : public MeshModule, private concurrency::OSThread
{
  public:
    DS18B20ReportModule();

  protected:
    virtual bool wantPacket(const meshtastic_MeshPacket *p) override;
    virtual ProcessMessage handleReceived(const meshtastic_MeshPacket &mp) override;
    virtual int32_t runOnce() override;

  private:
    void send(float celsius);
    void finishSend(bool delivered);
    void goToSleep();

    bool converting = false;
    uint32_t pendingId = 0;   // packet waiting for the destination's ACK
    float pendingTemp = 0;    // value carried by that packet
    uint32_t attemptMs = 0;   // when it was sent
    bool attempted = false;   // something was sent since boot
    bool delivered = false;   // something was acknowledged since boot
    uint32_t deliveredMs = 0; // send time of the last acknowledged packet
    uint32_t baseSendS = 0;   // ages carried over from before this boot
    uint32_t baseAttemptS = 0;
};

#endif
