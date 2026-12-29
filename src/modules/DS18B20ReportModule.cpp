#include "DS18B20ReportModule.h"

#if defined(HAS_DS18B20) && defined(__PLAT_RP2040__)

#include "MeshService.h"
#include "NodeDB.h"
#include "PowerStatus.h"
#include "Router.h"
#include "TransmitHistory.h"
#include "main.h"
#include "mesh-pb-constants.h"
#include "sleep.h"

#include <DallasTemperature.h>
#include <OneWire.h>
#include <SPI.h>
#include <hardware/structs/rosc.h>
#include <hardware/rtc.h>
#include <hardware/watchdog.h>
#include <math.h>
#include <pico/sleep.h>

#ifndef DS18B20_PIN
#define DS18B20_PIN 6
#endif
#ifndef SENSOR_REPORT_DEST
#define SENSOR_REPORT_DEST 0 // node !a1b2c3d4 is written 0xa1b2c3d4
#endif
#ifndef TEMP_DELTA_C
#define TEMP_DELTA_C 0.2f
#endif
#ifndef HEARTBEAT_SECS
#define HEARTBEAT_SECS 600
#endif
#ifndef WAKE_SECS
#define WAKE_SECS 60 // sleep between checks, also the minimum gap between messages (below 3600)
#endif
#ifndef CONFIG_WINDOW_SECS
#define CONFIG_WINDOW_SECS 300 // stay awake this long after power-on or reset
#endif

#define ACK_TIMEOUT_MS 60000
#define FAST_RETRIES 3
#define STATE_MAGIC 0x44533138u

// SRAM that the C runtime does not clear: survives the reboot that ends each sleep, lost on power-off
struct ReportState {
    uint32_t magic;
    float lastTemp; // last acknowledged temperature, NAN if none
    uint32_t sinceSendS;
    uint32_t sinceAttemptS;
    uint32_t fails;
    uint32_t hasSent;
    uint32_t ourReboot;
    uint32_t check;
};
static ReportState __uninitialized_ram(state);
static bool configWindow = true;

static OneWire oneWire(DS18B20_PIN);
static DallasTemperature probe(&oneWire);

static uint32_t stateChecksum()
{
    const uint8_t *b = reinterpret_cast<const uint8_t *>(&state);
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < offsetof(ReportState, check); i++)
        h = (h ^ b[i]) * 16777619u;
    return h;
}

static void saveState()
{
    state.check = stateChecksum();
}

static float validTemp(float t)
{
    return (t <= -126.0f || t > 125.0f) ? NAN : t;
}

static bool reportDue(float t, uint32_t sinceSendS, uint32_t sinceAttemptS)
{
    const uint32_t heartbeat = HEARTBEAT_SECS - WAKE_SECS / 2;
    if (state.fails >= FAST_RETRIES) // destination unreachable: stop retrying every minute
        return sinceAttemptS >= heartbeat;
    if (!state.hasSent || sinceSendS >= heartbeat)
        return true;
    return !isnan(t) && (isnan(state.lastTemp) || fabsf(t - state.lastTemp) > TEMP_DELTA_C);
}

static volatile bool rtcFired;
static void onRtc()
{
    rtcFired = true;
}

// Sleep with the crystal running (accurate RTC), then reboot
static void sleepAndReboot()
{
    state.ourReboot = 1;
    saveState();

    // The firmware's 8 s watchdog must not end the sleep early
    hw_clear_bits(&watchdog_hw->ctrl, WATCHDOG_CTRL_ENABLE_BITS);

    datetime_t now = {2026, 1, 1, 4, 0, 0, 0};
    datetime_t alarm = now;
    alarm.min = WAKE_SECS / 60;
    alarm.sec = WAKE_SECS % 60;
    rtc_init();
    rtc_set_datetime(&now);
    Serial.flush();
    sleep_run_from_dormant_source(DORMANT_SOURCE_XOSC);
    sleep_goto_sleep_until(&alarm, &onRtc);
    while (!rtcFired)
        delay(1);
    // A watchdog reboot does not restart the ring oscillator, and the chip boots from it
    hw_write_masked(&rosc_hw->ctrl, ROSC_CTRL_ENABLE_VALUE_ENABLE << ROSC_CTRL_ENABLE_LSB, ROSC_CTRL_ENABLE_BITS);
    while (!(rosc_hw->status & ROSC_STATUS_STABLE_BITS))
        ;
    rp2040.reboot();
}

// The reboot wakes the LR2021, so put it back to sleep without booting the radio stack
static void radioSleepEarly()
{
    pinMode(LORA_CS, OUTPUT);
    digitalWrite(LORA_CS, HIGH);
    pinMode(LORA_RESET, OUTPUT);
    digitalWrite(LORA_RESET, HIGH);
    pinMode(LORA_DIO2, INPUT); // BUSY
    SPI1.setSCK(LORA_SCK);
    SPI1.setTX(LORA_MOSI);
    SPI1.setRX(LORA_MISO);
    SPI1.begin(false);
    delay(10);
    for (int i = 0; i < 100 && digitalRead(LORA_DIO2); i++)
        delay(1);

    const uint8_t setSleep[] = {0x01, 0x27, 0, 0, 0, 0, 0}; // SetSleep, no retention, no timer
    SPI1.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE0));
    digitalWrite(LORA_CS, LOW);
    for (uint8_t b : setSleep)
        SPI1.transfer(b);
    digitalWrite(LORA_CS, HIGH);
    SPI1.endTransaction();
    delay(1);
}

// Overrides the weak hook in main.cpp. No logging is allowed here.
void earlyInitVariant()
{
    const bool softReboot = watchdog_caused_reboot();
    if (!softReboot || state.magic != STATE_MAGIC || state.check != stateChecksum()) {
        state = {STATE_MAGIC, NAN, HEARTBEAT_SECS, HEARTBEAT_SECS, 0, 0, 0, 0};
        saveState();
    }
    const bool ourWake = softReboot && state.ourReboot;
    state.ourReboot = 0;
    saveState();

    pinMode(BUTTON_PIN, INPUT_PULLUP);
    delay(2);
    if (!ourWake || digitalRead(BUTTON_PIN) == LOW)
        return; // full boot with the configuration window

    configWindow = false;
    pinMode(LED_BUILTIN, OUTPUT); // one short flash per wake, for testing
    digitalWrite(LED_BUILTIN, HIGH);
    delay(100);
    digitalWrite(LED_BUILTIN, LOW);
    probe.begin();
    probe.setResolution(12);
    probe.requestTemperatures(); // blocks while converting
    const float t = validTemp(probe.getTempCByIndex(0));
    if (reportDue(t, state.sinceSendS, state.sinceAttemptS))
        return; // full boot and send

    radioSleepEarly();
    const uint32_t awakeS = millis() / 1000;
    state.sinceSendS += awakeS + WAKE_SECS;
    state.sinceAttemptS += awakeS + WAKE_SECS;
    sleepAndReboot();
}

DS18B20ReportModule::DS18B20ReportModule()
    : MeshModule("DS18B20Report", meshtastic_PortNum_ROUTING_APP), concurrency::OSThread("DS18B20Report")
{
    loopbackOk = true; // also see locally generated send failures
    baseSendS = state.sinceSendS;
    baseAttemptS = state.sinceAttemptS;
    probe.begin();
    probe.setResolution(12);
    probe.setWaitForConversion(false);
    if (SENSOR_REPORT_DEST == 0)
        LOG_WARN("DS18B20Report: SENSOR_REPORT_DEST is not set, nothing will be sent");
    setIntervalFromNow(10 * 1000); // let the battery reading settle
}

bool DS18B20ReportModule::wantPacket(const meshtastic_MeshPacket *p)
{
    return pendingId && p->decoded.portnum == meshtastic_PortNum_ROUTING_APP && p->decoded.request_id == pendingId;
}

ProcessMessage DS18B20ReportModule::handleReceived(const meshtastic_MeshPacket &mp)
{
    meshtastic_Routing routing = meshtastic_Routing_init_zero;
    if (pb_decode_from_bytes(mp.decoded.payload.bytes, mp.decoded.payload.size, &meshtastic_Routing_msg, &routing)) {
        if (routing.error_reason != meshtastic_Routing_Error_NONE)
            finishSend(false);
        else if (mp.from == SENSOR_REPORT_DEST) // an overheard relay is not a delivery
            finishSend(true);
    }
    return ProcessMessage::CONTINUE;
}

void DS18B20ReportModule::send(float celsius)
{
    meshtastic_MeshPacket *p = router->allocForSending();
    if (!p)
        return;
    p->to = SENSOR_REPORT_DEST;
    p->decoded.portnum = meshtastic_PortNum_TEXT_MESSAGE_APP;
    p->want_ack = true;
    p->priority = meshtastic_MeshPacket_Priority_RELIABLE;
    p->pki_encrypted = true; // public-key encryption or nothing

    char temp[16], batt[32];
    if (isnan(celsius))
        snprintf(temp, sizeof(temp), "probe error");
    else
        snprintf(temp, sizeof(temp), "%.2f C", celsius);

    const int mv = powerStatus->getBatteryVoltageMv();
    if (!powerStatus->getHasBattery() || mv <= 0)
        snprintf(batt, sizeof(batt), "n/a");
    else
        snprintf(batt, sizeof(batt), "%.2f V %d%%", mv / 1000.0f, (int)powerStatus->getBatteryChargePercent());

    p->decoded.payload.size = snprintf(reinterpret_cast<char *>(p->decoded.payload.bytes), sizeof(p->decoded.payload.bytes),
                                       "Temp: %s | Batt: %s", temp, batt);

    pendingId = p->id;
    pendingTemp = celsius;
    attemptMs = millis();
    attempted = true;
    service->sendToMesh(p, RX_SRC_LOCAL, true);
}

void DS18B20ReportModule::finishSend(bool ok)
{
    pendingId = 0;
    if (ok) {
        state.lastTemp = pendingTemp;
        state.hasSent = 1;
        state.fails = 0;
        delivered = true;
        deliveredMs = attemptMs;
    } else {
        state.fails++;
        LOG_WARN("DS18B20Report: not delivered (%u)", (unsigned)state.fails);
    }
    saveState();
    setIntervalFromNow(0);
}

void DS18B20ReportModule::goToSleep()
{
    if (configWindow) // keys learned while being set up must survive the sleeps
        nodeDB->saveToDisk();
    if (transmitHistory)
        transmitHistory->saveToDiskBeforeSleep(WAKE_SECS * 1000);
    notifyDeepSleep.notifyObservers(NULL); // puts the radio to sleep
    if (screen)
        screen->doDeepSleep();

    state.sinceSendS += WAKE_SECS;
    state.sinceAttemptS += WAKE_SECS;
    sleepAndReboot();
}

int32_t DS18B20ReportModule::runOnce()
{
    if (SENSOR_REPORT_DEST == 0)
        return disable(); // stay awake so the node can be set up

    const uint32_t sinceSendS = delivered ? (millis() - deliveredMs) / 1000 : baseSendS + millis() / 1000;
    const uint32_t sinceAttemptS = attempted ? (millis() - attemptMs) / 1000 : baseAttemptS + millis() / 1000;
    state.sinceSendS = sinceSendS;
    state.sinceAttemptS = sinceAttemptS;
    saveState();

    if (pendingId) {
        if (millis() - attemptMs < ACK_TIMEOUT_MS)
            return 500;
        finishSend(false);
        return 500;
    }

    if (!converting) {
        probe.requestTemperatures();
        converting = true;
        return 800;
    }
    converting = false;
    const float t = validTemp(probe.getTempCByIndex(0));
    const float delta = fabsf(t - state.lastTemp);
    LOG_DEBUG("DS18B20Report: probes=%u temp=%.2f last=%.2f", (unsigned)probe.getDeviceCount(), t, state.lastTemp);
    if (delta > TEMP_DELTA_C)
        LOG_INFO("DS18B20Report: threshold exceeded, temp=%.2f last=%.2f delta=%.2f", t, state.lastTemp, delta);

    if ((!attempted || millis() - attemptMs >= WAKE_SECS * 1000UL) && reportDue(t, sinceSendS, sinceAttemptS)) {
        send(t);
        return 500;
    }

    if (configWindow && millis() < CONFIG_WINDOW_SECS * 1000UL)
        return 10 * 1000;
    if (!doPreflightSleep(true))
        return 500; // radio still busy
    goToSleep();
    return 500;
}

#endif
