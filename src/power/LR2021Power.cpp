// SPDX-License-Identifier: GPL-3.0-only
#include "configuration.h"

#ifdef LR2021_SLEEP_OFFLOAD
#include "Default.h"
#include "NodeDB.h"
#include "PowerMon.h"
#include "UptimeClock.h"
#include "airtime.h"
#include "concurrency/OSThread.h"
#include "graphics/Screen.h"
#include "input/ButtonHelper.h"
#include "main.h"
#include "mesh/LR2021Offload.h"
#include "modules/StatusLEDModule.h"
#include "power/LR2021Power.h"
#include "power/LR2021Wake.h"
#include "power/PowerHAL.h"
#include "sleep.h"
#include "target_specific.h"
#include <atomic>
#if defined(ARCH_ESP32) && !MESHTASTIC_EXCLUDE_GPS
#include "GPS.h"
#endif
#if HAS_WIFI
#include "mesh/wifi/WiFiAPClient.h"
#endif

namespace lr2021power
{
namespace
{
WakeWindow pairing;
bool parked = false;
#ifdef MESH_TRACKER_X1
bool showAwake = false;
#endif
std::atomic<bool> buttonChanged{false};
std::atomic<bool> powerChanged{false};
lr2021wake::Cause timerCause = lr2021wake::Cause::Timer;

bool usb()
{
#ifdef ARCH_NRF52
    return powerHAL_isVBUSConnected();
#else
    // The T-Beam's battery charges externally. Only a USB data host is detectable.
    return usbConsoleHostAttached();
#endif
}

bool connected()
{
#if !MESHTASTIC_EXCLUDE_BLUETOOTH
#ifdef ARCH_NRF52
    return nrf52Bluetooth && nrf52Bluetooth->isConnected();
#else
    return nimbleBluetooth && nimbleBluetooth->isConnected();
#endif
#else
    return false;
#endif
}

bool pauseBluetooth()
{
#if !MESHTASTIC_EXCLUDE_BLUETOOTH
#ifdef ARCH_NRF52
    if (nrf52Bluetooth && !nrf52Bluetooth->pauseAdvertising())
        return false;
#else
    if (nimbleBluetooth && !nimbleBluetooth->pauseForOffload())
        return false;
#endif
    powerMon->clearState(meshtastic_PowerMon_State_BT_On);
#endif
    return true;
}

bool pressed()
{
    const auto pin = getResolvedButtonPin();
#ifdef ARCH_NRF52
    if (pin >= NUM_DIGITAL_PINS)
#else
    if (pin == 0xFF)
#endif
        return false;
#if defined(BUTTON_ACTIVE_LOW)
    return digitalRead(pin) == (BUTTON_ACTIVE_LOW ? LOW : HIGH);
#else
    return digitalRead(pin) == LOW;
#endif
}

void openWindow()
{
    pairing.open(Time::getMillis(), Default::getConfiguredOrDefaultMs(config.power.min_wake_secs, default_min_wake_secs));
}
} // namespace

bool enabled()
{
    if (!config.power.is_power_saving || !lr2021offload::supported())
        return false;
#if HAS_WIFI
    if (isWifiAvailable())
        return false;
#endif
#if !MESHTASTIC_EXCLUDE_PAXCOUNTER && defined(ARCH_ESP32)
    if (moduleConfig.has_paxcounter && moduleConfig.paxcounter.enabled)
        return false;
#endif
    return IS_ONE_OF(config.device.role, meshtastic_Config_DeviceConfig_Role_CLIENT,
                     meshtastic_Config_DeviceConfig_Role_CLIENT_MUTE, meshtastic_Config_DeviceConfig_Role_ROUTER);
}

bool quiet()
{
    return parked;
}

void buttonEdge()
{
    buttonChanged.store(true, std::memory_order_relaxed);
}

void powerEdge()
{
    powerChanged.store(true, std::memory_order_relaxed);
}

void recordSleep(uint64_t before, uint64_t after, bool timer)
{
    using lr2021wake::Cause;
    Cause cause = timer ? timerCause : Cause::Other;
    if (usb())
        cause = Cause::USB;
    else if (buttonChanged.load(std::memory_order_relaxed) || pressed())
        cause = Cause::Button;
    else if (digitalRead(LR2021_IRQ_PIN))
        cause = Cause::Radio; // refine from the mailbox when the main loop reclaims SPI
    else if (powerChanged.load(std::memory_order_relaxed))
        cause = Cause::Charger;
    else if (connected())
        cause = Cause::Bluetooth;
    else if (!timer && after - before < 100)
        return; // stale semaphore, no observed event or substantive wait
    lr2021wake::history.wake(before, after, cause);
}

void update()
{
#ifdef MESH_TRACKER_X1
    // The green status LED follows the application wake window, including USB and pairing.
    const bool indicate = config.power.is_power_saving && !config.device.led_heartbeat_disabled;
    if (showAwake != indicate) {
        showAwake = indicate;
        digitalWrite(LED_POWER, indicate ? LED_STATE_ON : LED_STATE_OFF);
        LOG_INFO("X1 awake LED enabled=%d pin=%u output=%d", indicate, unsigned(LED_POWER), digitalRead(LED_POWER));
    }
#endif
    const bool wasParked = parked;
    const bool manage = enabled() && !rebootAtMsec && !shutdownAtMsec;
    static bool boot = true;
    if (manage && boot) {
        setBluetoothEnable(true);
        openWindow();
    }
    boot = false;
    const bool tapped = buttonChanged.exchange(false, std::memory_order_relaxed);
    if (manage && (tapped || pressed()))
        openWindow();

    powerChanged.store(false, std::memory_order_relaxed);
    const bool powered = manage && usb();
    if (!manage || powered)
        lr2021wake::history.finish(Time::getMicrosMonotonic());
    bool request = pairing.wantSleep(Time::getMillis(), manage, powered, manage && connected());
    if (request && !parked) {
        request = pauseBluetooth();
        if (request) {
            parked = true;
            if (screen)
                screen->setOn(false);
        }
    }
    lr2021offload::setRequested(request);
    if (!request && parked) {
        parked = false;
        if (!rebootAtMsec && !shutdownAtMsec) {
            if (!connected())
                setBluetoothEnable(true);
            if (screen)
                screen->setOn(true);
        }
    }
    if (wasParked != parked) {
        if (airTime)
            airTime->setOffloadQuiet(parked);
        if (statusLEDModule)
            statusLEDModule->refreshForOffload();
    }
}

bool idle(long delayMs)
{
    if (!parked || !lr2021offload::active() || delayMs <= 0)
        return false;
    if (rebootAtMsec || shutdownAtMsec || usb() || connected() || buttonChanged.load(std::memory_order_relaxed) || pressed() ||
        digitalRead(LR2021_IRQ_PIN))
        return true;

    // The nRF watchdog pauses in CPU sleep. The ESP32-S3 gates its timer groups during light sleep.
    const auto shutdownSecs = config.power.on_battery_shutdown_after_secs;
    uint32_t sleepMs = cappedIdleMs(delayMs);
    const auto *task = concurrency::mainController.nextThread;
    timerCause = sleepMs < uint32_t(delayMs) ? lr2021wake::Cause::Watchdog
                                             : lr2021wake::deadline(task ? task->ThreadName.c_str() : nullptr);
    if (shutdownSecs && shutdownSecs != UINT32_MAX) {
        const auto remaining = Throttle::remainingMs(timeLastPowered, Default::getConfiguredOrDefaultMs(shutdownSecs));
        // The FSM checks shutdown after its 100 ms tick becomes due.
        const uint32_t shutdownWait = remaining ? remaining : 100;
        if (shutdownWait < sleepMs) {
            sleepMs = shutdownWait;
            timerCause = lr2021wake::Cause::Shutdown;
        }
    }

#ifdef ARCH_ESP32
    // No dedicated USB probe timer. A button press reopens the USB and BLE discovery window.
    if (sleepMs < 10 || !doPreflightSleep()) {
        concurrency::mainDelay.delay(sleepMs < 10 ? sleepMs : 10);
        return true;
    }
#if !MESHTASTIC_EXCLUDE_GPS
    if (gps && gps->acquiringFix()) {
        // The GPS UART needs a running ESP32, so the 90-second task watchdog still counts here.
        concurrency::mainDelay.delay(sleepMs < awakeLimitMs ? sleepMs : awakeLimitMs);
        return true;
    }
#endif
    powerMon->setState(meshtastic_PowerMon_State_CPU_LightSleep);
    doLightSleep(sleepMs);
    powerMon->clearState(meshtastic_PowerMon_State_CPU_LightSleep);
#else
#ifdef MESH_TRACKER_X1
    if (showAwake)
        digitalWrite(LED_POWER, LED_STATE_OFF);
#endif
    const uint64_t before = Time::getMicrosMonotonic();
    const bool timer = concurrency::mainDelay.delay(sleepMs);
    const uint64_t after = Time::getMicrosMonotonic();
#ifdef MESH_TRACKER_X1
    if (showAwake)
        digitalWrite(LED_POWER, LED_STATE_ON);
#endif
    recordSleep(before, after, timer);
#endif
    return true;
}
} // namespace lr2021power
#endif
