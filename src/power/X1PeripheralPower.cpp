// SPDX-License-Identifier: GPL-3.0-only
#include "configuration.h"

#if defined(MESH_TRACKER_X1) && defined(LR2021_SLEEP_OFFLOAD)
#include "NodeDB.h"
#include "X1PeripheralPower.h"
#include "detect/ScanI2C.h"
#include <Wire.h>
#include <nrf_gpio.h>

namespace x1power
{
namespace
{
// The main loop owns both users. Boot owns the bus until all scan consumers have finished.
bool continuous = true;
bool haptic = false;
unsigned measurements = 0;
bool powered = true;

void setRail(bool on)
{
    if (powered == on)
        return;
    if (on) {
        digitalWrite(PIN_3V3_EN, HIGH);
        delay(12);
        Wire.begin();
    } else {
        // Wire.end() leaves both pull-ups connected on this BSP.
        Wire.end();
        nrf_gpio_cfg_default(PIN_WIRE_SDA);
        nrf_gpio_cfg_default(PIN_WIRE_SCL);
        digitalWrite(PIN_3V3_EN, LOW);
    }
    powered = on;
}

void releaseIfIdle()
{
    if (!continuous && !haptic && !measurements)
        setRail(false);
}
} // namespace

void finishScan(const ScanI2C &scan)
{
    // Only cycle devices whose drivers restore their configuration. Other I2C clients retain the bus.
    size_t managed = scan.exists(ScanI2C::SPA06) + scan.exists(ScanI2C::DRV2605);
#if MESHTASTIC_EXCLUDE_MAGNETOMETER || !__has_include(<DFRobot_BMM350.h>)
    managed += scan.exists(ScanI2C::BMM350);
#endif
    continuous = scan.countDevices() != managed || config.power.device_battery_ina_address != 0;
#if !MESHTASTIC_EXCLUDE_AIR_QUALITY_SENSOR
    // Air quality can rescan the bus after startup.
    continuous |= moduleConfig.telemetry.air_quality_enabled;
#if AIR_QUALITY_TELEMETRY_MODULE_ENABLE
    continuous = true;
#endif
#endif
    releaseIfIdle();
}

SensorUse::SensorUse()
{
    ++measurements;
    setRail(true);
}

SensorUse::~SensorUse()
{
    --measurements;
    releaseIfIdle();
}

void acquireHaptic()
{
    haptic = true;
    setRail(true);
}

void releaseHaptic()
{
    haptic = false;
    releaseIfIdle();
}

void shutdown()
{
    digitalWrite(PIN_DRV_EN, LOW);
    setRail(false);
}

void appendStatus(char *message, size_t size)
{
    const size_t used = strlen(message);
    if (used < size)
        snprintf(message + used, size - used, " gps_uart=%u gps_en=%u gps_vrtc=%u drv_en=%u sensors=%u twim=%u continuous=%u",
                 unsigned(NRF_UARTE0->ENABLE != 0), unsigned(nrf_gpio_pin_out_read(PIN_GPS_EN)),
                 unsigned(nrf_gpio_pin_out_read(GPS_VRTC_EN)), unsigned(nrf_gpio_pin_out_read(PIN_DRV_EN)),
                 unsigned(nrf_gpio_pin_out_read(PIN_3V3_EN)), unsigned(NRF_TWIM0->ENABLE != 0), unsigned(continuous));
}
} // namespace x1power
#endif
