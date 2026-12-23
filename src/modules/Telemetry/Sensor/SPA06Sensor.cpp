#include "configuration.h"

#if !MESHTASTIC_EXCLUDE_ENVIRONMENTAL_SENSOR && __has_include(<Adafruit_SPA06_003.h>)

#include "../mesh/generated/meshtastic/telemetry.pb.h"
#include "SPA06Sensor.h"
#include "TelemetrySensor.h"
#include <Adafruit_SPA06_003.h>

#if defined(MESH_TRACKER_X1) && defined(LR2021_SLEEP_OFFLOAD)
#include "power/X1PeripheralPower.h"
#include <Wire.h>

// The BusIO ready-bit helpers also return true on a failed read. Check the I2C result before accepting data.
static bool waitForSPA06(TwoWire &bus, uint8_t address, uint8_t mask)
{
    for (unsigned i = 0; i < 32; ++i) {
        bus.beginTransmission(address);
        bus.write(SPA06_003_REG_MEAS_CFG);
        if (bus.endTransmission() != 0 || bus.requestFrom(address, uint8_t(1)) != 1)
            return false;
        if ((bus.read() & mask) == mask)
            return true;
        delay(2);
    }
    return false;
}

static uint32_t signedSample(TwoWire &bus)
{
    uint32_t raw = bus.read();
    raw = (raw << 8) | bus.read();
    raw = (raw << 8) | bus.read();
    return raw & 0x800000u ? raw | 0xff000000u : raw;
}
#endif

SPA06Sensor::SPA06Sensor()
    : TelemetrySensor(meshtastic_TelemetrySensorType_SPA06, "SPA06"), spa_temp(nullptr), spa_pressure(nullptr)
{
}

bool SPA06Sensor::initDevice(TwoWire *bus, ScanI2C::FoundDevice *dev)
{
    LOG_INFO("Init sensor: %s", sensorName);
    status = spa06.begin(dev->address.address, bus);
    if (!status) {
        return status;
    }
#if defined(MESH_TRACKER_X1) && defined(LR2021_SLEEP_OFFLOAD)
    // Keep the factory coefficients loaded by begin() and switch to one-shot conversions.
    _bus = bus;
    _address = dev->address.address;
    _port = dev->address.port;
    if (!spa06.setMeasurementMode(SPA06_003_MEAS_IDLE))
        return false;
#else
    // Set moderate precision for faster sampling
    spa06.setPressureOversampling(SPA06_003_OVERSAMPLE_8);    // 8x oversampling
    spa06.setTemperatureOversampling(SPA06_003_OVERSAMPLE_8); // 8x oversampling

    // Set measurement rate. 1 Hz is ample for telemetry (polled every tens of seconds)
    // and draws far less power than 32 Hz, while staying in continuous mode so getMetrics()
    // remains non-blocking (fresh data always available).
    spa06.setPressureMeasureRate(SPA06_003_RATE_1);    // 1 Hz
    spa06.setTemperatureMeasureRate(SPA06_003_RATE_1); // 1 Hz
    spa06.setMeasurementMode(SPA06_003_MEAS_CONTINUOUS_BOTH);
#endif

    spa_temp = spa06.getTemperatureSensor();
    spa_pressure = spa06.getPressureSensor();

    initI2CSensor();
    return status;
}

bool SPA06Sensor::getMetrics(meshtastic_Telemetry *measurement)
{
    if (!spa_temp || !spa_pressure) {
        return false;
    }

    sensors_event_t temp, press;
#if defined(MESH_TRACKER_X1) && defined(LR2021_SLEEP_OFFLOAD)
    x1power::SensorUse power;
    // A rail cycle discards the sensor's settings. Temperature must precede pressure for compensation.
    if (!waitForSPA06(*_bus, _address, 0xc0) || !spa06.setTemperatureOversampling(SPA06_003_OVERSAMPLE_8) ||
        !spa06.setPressureOversampling(SPA06_003_OVERSAMPLE_8) || !spa06.setMeasurementMode(SPA06_003_MEAS_TEMPERATURE) ||
        !waitForSPA06(*_bus, _address, 0x20) || !spa06.setMeasurementMode(SPA06_003_MEAS_PRESSURE) ||
        !waitForSPA06(*_bus, _address, 0x10))
        return false;
    _bus->beginTransmission(_address);
    _bus->write(SPA06_003_REG_PSR_B2);
    if (_bus->endTransmission() != 0 || _bus->requestFrom(_address, uint8_t(6)) != 6)
        return false;
    const uint32_t rawPressure = signedSample(*_bus);
    const uint32_t rawTemp = signedSample(*_bus);
    temp.temperature = spa06.calculateTemperature(rawTemp);
    press.pressure = spa06.calculatePressure(rawPressure, rawTemp);
#else
    if (!spa_temp->getEvent(&temp) || !spa_pressure->getEvent(&press)) {
        LOG_DEBUG("SPA06 getEvents no data");
        return false;
    }
#endif

    measurement->variant.environment_metrics.has_temperature = true;
    measurement->variant.environment_metrics.has_barometric_pressure = true;
    measurement->variant.environment_metrics.temperature = temp.temperature;
    measurement->variant.environment_metrics.barometric_pressure = press.pressure;

    return true;
}
#endif
