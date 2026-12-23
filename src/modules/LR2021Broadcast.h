// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "configuration.h"

#ifdef LR2021_SLEEP_OFFLOAD
#include "NodeDB.h"
#include "main.h"
#include "mesh/LR2021Offload.h"

namespace lr2021offload
{
// Main-loop broadcast deadlines only. Queuing TX normally takes back SPI too late for the congestion gate and telemetry.
inline bool prepareBroadcast()
{
#ifndef LORA_DISABLE_SENDING
    if (active() && config.lora.tx_enabled && !config.lora.transparent_mode &&
        config.device.role != meshtastic_Config_DeviceConfig_Role_CLIENT_HIDDEN && !rebootAtMsec && !shutdownAtMsec) {
        setRequested(false);
        return true;
    }
#endif
    return false;
}
} // namespace lr2021offload
#endif
