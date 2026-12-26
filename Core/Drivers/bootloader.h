/**
 * @file bootloader.h
 * @brief Software entry into the STM32 system bootloader
 */
#pragma once

namespace bootloader {

    /// Reboot into the system bootloader shortly after this call, leaving time for a reply to reach the host
    void requestReboot();

    /// Call every loop pass. Does not return once a requested reboot falls due
    void update();

} // namespace bootloader
