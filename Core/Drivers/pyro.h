/**
 * @file pyro.h
 * @brief VN5E160S driven pyrotechnic channel driver
 */
#pragma once

#include <stdint.h>

#include "clock.h"
#include "device_types.h"

class Pyro {
public:
    static constexpr uint8_t kChannels = 4;
    enum class Channel : uint8_t {
        kA,
        kB,
        kC,
        kD,
    };

    /// Turn off pyro after period
    static constexpr uint16_t kFireMs = 500;

    /// Interpreted status feedback
    enum class Diagnostic : uint8_t {
        kUnknown, ///< the line has not settled since the last firing event, or the channel is not attached
        kOk, ///< idle with a load present, or drawing more than ~40mA when firing
        kOpen, ///< idle with the output above the open load threshold: nothing connected, or the output shorted to the battery
        kFault, ///< One of: drawing less than ~40mA when firing, over temperature, hitting temp/power limits
    };

    /// False if the clock is stopped, or another instance holds the timer
    bool attach();

    /// Disarm and deactivate timers
    void detach();

    /// Refresh pyro statuses and diagnostics
    void update(const clock::Tick& tick);

    /// Current driver status
    DeviceStatus status() const;

    /// Activate pyros
    void arm();

    /// Shut down pyros and prevent activation
    void disarm();

    bool armed() const;

    /// Fire a channel. False if detached, disarmed or channel is already firing
    bool fire(Channel channel);

    bool firing(Channel channel) const;
    bool anyFiring() const;

    /// Get channel's status line diagnostic
    Diagnostic diagnostic(Channel channel) const;

    /// True if the channel has a load and is idle
    bool ready(Channel channel) const;

private:
    struct State {
        uint64_t settle_ticks; ///< tick the status line becomes readable at
        Diagnostic diagnostic;
        bool firing;
    };

    /// Claim the cutoff timer and run it. Fail if clock config is too slow to reach firing period
    bool startCutoff();

    void stopCutoff();

    /// Fire/reset a channel and set cutoff time
    void driveFire(uint8_t index, bool up, uint64_t now);

    void readStatus(uint8_t index, uint64_t now);

    State channels_[kChannels] = {};

    DeviceStatus status_ = DeviceStatus::kNotAttached;
    bool armed_ = false;
    bool attached_ = false;
};
