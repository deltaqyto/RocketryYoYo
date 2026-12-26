/**
 * @file pyro_control.cpp
 * @brief Pyro command layer
 */
#include "pyro_control.h"

#include <stddef.h>

#include <optional>

#include "hardware.h"
#include "pyro.h"

namespace {

    using pyro_control::Charge;

    constexpr size_t kChargeCount = static_cast<size_t>(Charge::kCount);

    struct Mapping {
        Charge charge;
        std::optional<Pyro::Channel> channel;
    };

    // std::nullopt will only log activation
    constexpr Mapping kMappings[] = {
        {Charge::kDrogue, std::nullopt},
        {Charge::kMain, std::nullopt},
        {Charge::kYoYo1a, Pyro::Channel::kA},
        {Charge::kYoYo1b, Pyro::Channel::kC},
    };

    static_assert(sizeof(kMappings) / sizeof(kMappings[0]) == kChargeCount, "kMappings needs one row per Charge");

    constexpr bool mappingsInEnumOrder() {
        for (size_t i = 0; i < kChargeCount; i++) {
            if (static_cast<size_t>(kMappings[i].charge) != i) {
                return false;
            }
        }
        return true;
    }

    static_assert(mappingsInEnumOrder(), "kMappings rows must follow Charge order");

    bool g_fired[kChargeCount] = {};

    pyro_control::EventFeed g_events;

} // namespace

void pyro_control::fire(const clock::Tick& tick, Charge charge) {
    // TODO check safety conditions (altitude)
    const size_t index = static_cast<size_t>(charge);

    if (g_fired[index]) {
        return;
    }

    g_fired[index] = true;
    g_events.push({tick.now_ticks, Event::Type::kFired, charge});

    if (kMappings[index].channel.has_value()) {
        hardware::pyro().fire(*kMappings[index].channel);
    }
}

bool pyro_control::fired(Charge charge) {
    const size_t index = static_cast<size_t>(charge);

    return index < kChargeCount && g_fired[index];
}

void pyro_control::reset() {
    for (bool& fired : g_fired) {
        fired = false;
    }

    g_events.push({clock::ticks64(), Event::Type::kReset, Charge::kCount});
}

const pyro_control::EventFeed& pyro_control::events() {
    return g_events;
}
