/**
 * @file fsm.cpp
 * @brief Flight state machine
 */
#include "fsm.h"

#include <stddef.h>

#include <optional>

#include "device_modes.h"
#include "states/apogee.h"
#include "states/armed.h"
#include "states/boost.h"
#include "states/boot.h"
#include "states/burnout.h"
#include "states/calibration.h"
#include "states/coast.h"
#include "states/drogue_chute.h"
#include "states/error.h"
#include "states/landed.h"
#include "states/main_chute.h"
#include "states/self_test.h"

#ifndef FSM_START_STATE
#define FSM_START_STATE kBoot
#endif

namespace {

    using device_modes::Mode;
    using fsm::Entry;
    using fsm::StateId;

    constexpr size_t kStateCount = static_cast<size_t>(StateId::kCount);

    constexpr bool valid(StateId state) {
        return static_cast<size_t>(state) < kStateCount;
    }

    constexpr StateId kStartState = StateId::FSM_START_STATE;

    static_assert(valid(kStartState), "FSM_START_STATE must name a state");

    fsm::states::Boot g_boot;
    fsm::states::SelfTest g_self_test;
    fsm::states::Calibration g_calibration;
    fsm::states::Armed g_armed;
    fsm::states::Boost g_boost;
    fsm::states::Burnout g_burnout;
    fsm::states::Coast g_coast;
    fsm::states::Apogee g_apogee;
    fsm::states::DrogueChute g_drogue;
    fsm::states::MainChute g_main;
    fsm::states::Landed g_landed;
    fsm::states::Error g_error;

    struct Slot {
        StateId id;
        const char* name;
        fsm::StateBase* state;
        Mode mode; ///< Devices' mode for as long as the state is active
    };

    constexpr Slot kSlots[] = {
        {StateId::kBoot, "boot", &g_boot, Mode::kStartup},
        {StateId::kSelfTest, "self_test", &g_self_test, Mode::kStartup},
        {StateId::kCalibration, "calibration", &g_calibration, Mode::kCalibration},
        {StateId::kArmed, "armed", &g_armed, Mode::kPad},
        {StateId::kBoost, "boost", &g_boost, Mode::kAscent},
        {StateId::kBurnout, "burnout", &g_burnout, Mode::kAscent},
        {StateId::kCoast, "coast", &g_coast, Mode::kAscent},
        {StateId::kApogee, "apogee", &g_apogee, Mode::kDescent},
        {StateId::kDrogue, "drogue", &g_drogue, Mode::kDescent},
        {StateId::kMain, "main", &g_main, Mode::kDescent},
        {StateId::kLanded, "landed", &g_landed, Mode::kLanded},
        {StateId::kError, "error", &g_error, Mode::kFault},
    };

    static_assert(sizeof(kSlots) / sizeof(kSlots[0]) == kStateCount, "kSlots needs one row per StateId");

    constexpr bool slotsInEnumOrder() {
        for (size_t i = 0; i < kStateCount; i++) {
            if (static_cast<size_t>(kSlots[i].id) != i) {
                return false;
            }
        }
        return true;
    }

    static_assert(slotsInEnumOrder(), "kSlots rows must follow StateId order");

    StateId g_active = kStartState;
    StateId g_previous = kStartState;
    Entry::Cause g_cause = Entry::Cause::kStart;
    uint8_t g_code = 0;

    // Runs the entry of the start state on the first pass
    bool g_entry_pending = true;

    std::optional<StateId> g_forced;

    fsm::EntryFeed g_entries;

    const Slot& slotOf(StateId state) {
        return kSlots[static_cast<size_t>(state)];
    }

    void enter(StateId target, Entry::Cause cause, uint8_t code) {
        g_previous = g_active;
        g_active = target;
        g_cause = cause;
        g_code = code;
        g_entry_pending = true;
    }

} // namespace

void fsm::update(const clock::Tick& tick) {
    if (g_forced.has_value()) {
        enter(*g_forced, Entry::Cause::kForced, 0);
        g_forced.reset();
    } else if (!g_entry_pending) {
        const std::optional<Exit> exit = slotOf(g_active).state->next(tick);

        if (exit.has_value() && valid(exit->target)) {
            enter(exit->target, Entry::Cause::kExit, exit->code);
        }
    }

    StateBase& active = *slotOf(g_active).state;

    if (g_entry_pending) {
        g_entry_pending = false;
        g_entries.push({tick.now_ticks, g_active, g_previous, g_cause, g_code});
        device_modes::set(slotOf(g_active).mode);
        active.entry(tick);
    }

    active.loop(tick);
}

bool fsm::force(StateId target) {
    if (!valid(target)) {
        return false;
    }

    g_forced = target;
    return true;
}

fsm::StateId fsm::active() {
    return g_active;
}

const char* fsm::name(StateId state) {
    if (!valid(state)) {
        return "?";
    }

    return slotOf(state).name;
}

const fsm::EntryFeed& fsm::entries() {
    return g_entries;
}
