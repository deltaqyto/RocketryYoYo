/**
 * @file state_base.h
 * @brief Interface every FSM state implements
 */
#pragma once

#include <optional>

#include "clock.h"
#include "fsm.h"

namespace fsm {

    class StateBase {
    public:
        /// Run once per entry into state
        virtual void entry(const clock::Tick&) {
        }

        /// Run once every iteration in state. Runs after entry() on entry iterations
        virtual void loop(const clock::Tick&) {
        }

        /// State to move into, or std::nullopt to stay. Skipped on entry iterations
        virtual std::optional<Exit> next(const clock::Tick&) {
            return std::nullopt;
        }

    protected:
        // Non-virtual to keep operator delete out of the link
        ~StateBase() = default;
    };

} // namespace fsm
