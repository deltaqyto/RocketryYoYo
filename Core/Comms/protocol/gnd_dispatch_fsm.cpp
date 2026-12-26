/**
 * @file gnd_dispatch_fsm.cpp
 * @brief fsm.state and fsm.jump command handlers
 */
#include "gnd_dispatch_detail.h"

#include "calibration_bench.h"
#include "fsm.h"
#include "logging.h"

namespace gnd {
    namespace detail {

        void handleFsmState(uint16_t id) {
            const uint8_t payload = static_cast<uint8_t>(fsm::active());
            respond(ResponseStatus::kOk, RefusalCode::kBadParam, CommandCode::kFsmState, id, &payload, 1);
        }

        void handleFsmJump(const gnd::Frame& frame, uint16_t id) {
            if (frame.header.length < 1) {
                refuse(CommandCode::kFsmJump, id, RefusalCode::kBadParam);
                return;
            }

            const fsm::StateId target = static_cast<fsm::StateId>(frame.payload[0]);

            // Ground targets only, from a ground state
            if (!fsm::isGroundJumpTarget(target)) {
                refuse(CommandCode::kFsmJump, id, RefusalCode::kStateNotPermitted);
                return;
            }

            // Landed redirects the log to the SD card, which fails during a wipe
            if (target == fsm::StateId::kLanded && logging::store().wiping()) {
                refuse(CommandCode::kFsmJump, id, RefusalCode::kBusy);
                return;
            }

            // Make sure to detach on a forced transition
            if (fsm::active() == fsm::StateId::kBench && target != fsm::StateId::kBench) {
                calibration::bench::detach();
            }

            fsm::force(target);

            respond(ResponseStatus::kOk, RefusalCode::kBadParam, CommandCode::kFsmJump, id, nullptr, 0);
        }

    } // namespace detail
} // namespace gnd
