/**
 * @file gnd_dispatch_pyro.cpp
 * @brief pyro command handlers
 */
#include "gnd_dispatch_detail.h"

#include <string.h>

#include "fsm.h"
#include "hardware.h"
#include "pyro_control.h"

namespace gnd {
    namespace detail {

        namespace {

            /// Fixed confirm token for pyro.fire
            constexpr uint16_t kFireTokenBytes = sizeof(PYRO_FIRE_TOKEN) - 1;

            bool validCharge(uint8_t charge) {
                return charge < static_cast<uint8_t>(pyro_control::Charge::kCount);
            }

        } // namespace

        void handlePyroTestMode(const gnd::Frame& frame, uint16_t id) {
            if (frame.header.length < 1) {
                refuse(CommandCode::kPyroTestMode, id, RefusalCode::kBadParam);
                return;
            }

            const fsm::StateId active = fsm::active();
            bool ok = false;

            if (frame.payload[0] == 0) {
                // Enter from diagnostics only
                ok = active == fsm::StateId::kDiagnostics && fsm::force(fsm::StateId::kPyroTest);
            } else {
                // Leave back to diagnostics
                ok = active == fsm::StateId::kPyroTest && fsm::force(fsm::StateId::kDiagnostics);
            }

            if (!ok) {
                refuse(CommandCode::kPyroTestMode, id, RefusalCode::kStateNotPermitted);
                return;
            }

            respond(ResponseStatus::kOk, RefusalCode::kBadParam, CommandCode::kPyroTestMode, id, nullptr, 0);
        }

        void handlePyroFire(const gnd::Frame& frame, uint16_t id) {
            // Layout: u8 charge id + the confirm token bytes
            if (frame.header.length != 1 + kFireTokenBytes || memcmp(frame.payload + 1, PYRO_FIRE_TOKEN, kFireTokenBytes) != 0) {
                refuse(CommandCode::kPyroFire, id, RefusalCode::kBadToken);
                return;
            }

            if (fsm::active() != fsm::StateId::kPyroTest) {
                refuse(CommandCode::kPyroFire, id, RefusalCode::kStateNotPermitted);
                return;
            }

            if (!validCharge(frame.payload[0])) {
                refuse(CommandCode::kPyroFire, id, RefusalCode::kBadParam);
                return;
            }

            // Without the driver nothing can fire
            if (hardware::status(hardware::Subsystem::kPyro) != DeviceStatus::kOk) {
                respond(ResponseStatus::kError, RefusalCode::kBadParam, CommandCode::kPyroFire, id, nullptr, 0);
                return;
            }

            // One fire per arm. A charge still latched from an earlier arm would be ignored, so it is refused too
            if (pyro_control::fired(static_cast<pyro_control::Charge>(frame.payload[0])) || !fsm::pyroTestFire(frame.payload[0])) {
                refuse(CommandCode::kPyroFire, id, RefusalCode::kAlreadyFired);
                return;
            }

            respond(ResponseStatus::kOk, RefusalCode::kBadParam, CommandCode::kPyroFire, id, nullptr, 0);
        }

        void handlePyroReset(uint16_t id) {
            // Resetting is allowed in any ground state, to be safe
            pyro_control::reset();
            respond(ResponseStatus::kOk, RefusalCode::kBadParam, CommandCode::kPyroReset, id, nullptr, 0);
        }

    } // namespace detail
} // namespace gnd
