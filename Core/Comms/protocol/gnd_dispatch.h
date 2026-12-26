/**
 * @file gnd_dispatch.h
 * @brief Ground link protocol dispatcher
 */
#pragma once

#include "clock.h"

namespace gnd {

    class Transport; /// Transport with latest pairing is considered active

    /// Serve the protocol on the USB transport. Transport must be kept alive.
    void attachUsb(Transport& transport);

    /// Serve the protocol on the radio transport. Transport must be kept alive
    void attachRadio(Transport& transport);

    /// Call every loop pass, after fsm::update()
    void update(const clock::Tick& tick);

} // namespace gnd
