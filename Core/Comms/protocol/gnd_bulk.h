/**
 * @file gnd_bulk.h
 * @brief Flight board side of a bulk log session
 */
#pragma once

#include <stdint.h>

#include "clock.h"
#include "gnd_frame.h"

class RadioLink;

namespace gnd {

    class RadioTransport;

    namespace bulk {

        // TODO: Tune this value
        /// Either board gives a session up after this long without progress
        inline constexpr uint32_t kSilenceUs = 10000000;

        /// Sessions are refused until this has been called
        void attach(RadioTransport& radio, RadioLink& link);

        /// Handle a bulk.open request: u16 session id, u32 offset, u32 end (0 = the log's end). Refused unless over_radio
        void handleOpen(const Frame& frame, uint16_t id, bool over_radio);

        /// Run the session, taking the radio once response_sent is true and the radio is idle
        void update(const clock::Tick& tick, bool response_sent);

        /// End any session and give the radio back
        void stop();

    } // namespace bulk

} // namespace gnd
