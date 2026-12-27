/**
 * @file gnd_stream.h
 * @brief Live telemetry streaming
 */
#pragma once

#include <stdint.h>

#include "gnd_frame.h"

namespace gnd {

    /// Telemetry push path
    namespace stream {

        void handleSubscribe(const Frame& frame, uint16_t id);

        /// Stop the stream and forget the subscription
        void stop();

        /// Pack pending samples into TELEMETRY frames until none are left, a push fails or the per-call limit is reached. Call only while linked with an empty pending slot
        void pump();

    } // namespace stream

} // namespace gnd
