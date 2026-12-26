/**
 * @file gnd_dispatch_status.cpp
 * @brief status.get handler
 */
#include "gnd_dispatch_detail.h"

#include "hardware.h"

namespace gnd {
    namespace detail {

        namespace {

            /// Subsystem statuses, must synch with ground station order
            const hardware::Subsystem kStatusSubsystems[] = {
                hardware::Subsystem::kClock,
                hardware::Subsystem::kI2c,
                hardware::Subsystem::kSpi,
                hardware::Subsystem::kAdc,
                hardware::Subsystem::kImu,
                hardware::Subsystem::kMag,
                hardware::Subsystem::kBarometer,
                hardware::Subsystem::kGps,
                hardware::Subsystem::kVoltageSense,
                hardware::Subsystem::kFlash,
                hardware::Subsystem::kSdCard,
                hardware::Subsystem::kServo,
                hardware::Subsystem::kPyro,
                hardware::Subsystem::kRadio,
            };

        } // namespace

        void handleStatusGet(uint16_t id) {
            uint8_t payload[4 + sizeof(kStatusSubsystems)] = {};

            put32(payload, hardware::faults());

            for (uint8_t index = 0; index < sizeof(kStatusSubsystems); index++) {
                payload[4 + index] = static_cast<uint8_t>(hardware::status(kStatusSubsystems[index]));
            }

            respond(ResponseStatus::kOk, RefusalCode::kBadParam, CommandCode::kStatusGet, id, payload, sizeof(payload));
        }

    } // namespace detail
} // namespace gnd
