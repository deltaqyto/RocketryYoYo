/**
 * @file gnd_dispatch_detail.h
 * @brief Helpers for ground protocol dispatch
 */
#pragma once

#include <stdint.h>

#include "clock.h"
#include "config_types.h"
#include "gnd_frame.h"

namespace gnd {
    namespace detail {

        inline void put16(uint8_t* at, uint16_t value) {
            at[0] = static_cast<uint8_t>(value & 0xFF);
            at[1] = static_cast<uint8_t>((value >> 8) & 0xFF);
        }

        inline uint16_t get16(const uint8_t* at) {
            return static_cast<uint16_t>(at[0]) | static_cast<uint16_t>(static_cast<uint16_t>(at[1]) << 8);
        }

        inline void put32(uint8_t* at, uint32_t value) {
            for (uint8_t index = 0; index < 4; index++) {
                at[index] = static_cast<uint8_t>((value >> (index * 8)) & 0xFF);
            }
        }

        inline uint32_t get32(const uint8_t* at) {
            return static_cast<uint32_t>(at[0]) | (static_cast<uint32_t>(at[1]) << 8) | (static_cast<uint32_t>(at[2]) << 16) | (static_cast<uint32_t>(at[3]) << 24);
        }

        /// Bytes in a calib.progress snapshot: u8 state, u16 progress, u16 goal, f32 residual
        inline constexpr uint16_t kCalibProgressBytes = 9;

        /// Fill kCalibProgressBytes with the runner's snapshot
        void packCalibProgress(uint8_t* out);

        /// Forget what has been reported, so current faults and calibration state are sent again
        void restartEvents();

        /// Send at most one pending EVENT
        void emitEvent(const clock::Tick& tick);

        /// Encode a frame into the pending slot and try to send it. code is a CommandCode or EventCode as uint16_t. False if the transport was full.
        bool send(MessageType type, uint16_t id, uint16_t code, const uint8_t* payload, uint16_t length);

        /// Answer a request
        void respond(ResponseStatus status, RefusalCode refusal, CommandCode code, uint16_t id, const uint8_t* detail, uint16_t detail_bytes);

        /// Answer a refused request
        void refuse(CommandCode code, uint16_t id, RefusalCode refusal);

        /// True while an accepted command is waiting to be run. Only one is held
        bool deferredPending();

        /// Hold a config.set. bytes must be at most kMaxPayloadBytes
        void deferConfigSet(config::RecordId record, uint8_t version, config::Source source, const uint8_t* data, uint16_t bytes);

        /// Hold a calib.unity or calib.forget. Record 0 is every record, for calib.unity only
        void deferRecordCommand(CommandCode code, config::RecordId record);

        /// Run the held command, if any, and emit its completion EVENT
        void flushDeferred();

        /// Drop the held command without running it
        void dropDeferred();

        /// Emit the completion EVENT of an accepted log.wipe once the erase is done
        void reportLogWipe();

        /// Send no completion EVENT for the running wipe. The erase carries on
        void dropLogWipeReport();

        // Command handlers
        void handleStatusGet(uint16_t id);

        void handleCalibProcedures(uint16_t id);
        void handleCalibStart(const Frame& frame, uint16_t id);
        void handleCalibFinish(uint16_t id);
        void handleCalibAbort(uint16_t id);
        void handleCalibUnity(const Frame& frame, uint16_t id);
        void handleCalibForget(const Frame& frame, uint16_t id);
        void handleCalibProgress(uint16_t id);
        void handleCalibInput(const Frame& frame, uint16_t id);
        void handleDiagEnter(uint16_t id);

        void handleLogRead(const Frame& frame, uint16_t id);
        void handleLogWipe(const Frame& frame, uint16_t id);

        void handleFsmState(uint16_t id);
        void handleFsmJump(const Frame& frame, uint16_t id);

        void handleConfigGet(const Frame& frame, uint16_t id);
        void handleConfigSet(const Frame& frame, uint16_t id);

        void handlePyroTestMode(const Frame& frame, uint16_t id);
        void handlePyroFire(const Frame& frame, uint16_t id);
        void handlePyroReset(uint16_t id);

    } // namespace detail
} // namespace gnd
