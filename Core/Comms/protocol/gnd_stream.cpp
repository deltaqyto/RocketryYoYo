/**
 * @file gnd_stream.cpp
 * @brief Live telemetry streaming
 */
#include "gnd_stream.h"

#include <optional>
#include <string.h>

#include "barometer.h"
#include "clock.h"
#include "gps.h"
#include "gnd_dispatch_detail.h"
#include "hardware.h"
#include "log_packers.h"
#include "magnetometer.h"
#include "roll_program.h"
#include "sensing.h"
#include "servo.h"
#include "voltage_sense.h"

namespace {

    using CommandCode = gnd::CommandCode;
    using MessageType = gnd::MessageType;
    using RefusalCode = gnd::RefusalCode;
    using ResponseStatus = gnd::ResponseStatus;

    using namespace gnd::detail;

    /// Record types a subscription may carry. Event, state and calibration records are never streamed
    constexpr flightlog::Record kStreamedRecords[] = {
        flightlog::Record::kMagSample,
        flightlog::Record::kBaroSample,
        flightlog::Record::kGpsSolution,
        flightlog::Record::kPpsEdge,
        flightlog::Record::kBatterySample,
        flightlog::Record::kServoSample,
        flightlog::Record::kImuIncrement,
        flightlog::Record::kTimeFit,
        flightlog::Record::kFinCommand,
    };

    constexpr uint32_t kStreamableBits = (1u << 4)   // MagSample
                                         | (1u << 5) // BaroSample
                                         | (1u << 6) // GpsSolution
                                         | (1u << 7) // PpsEdge
                                         | (1u << 8) // BatterySample
                                         | (1u << 9) // ServoSample
                                         | (1u << 10) // ImuIncrement
                                         | (1u << 15) // TimeFit
                                         | (1u << 16); // FinCommand

    /// Frames packed per pump() call, so a pass stays bounded
    constexpr uint8_t kMaxFramesPerPass = 4;

    /// One cursor per subscribed feed, created at subscribe and starting from the newest item
    std::optional<Cursor<Magnetometer::SampleFeed>> g_mag;
    std::optional<Cursor<Barometer::SampleFeed>> g_baro;
    std::optional<Cursor<Gps::SampleFeed>> g_gps;
    std::optional<Cursor<Gps::PpsFeed>> g_pps;
    std::optional<Cursor<VoltageSense::SampleFeed>> g_battery;
    std::optional<Cursor<Servo::SampleFeed>> g_servo;
    std::optional<Cursor<sensing::ImuIncrementFeed>> g_imu_increments;
    std::optional<Cursor<sensing::TimeFitFeed>> g_time_fit;
    std::optional<Cursor<rollprogram::CommandFeed>> g_fin_commands;

    /// Number of sources in the active subscription
    uint8_t g_subscribed = 0;

    /// The frame being packed, at most one whole payload
    uint8_t g_frame[gnd::kMaxPayloadBytes] = {};

    uint16_t g_frame_id = 0;

    void put64(uint8_t* at, uint64_t value) {
        put32(at, static_cast<uint32_t>(value));
        put32(at + 4, static_cast<uint32_t>(value >> 32));
    }

    /// Append one record from a cursor, or return false without consuming when there is no item left or the frame is full. u8 type, u64 time_ticks, packed struct
    template <typename Source>
    bool append(std::optional<Cursor<Source>>& cursor, flightlog::Record record, uint16_t& length) {
        if (!cursor.has_value() || cursor->pending() == 0) {
            return false;
        }

        const uint16_t body = flightlog::payloadBytes(record);

        if (length + 9u + body > sizeof(g_frame)) {
            return false;
        }

        typename Source::Item item = {};
        cursor->next(item); // Succeeds: pending() was non-zero

        const auto packet = flightlog::pack(item);

        g_frame[length++] = static_cast<uint8_t>(record);
        put64(g_frame + length, item.time_ticks);
        length += 8;
        memcpy(g_frame + length, &packet, body);
        length += body;

        return true;
    }

    bool appendSource(flightlog::Record record, uint16_t& length) {
        switch (record) {
            case flightlog::Record::kMagSample:
                return append(g_mag, record, length);
            case flightlog::Record::kBaroSample:
                return append(g_baro, record, length);
            case flightlog::Record::kGpsSolution:
                return append(g_gps, record, length);
            case flightlog::Record::kPpsEdge:
                return append(g_pps, record, length);
            case flightlog::Record::kBatterySample:
                return append(g_battery, record, length);
            case flightlog::Record::kServoSample:
                return append(g_servo, record, length);
            case flightlog::Record::kImuIncrement:
                return append(g_imu_increments, record, length);
            case flightlog::Record::kTimeFit:
                return append(g_time_fit, record, length);
            case flightlog::Record::kFinCommand:
                return append(g_fin_commands, record, length);
            default:
                return false;
        }
    }

} // namespace

namespace gnd {
    namespace stream {

        void stop() {
            g_mag.reset();
            g_baro.reset();
            g_gps.reset();
            g_pps.reset();
            g_battery.reset();
            g_servo.reset();
            g_imu_increments.reset();
            g_time_fit.reset();
            g_fin_commands.reset();
            g_subscribed = 0;
        }

        void handleSubscribe(const gnd::Frame& frame, uint16_t id) {
            // u32 source bitmask: bit N selects flightlog record type N
            if (frame.header.length < 4) {
                refuse(CommandCode::kStreamSubscribe, id, RefusalCode::kBadParam);
                return;
            }

            const uint32_t mask = get32(frame.payload);

            // Unknown bits name records that cannot be streamed
            if ((mask & ~kStreamableBits) != 0) {
                refuse(CommandCode::kStreamSubscribe, id, RefusalCode::kBadParam);
                return;
            }

            // Only one subscription slot available
            stop();

            if (mask & (1u << 4)) {
                g_mag.emplace(hardware::magnetometer().samples());
                g_subscribed++;
            }

            if (mask & (1u << 5)) {
                g_baro.emplace(hardware::barometer().samples());
                g_subscribed++;
            }

            if (mask & (1u << 6)) {
                g_gps.emplace(hardware::gps().samples());
                g_subscribed++;
            }

            if (mask & (1u << 7)) {
                g_pps.emplace(hardware::gps().ppsEdges());
                g_subscribed++;
            }

            if (mask & (1u << 8)) {
                g_battery.emplace(hardware::voltageSense().samples());
                g_subscribed++;
            }

            if (mask & (1u << 9)) {
                g_servo.emplace(hardware::servo().samples());
                g_subscribed++;
            }

            if (mask & (1u << 10)) {
                g_imu_increments.emplace(sensing::imuIncrements());
                g_subscribed++;
            }

            if (mask & (1u << 15)) {
                g_time_fit.emplace(sensing::timeFit());
                g_subscribed++;
            }

            if (mask & (1u << 16)) {
                g_fin_commands.emplace(rollprogram::commands());
                g_subscribed++;
            }

            respond(ResponseStatus::kOk, RefusalCode::kBadParam, CommandCode::kStreamSubscribe, id, nullptr, 0);
        }

        void pump() {
            if (g_subscribed == 0) {
                return;
            }

            for (uint8_t pass = 0; pass < kMaxFramesPerPass; pass++) {
                uint16_t length = 0;

                // Frame payload: catalogue hash, microseconds since boot at pack time, then records
                put32(g_frame + length, flightlog::kCatalogueHash);
                length += 4;
                put64(g_frame + length, clock::micros64());
                length += 8;

                // One item per source per sweep
                bool added = true;

                while (added) {
                    added = false;

                    for (flightlog::Record record : kStreamedRecords) {
                        if (appendSource(record, length)) {
                            added = true;
                        }
                    }
                }

                if (length == 12) {
                    return;
                }

                g_frame_id++;
                const bool sent = send(MessageType::kTelemetry, g_frame_id, static_cast<uint16_t>(CommandCode::kStreamSubscribe), g_frame, length);

                if (!sent) {
                    // The transport was full
                    return;
                }
            }
        }

    } // namespace stream
} // namespace gnd
