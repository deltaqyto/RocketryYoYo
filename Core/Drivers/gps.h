/**
 * @file gps.h
 * @brief SAM-M8Q GNSS receiver driver
 */
#pragma once

#include <stdint.h>

#include "clock.h"
#include "device_types.h"
#include "feed.h"
#include "i2c.h"
#include "math_types.h"

class Gps {
public:
    static constexpr uint8_t kAddress = 0x42;

    /// Solutions held in samples()
    static constexpr uint16_t kFeedDepth = 4;

    /// Edges held in ppsEdges()
    static constexpr uint16_t kPpsFeedDepth = 2;

    enum class FixType : uint8_t {
        kNone,
        kDeadReckoning,
        k2d,
        k3d,
        kGnssDeadReckoning,
        kTimeOnly,
    };

    /// Position in 1e-7 deg lat/long, heights and accuracies in mm, velocities in mm/s
    struct Sample {
        uint64_t time_ticks; ///< clock::ticks64() when the message finished arriving
        uint64_t epoch_ticks; ///< clock::ticks64() at the instant itow_ms specifies, corrected with pps timing. 0 if none
        uint32_t id; ///< Monotonic increasing id
        uint32_t itow_ms; ///< GPS time of week the solution is valid at
        int32_t latitude;
        int32_t longitude;
        int32_t height_msl;
        int32_t velocity_north;
        int32_t velocity_east;
        int32_t velocity_down;
        uint32_t horizontal_accuracy;
        uint32_t vertical_accuracy;
        uint32_t time_accuracy_ns; ///< Reciever internal estimate
        uint8_t satellites;
        FixType type;
    };

    struct Reading {
        uint64_t time_ticks;
        uint64_t epoch_ticks;
        uint32_t id;
        uint32_t itow_ms;
        int32_t latitude;
        int32_t longitude;
        float height_msl; ///< m
        Vec3 velocity_ned; ///< m/s
        float horizontal_accuracy; ///< m
        float vertical_accuracy; ///< m
        uint8_t satellites;
        FixType type;
    };

    /// PPS edge + TOW
    struct Pps {
        uint64_t time_ticks; ///< clock::ticks64() at the rising edge
        uint32_t id; ///< Count of edges
        uint32_t itow_ms; ///< GPS time of week (whole second)
        uint32_t accuracy_ns; ///< Receiver time accuracy estimate
    };

    using SampleFeed = Feed<Sample, kFeedDepth>;
    using PpsFeed = Feed<Pps, kPpsFeedDepth>;

    /// Target nav frames/sec
    Gps(uint8_t rate_hz = 5);

    /// Configure for UBX output. False if the clock is stopped, the rate is out of range, another instance holds the pulse line, or the receiver did not answer
    bool attach(i2c::Bus bus);

    /// Stop speaking to receiever. Does not turn off gps
    void detach();

    /// Check for more receiver data
    void update(const clock::Tick& tick);

    /// Every solution decoded. Not cleared by detach()
    const SampleFeed& samples() const;

    /// Every PPS edge named with its second. Not cleared by detach()
    const PpsFeed& ppsEdges() const;

    /// Count of frames that fail checksum
    uint32_t rejected() const;

    /// Status of last transfer attempt
    DeviceStatus status() const;

    /// Stamp a PPS edge (callback)
    void onPps(uint64_t time_ticks);

    uint32_t sampleId() const;

    Sample sample() const;

    Reading reading() const;

    Reading reading(Sample sample) const;

    /// Most recent named PPS edge. 0 if none exist
    Pps pps() const;

private:
    /// Current location within a frame
    enum class Parse : uint8_t {
        kSync1,
        kSync2,
        kClass,
        kId,
        kLength0,
        kLength1,
        kPayload,
        kChecksumA,
        kChecksumB,
    };

    /// Background transfer state
    enum class Step : uint8_t {
        kIdle,
        kCounting, ///< byte count read
        kPointing, ///< stream register write
        kReading, ///< stream chunk read
    };

    /// Longest valid payload
    static constexpr uint16_t kMaxPayload = 92;

    /// Bytes to be drawn per update call
    static constexpr uint16_t kChunkBytes = 8;

    /// Send a config packet and wait for ack. Repeat on failure n times
    bool configure(uint8_t message_class, uint8_t message_id, const uint8_t* payload, uint16_t length);

    /// Drain anything in receiver buffer
    bool drain();

    /// Get bytes in receiever buffer
    bool readPending(uint16_t& pending);

    /// Try to pull and parse a chunk
    bool readChunk();

    /// Read out result of a background transfer
    void finishStep();

    /// Start a background transfer
    void startStep(uint64_t now);

    /// Transfer is writing, skip
    void abandonStep();

    /// Advance the frame by one byte
    void parse(uint8_t byte);

    /// Accept a full frame (packet or ack)
    void accept();

    /// Decode a nav frame into a sample
    void decode();

    /// Assign a pps edge to its itow
    void placeEpoch(uint32_t itow_ms, uint32_t accuracy_ns);

    /// Claim pulse hardware
    bool startPulse();

    void stopPulse();

    /// Drain stream until ack or timeout
    bool awaitAck(uint8_t message_class, uint8_t message_id, uint32_t timeout_us);

    Sample sample_ = {};
    Pps pps_ = {};
    SampleFeed samples_;
    PpsFeed pps_edges_;

    uint8_t frame_[kMaxPayload] = {};
    uint16_t frame_length_ = 0;
    uint16_t frame_taken_ = 0;
    uint8_t frame_class_ = 0;
    uint8_t frame_id_ = 0;
    uint8_t checksum_a_ = 0;
    uint8_t checksum_b_ = 0;
    Parse parse_ = Parse::kSync1;

    /// Class and id the acknowledgement being waited on belongs to
    uint8_t ack_class_ = 0;
    uint8_t ack_id_ = 0;
    bool acked_ = false;
    bool nacked_ = false;

    volatile uint64_t pps_ticks_ = 0;
    volatile uint32_t pps_count_ = 0;
    uint32_t pps_named_ = 0;

    uint16_t pending_ = 0;
    bool streaming_ = false;

    // Background transfer setup
    uint8_t count_[2] = {};
    uint8_t chunk_[kChunkBytes] = {};
    uint16_t chunk_length_ = 0;
    Step step_ = Step::kIdle;

    uint32_t rejected_ = 0;

    uint64_t next_poll_ticks_ = 0;
    uint64_t last_result_ticks_ = 0;
    uint32_t poll_interval_ticks_ = 0;
    uint32_t stall_ticks_ = 0;

    i2c::Bus bus_ = i2c::Bus::k1;
    uint8_t rate_hz_;
    DeviceStatus status_ = DeviceStatus::kNotAttached;
    bool attached_ = false;
};
