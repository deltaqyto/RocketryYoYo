/**
 * @file imu.h
 * @brief ICM-45686 6-axis IMU driver
 *
 * Reading is SI, as m/s^2, rad/s and degrees Celsius
 */
#pragma once

#include <stdint.h>

#include "clock.h"
#include "device_types.h"
#include "feed.h"
#include "math_types.h"
#include "sensor_calibration.h"
#include "spi.h"

/// 16 bit 6 axis acceleration and angular rate readings, collected a batch at a time
class Imu {
public:
    static constexpr spi::Mode kSpiMode = spi::Mode::k0;
    static constexpr uint32_t kMaxClockHz = 24000000;

    /// Lock device to full scale (32 g, 4000 dps)
    static constexpr float kAccelRangeMps2 = 313.81f;
    static constexpr float kGyroRangeRps = 69.81f;

    /// Counts that full scale stands for
    static constexpr int32_t kCountsPerRange = 32768;

    /// Output rate of both sensors
    static constexpr uint16_t kSampleRateHz = 3200;

    /// Bytes one sample occupies on the bus
    static constexpr uint16_t kPacketBytes = 20;

    /// Samples per transfer
    static constexpr uint16_t kBatchPackets = 8;

    /// Samples held in samples(), 20 ms
    static constexpr uint16_t kFeedDepth = 64;

    /// What the device produced
    struct Sample {
        uint64_t time_ticks; ///< clock::ticks64() the sample was taken at
        uint32_t id; ///< Monotonic increasing id
        int16_t accel[3];
        int16_t gyro[3];
        int16_t temperature;
    };

    /// One sample in SI
    struct Reading {
        uint64_t time_ticks;
        uint32_t id;
        Vec3 accel; ///< m/s^2
        Vec3 gyro; ///< rad/s
        float temperature; ///< degrees Celsius
    };

    using SampleFeed = Feed<Sample, kFeedDepth>;

    /// Power up and start sampling. False if the clock is stopped, the bus is down, or the device did not identify
    bool attach(const spi::Device& device);

    /// Put the device in its lowest power state and release it
    void detach();

    /// Collect a batch into samples(). Non-blocking
    void update(const clock::Tick& tick);

    /// Every sample collected, a batch at a time. Not cleared by detach()
    const SampleFeed& samples() const;

    /// Current driver/device status
    DeviceStatus status() const;

    /// Mark time on the FIFO watermark interrupt
    void onWatermark(uint64_t time_ticks);

    /// Flag that the device overwrote samples
    void onOverflow();

    /// Samples lost before they reached next()
    uint32_t dropped() const;

    /// Id of the latest sample. Monotonic increasing id
    uint32_t sampleId() const;

    /// Most recent device sample
    Sample sample() const;

    /// Most recent reading
    Reading reading() const;

    /// Convert a sample into a reading
    Reading reading(Sample sample) const;

    /// Raw reading()
    Reading raw(Sample sample) const;

    /// Set corrections
    void setCorrection(const calibration::Accel& accel, const calibration::GyroThermal& thermal, const calibration::GyroScale& scale, const calibration::ImuAlignment& alignment);

    /// Apply correction to an acceleration in m/s^2
    Vec3 correctAccel(Vec3 accel) const;

    /// Apply correction to a rate in rad/s
    Vec3 correctGyro(Vec3 gyro, float temperature_c) const;

    /// Convert temp in counts to deg C
    static float temperatureC(float counts);

private:
    bool writeRegister(uint8_t reg, uint8_t value);
    bool readBytes(uint8_t reg, uint8_t* data, uint16_t length);

    /// Write to a register outside sensor bank 0
    bool indirectWrite(uint16_t address, uint8_t value);

    bool reset();
    bool identify();

    /// Apply full scale, output rate, filters and FIFO
    bool start();

    /// Claim the watermark capture unit and the overflow line. False if the timer clock will not divide into ticks, or another instance holds them
    bool startCapture();

    void stopCapture();

    /// Read a batch out of the FIFO and check it runs unbroken from the last
    bool collect();

    /// Turn one packet of the batch into a sample
    void decode(const uint8_t* packet, Sample& out);

    /// Record the tick a waiting watermark edge landed at. Captured = an edge was waiting
    uint64_t edgeTicks(bool& captured);

    /// Measure variation between device and onboard clocks
    void trackRate(uint64_t stamp, uint64_t ticks);

    /// Flush the device, add entries to the dropped count, and drop the anchor
    void resync();

    Sample sample_ = {};
    SampleFeed samples_;

    calibration::Accel accel_correction_ = {};
    calibration::GyroThermal gyro_thermal_ = {};
    calibration::GyroScale gyro_scale_ = {};
    calibration::ImuAlignment alignment_ = {};

    uint8_t batch_[kBatchPackets * kPacketBytes] = {};

    /// Samples pushed from the last batch
    uint16_t held_ = 0;

    /// Clock and device stamp the batch was collected at
    uint64_t collect_ticks_ = 0;
    uint16_t collect_stamp_ = 0;

    /// Device stamp of the newest sample of the previous batch
    uint16_t previous_stamp_ = 0;
    bool stamped_ = false;

    /// Device stamp of the newest sample, summed into 64 bits
    uint64_t stamp_base_ = 0;

    /// Reference the stamp rate is measured against
    uint64_t anchor_ticks_ = 0;
    uint64_t anchor_stamp_ = 0;
    bool anchored_ = false;

    /// Clock ticks per device stamp count, Q16
    uint32_t ticks_per_count_q16_ = 0;
    bool rated_ = false;

    volatile uint64_t edge_ticks_ = 0;
    volatile uint32_t edge_count_ = 0;
    volatile bool overflowed_ = false;
    uint32_t edges_taken_ = 0;

    uint32_t dropped_ = 0;

    /// Id given to the oldest sample of the batch
    uint32_t id_base_ = 0;

    const spi::Device* device_ = nullptr;

    uint64_t last_result_ticks_ = 0;
    uint32_t stall_ticks_ = 0;

    DeviceStatus status_ = DeviceStatus::kNotAttached;
    bool attached_ = false;
};
