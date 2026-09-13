/**
 * @file imu_fifo_timing.cpp
 * @brief What the ICM-45686 datasheet leaves open: reset and startup waits, real output rate, timestamp drift, FIFO count units and depth, drain cost, full scale encoding, temperature scale
 */
#include "app.h"

#include <math.h>
#include <stdio.h>

#include "stm32f4xx_hal.h"
#include "usbd_cdc_if.h"

#include "clock.h"
#include "hardware.h"
#include "spi.h"

/*
 * Claude generated validation of the IMU driver behaviour
 * The driver dates every sample from the device's own 16 bit timestamp, anchored once per batch to the 12 MHz tick.
 * That only holds up if the two agree over the length of a batch, and no accuracy is given for the oscillator behind either the stamp or the output rate.
 * Neither clock is a standard, so what comes out is the offset between them rather than an error in either, which is all the driver needs.
 *
 * The waits around reset and startup are found by trying progressively longer ones rather than taken from a typical, since neither appears in the datasheet at all.
 *
 * FIFO_COUNT is documented as a byte count, and a first run put its ceiling at 130 with 16 byte packets, which suits a record count of a 2 kB FIFO far better than a byte count of one.
 * So the count is taken as records, that many records are read, and every header and stamp step is checked. Were it really bytes this asks for sixteen times what is held, and the tail comes back as something other than frames.
 *
 * That same run measured one g at 2060 counts where the configured full scale calls for 1024, so the field is swept and gravity measured at each setting.
 * The magnitude of the mean vector is used rather than one axis, since that holds whatever attitude the board is sitting at.
 */

// The generated USB header does not publish the device handle, but its state is the only safe way to know a transmit will not run into a null class handle
extern "C" USBD_HandleTypeDef hUsbDeviceFS;

namespace {

    /*
     * Set true to stream raw samples instead of running the table.
     * Group delay needs a physical edge to measure against, so the filter settings are captured back to back and compared offline against a tap on the board.
     */
    constexpr bool kCaptureGroupDelay = false;

    constexpr uint8_t kRegAccelDataX1 = 0x00;
    constexpr uint8_t kRegTempData1 = 0x0C;
    constexpr uint8_t kRegPwrMgmt0 = 0x10;
    constexpr uint8_t kRegFifoCount0 = 0x12;
    constexpr uint8_t kRegFifoData = 0x14;
    constexpr uint8_t kRegAccelConfig0 = 0x1B;
    constexpr uint8_t kRegGyroConfig0 = 0x1C;
    constexpr uint8_t kRegFifoConfig0 = 0x1D;
    constexpr uint8_t kRegFifoConfig2 = 0x20;
    constexpr uint8_t kRegFifoConfig3 = 0x21;
    constexpr uint8_t kRegFifoConfig4 = 0x22;
    constexpr uint8_t kRegTmstWomConfig = 0x23;
    constexpr uint8_t kRegWhoAmI = 0x72;
    constexpr uint8_t kRegIregAddr15_8 = 0x7C;
    constexpr uint8_t kRegIregData = 0x7E;
    constexpr uint8_t kRegMisc2 = 0x7F;

    constexpr uint8_t kWhoAmI = 0xE9;
    constexpr uint8_t kReadBit = 0x80;
    constexpr uint8_t kSoftReset = 0x02;

    constexpr uint16_t kIregSregCtrl = 0xA267;
    constexpr uint16_t kIregSmcControl0 = 0xA258;
    constexpr uint16_t kIregGyroSrcCtrl = 0xA4A6;
    constexpr uint16_t kIregGyroUiLpfBw = 0xA4AC;
    constexpr uint16_t kIregAccelSrcCtrl = 0xA57B;
    constexpr uint16_t kIregAccelUiLpfBw = 0xA583;

    constexpr uint8_t kSregBigEndian = 0x02;
    constexpr uint8_t kSmcTimestampOn = 0x61;
    constexpr uint8_t kGyroSrcFirOn = 0x3B;
    constexpr uint8_t kAccelSrcFirOn = 0x15;
    constexpr uint8_t kGyroLpfBypass = 0x80;
    constexpr uint8_t kGyroLpfQuarterOdr = 0x81;
    constexpr uint8_t kAccelLpfBypass = 0x00;
    constexpr uint8_t kAccelLpfQuarterOdr = 0x01;

    // Full scale sits in the upper bits of each config register and the rate in the low nibble
    constexpr uint8_t kOdr3200 = 0x04;
    constexpr uint8_t kAccelConfig = 0x04;
    constexpr uint8_t kGyroConfig = 0x04;

    constexpr uint8_t kPowerOn = 0x0F;

    constexpr uint8_t kFifoBypass2k = 0x07;
    constexpr uint8_t kFifoStream2k = 0x47;
    constexpr uint8_t kFifoFlush = 0xA0;
    constexpr uint8_t kFifoSensors = 0x06;
    constexpr uint8_t kFifoSensorsAndInterface = 0x07;
    constexpr uint8_t kFifoSensorsHiRes = 0x0E;
    constexpr uint8_t kFifoSensorsHiResAndInterface = 0x0F;
    constexpr uint8_t kFifoTimestamp = 0x02;
    constexpr uint8_t kTimestampMicros = 0x00;

    constexpr uint16_t kPacketBytes = 16;

    /*
     * The high resolution frame carries 20 bits per axis, and the datasheet holds it at a fixed scale whatever the full scale field says.
     * Its top sixteen bits are therefore a 16 bit reading at that fixed scale, which is the only route to a range the full scale field will not give.
     */
    constexpr uint16_t kHiResPacketBytes = 20;
    constexpr uint16_t kHiResTemperatureOffset = 13;
    constexpr uint16_t kHiResStampOffset = 15;

    // 2 kB of FIFO is 128 packets, and the read buffer has to clear that in one pass to find where the count stops
    constexpr uint16_t kMaxPackets = 160;

    constexpr uint8_t kHeaderAccel = 0x40;
    constexpr uint8_t kHeaderGyro = 0x20;
    constexpr uint8_t kHeaderHighRes = 0x10;
    constexpr uint8_t kHeaderTimestamp = 0x08;
    constexpr uint8_t kHeaderWanted = kHeaderAccel | kHeaderGyro | kHeaderTimestamp;

    // Long enough that a few parts per million of drift is tens of microseconds, well clear of the 1 us stamp step
    constexpr uint32_t kDriftRunUs = 20000000;

    // A trial that waits on a run which never started would otherwise spin forever and take the output with it
    constexpr uint32_t kWaitTimeoutUs = 500000;

    // Enough to average the bench out of a gravity measurement without taking long over it
    constexpr uint16_t kMeanSamples = 256;

    constexpr uint16_t kCaptureSamples = 600;

    constexpr uint32_t kEmitRetries = 200;
    constexpr uint32_t kEmitRetryUs = 1000;

    // The part enumerates well before a console opens the port, so every row is kept and the whole table goes out again on a period
    constexpr uint16_t kMaxRows = 72;
    constexpr uint16_t kMaxRowLength = 72;
    constexpr uint32_t kReprintPeriodUs = 5000000;

    constexpr char kHeader[] = "trial,metric,value,units\r\n";

    char g_line[96];
    char g_rows[kMaxRows][kMaxRowLength];
    uint16_t g_row_lengths[kMaxRows] = {};
    uint16_t g_rows_held = 0;
    bool g_done = false;
    uint64_t g_next_reprint_us = 0;

    uint8_t g_packets[kMaxPackets * kHiResPacketBytes];

    // Frame size the part is currently configured for, which is what a drain has to step by
    uint16_t g_packet_bytes = kPacketBytes;

    bool usbReady() {
        return hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && hUsbDeviceFS.pClassData != nullptr;
    }

    void emit(const char* line, uint16_t length) {
        for (uint32_t attempt = 0; attempt < kEmitRetries; attempt++) {
            if (CDC_Transmit_FS(reinterpret_cast<uint8_t*>(const_cast<char*>(line)), length) == USBD_OK) {
                return;
            }

            clock::delayUs(kEmitRetryUs);
        }
    }

    void record(const char* trial, const char* metric, long value, const char* units) {
        const int length = snprintf(g_line, sizeof(g_line), "%s,%s,%ld,%s\r\n", trial, metric, value, units);

        if (length <= 0 || length >= static_cast<int>(kMaxRowLength) || g_rows_held >= kMaxRows) {
            return;
        }

        for (int index = 0; index < length; index++) {
            g_rows[g_rows_held][index] = g_line[index];
        }

        g_row_lengths[g_rows_held] = static_cast<uint16_t>(length);
        g_rows_held++;
    }

    bool imuWrite(uint8_t reg, uint8_t value) {
        const uint8_t tx[2] = {reg, value};

        return hardware::kImu.write(tx, sizeof(tx)) == DeviceStatus::kOk;
    }

    bool imuRead(uint8_t reg, uint8_t* data, uint16_t length) {
        const uint8_t address = static_cast<uint8_t>(reg | kReadBit);

        return hardware::kImu.writeThenRead(&address, 1, data, length) == DeviceStatus::kOk;
    }

    // The two address bytes and the data go out together, because splitting them starts a read pre-fetch instead of a write
    bool iregWrite(uint16_t address, uint8_t value) {
        const uint8_t tx[4] = {kRegIregAddr15_8, static_cast<uint8_t>(address >> 8), static_cast<uint8_t>(address & 0xFF), value};

        if (hardware::kImu.write(tx, sizeof(tx)) != DeviceStatus::kOk) {
            return false;
        }

        clock::delayUs(10);

        return true;
    }

    // Raising chip select after the address is what starts the fetch, so the data is read back in a second transaction
    bool iregRead(uint16_t address, uint8_t& value) {
        const uint8_t tx[3] = {kRegIregAddr15_8, static_cast<uint8_t>(address >> 8), static_cast<uint8_t>(address & 0xFF)};

        if (hardware::kImu.write(tx, sizeof(tx)) != DeviceStatus::kOk) {
            return false;
        }

        clock::delayUs(10);

        if (!imuRead(kRegIregData, &value, 1)) {
            return false;
        }

        clock::delayUs(10);

        return true;
    }

    bool resetPart(uint32_t delay_us) {
        if (!imuWrite(kRegMisc2, kSoftReset)) {
            return false;
        }

        clock::delayUs(delay_us);

        return true;
    }

    bool identifies() {
        uint8_t id = 0;

        return imuRead(kRegWhoAmI, &id, 1) && id == kWhoAmI;
    }

    /// Read as records rather than bytes, which is what trialCountUnits confirms
    uint16_t fifoRecords() {
        uint8_t raw[2] = {};

        if (!imuRead(kRegFifoCount0, raw, sizeof(raw))) {
            return 0;
        }

        return static_cast<uint16_t>((static_cast<uint16_t>(raw[0]) << 8) | raw[1]);
    }

    uint16_t wordAt(const uint8_t* packet, uint16_t offset) {
        return static_cast<uint16_t>((static_cast<uint16_t>(packet[offset]) << 8) | packet[offset + 1]);
    }

    /// The stamp sits one byte later in the high resolution frame, which carries two temperature bytes ahead of it
    uint16_t stampOf(const uint8_t* packet) {
        return wordAt(packet, (g_packet_bytes == kHiResPacketBytes) ? kHiResStampOffset : 14);
    }

    int16_t axisOf(const uint8_t* packet, uint16_t offset) {
        return static_cast<int16_t>((static_cast<uint16_t>(packet[offset]) << 8) | packet[offset + 1]);
    }

    bool headerValid(uint8_t header) {
        return (header & kHeaderWanted) == kHeaderWanted;
    }

    /// False if the wait ran out, which is how a trial gives up on a run that never started
    bool waitForPackets(uint16_t packets) {
        const uint64_t started_us = clock::micros64();

        while (fifoRecords() < packets) {
            if ((clock::micros64() - started_us) > kWaitTimeoutUs) {
                return false;
            }
        }

        return true;
    }

    /// Packets read into the buffer, capped by its size
    uint16_t drain() {
        const uint16_t held = fifoRecords();
        const uint16_t wanted = (held > kMaxPackets) ? kMaxPackets : held;

        if (wanted == 0) {
            return 0;
        }

        if (!imuRead(kRegFifoData, g_packets, static_cast<uint16_t>(wanted * g_packet_bytes))) {
            return 0;
        }

        return wanted;
    }

    // Everything but the sensors, so a trial can bring those up itself and time what that costs
    bool configureQuiet(uint8_t gyro_lpf, uint8_t accel_lpf, uint8_t accel_config, bool hires) {
        g_packet_bytes = hires ? kHiResPacketBytes : kPacketBytes;

        const uint8_t sensors = hires ? kFifoSensorsHiRes : kFifoSensors;
        const uint8_t interface = hires ? kFifoSensorsHiResAndInterface : kFifoSensorsAndInterface;

        return iregWrite(kIregSregCtrl, kSregBigEndian)
            && iregWrite(kIregSmcControl0, kSmcTimestampOn)
            && imuWrite(kRegTmstWomConfig, kTimestampMicros)
            && iregWrite(kIregGyroSrcCtrl, kGyroSrcFirOn)
            && iregWrite(kIregAccelSrcCtrl, kAccelSrcFirOn)
            && iregWrite(kIregGyroUiLpfBw, gyro_lpf)
            && iregWrite(kIregAccelUiLpfBw, accel_lpf)
            && imuWrite(kRegAccelConfig0, accel_config)
            && imuWrite(kRegGyroConfig0, kGyroConfig)
            && imuWrite(kRegFifoConfig0, kFifoBypass2k)
            && imuWrite(kRegFifoConfig4, kFifoTimestamp)
            && imuWrite(kRegFifoConfig3, sensors)
            && imuWrite(kRegFifoConfig3, interface)
            && imuWrite(kRegFifoConfig0, kFifoStream2k);
    }

    bool startSensors() {
        return imuWrite(kRegPwrMgmt0, kPowerOn);
    }

    bool stopSensors() {
        return imuWrite(kRegPwrMgmt0, 0);
    }

    bool flushFifo() {
        return imuWrite(kRegFifoConfig2, kFifoFlush);
    }

    /// Reset, configure, power the sensors and clear the startup transient out of the FIFO
    bool bringUp(uint8_t accel_config, bool hires = false) {
        resetPart(20000);

        if (!configureQuiet(kGyroLpfQuarterOdr, kAccelLpfQuarterOdr, accel_config, hires)) {
            return false;
        }

        if (!startSensors()) {
            return false;
        }

        // Gyro drive needs 35 ms from enable, well past the point the FIFO starts filling
        clock::delayUs(50000);

        return flushFifo();
    }

    /// Mean of each axis over a run, which averages the bench out of a gravity measurement
    bool meanAxes(int32_t out[6]) {
        int64_t sums[6] = {};
        uint16_t taken = 0;

        flushFifo();

        const uint64_t started_us = clock::micros64();

        while (taken < kMeanSamples) {
            if ((clock::micros64() - started_us) > kWaitTimeoutUs) {
                return false;
            }

            const uint16_t held = drain();

            for (uint16_t index = 0; index < held && taken < kMeanSamples; index++) {
                const uint8_t* packet = &g_packets[index * g_packet_bytes];

                if (!headerValid(packet[0])) {
                    continue;
                }

                // The high resolution frame keeps the same six axes in the same places, with its extra bits appended past the timestamp
                for (uint16_t axis = 0; axis < 6; axis++) {
                    sums[axis] += axisOf(packet, static_cast<uint16_t>(1 + axis * 2));
                }

                taken++;
            }
        }

        for (uint16_t axis = 0; axis < 6; axis++) {
            out[axis] = static_cast<int32_t>(sums[axis] / taken);
        }

        return true;
    }

    /// Shortest post-reset wait that still answers, which is the figure the driver needs
    void trialResetDelay() {
        for (uint32_t delay_us = 50; delay_us <= 20000; delay_us *= 2) {
            if (resetPart(delay_us) && identifies()) {
                record("reset", "min_wait", static_cast<long>(delay_us), "us");
                return;
            }
        }

        record("reset", "min_wait", -1, "us");
    }

    /*
     * Every configuration write is read back, since a field that never landed and a field whose encoding is not what the map says look identical from outside.
     * SREG_CTRL sits in a different indirect bank to the filter registers, so a bank base that is wrong shows up as one readback failing while the others hold.
     */
    void trialConfigReadback() {
        uint8_t value = 0;

        resetPart(20000);
        configureQuiet(kGyroLpfQuarterOdr, kAccelLpfQuarterOdr, kAccelConfig, false);

        if (imuRead(kRegAccelConfig0, &value, 1)) {
            record("config", "accel_config0", static_cast<long>(value), "raw");
        }

        if (imuRead(kRegGyroConfig0, &value, 1)) {
            record("config", "gyro_config0", static_cast<long>(value), "raw");
        }

        if (iregRead(kIregSregCtrl, value)) {
            record("config", "sreg_ctrl", static_cast<long>(value), "raw");
        }

        if (iregRead(kIregGyroUiLpfBw, value)) {
            record("config", "gyro_lpf", static_cast<long>(value), "raw");
        }

        if (iregRead(kIregAccelUiLpfBw, value)) {
            record("config", "accel_lpf", static_cast<long>(value), "raw");
        }

        if (iregRead(kIregGyroSrcCtrl, value)) {
            record("config", "gyro_src", static_cast<long>(value), "raw");
        }

        if (iregRead(kIregAccelSrcCtrl, value)) {
            record("config", "accel_src", static_cast<long>(value), "raw");
        }
    }

    /// Time from powering the sensors to the first packet the FIFO will give up
    void trialStartup() {
        resetPart(20000);
        configureQuiet(kGyroLpfQuarterOdr, kAccelLpfQuarterOdr, kAccelConfig, false);
        flushFifo();

        const uint64_t started_us = clock::micros64();

        startSensors();

        while ((clock::micros64() - started_us) < 200000) {
            if (fifoRecords() > 0) {
                record("startup", "first_packet", static_cast<long>(clock::micros64() - started_us), "us");
                return;
            }
        }

        record("startup", "first_packet", -1, "us");
    }

    /// Reading the count as records and then reading that many records only stays self consistent if the count really is records
    void trialCountUnits() {
        if (!waitForPackets(32)) {
            record("units", "no_data", 1, "flag");
            return;
        }

        const uint16_t held = fifoRecords();
        const uint16_t read = drain();

        record("units", "count", static_cast<long>(held), "raw");
        record("units", "read", static_cast<long>(read), "packets");

        uint16_t valid = 0;
        uint16_t stepped = 0;
        uint16_t previous = 0;

        for (uint16_t index = 0; index < read; index++) {
            const uint8_t* packet = &g_packets[index * kPacketBytes];

            if (!headerValid(packet[0])) {
                continue;
            }

            valid++;

            const uint16_t stamp = stampOf(packet);

            // One period is 312 or 313 us, so anything in that band is a frame following the one before it
            if (index > 0 && static_cast<uint16_t>(stamp - previous) >= 310 && static_cast<uint16_t>(stamp - previous) <= 315) {
                stepped++;
            }

            previous = stamp;
        }

        record("units", "valid_headers", static_cast<long>(valid), "packets");
        record("units", "good_steps", static_cast<long>(stepped), "packets");
    }

    /*
     * One long run gives three separate answers.
     * The packet count against the tick is the real output rate, the span of the device stamps against the same tick is the offset between the two clocks, and the widest and narrowest stamp steps are the jitter the driver has to tolerate.
     */
    void trialDriftAndRate() {
        uint64_t stamp_span_us = 0;
        uint32_t packets = 0;
        uint32_t min_step_us = 0xFFFFFFFF;
        uint32_t max_step_us = 0;
        uint16_t previous_stamp = 0;
        bool have_previous = false;
        uint64_t started_ticks = 0;
        uint64_t ended_ticks = 0;

        const uint64_t started_us = clock::micros64();

        while ((clock::micros64() - started_us) < kDriftRunUs) {
            const uint16_t held = drain();

            if (held == 0) {
                continue;
            }

            for (uint16_t index = 0; index < held; index++) {
                const uint8_t* packet = &g_packets[index * kPacketBytes];

                if (!headerValid(packet[0])) {
                    continue;
                }

                const uint16_t stamp = stampOf(packet);

                if (have_previous) {
                    const uint32_t step = static_cast<uint16_t>(stamp - previous_stamp);

                    // A step far past one period is the FIFO having wrapped, which would poison the span
                    if (step < 1000) {
                        stamp_span_us += step;

                        if (step < min_step_us) {
                            min_step_us = step;
                        }

                        if (step > max_step_us) {
                            max_step_us = step;
                        }
                    }
                } else {
                    started_ticks = clock::ticks64();
                    have_previous = true;
                }

                previous_stamp = stamp;
                packets++;
            }

            ended_ticks = clock::ticks64();
        }

        const uint64_t tick_span_us = (ended_ticks - started_ticks) / (clock::kTicksPerSecond / 1000000U);

        record("rate", "packets", static_cast<long>(packets), "count");
        record("rate", "tick_span", static_cast<long>(tick_span_us), "us");

        // Reported as milli-hertz so the fraction survives an integer
        if (tick_span_us > 0 && packets > 1) {
            record("rate", "measured", static_cast<long>((static_cast<uint64_t>(packets - 1) * 1000000000ULL) / tick_span_us), "mHz");
        }

        record("drift", "stamp_span", static_cast<long>(stamp_span_us), "us");

        // Positive means the device stamp runs fast against the board tick
        if (tick_span_us > 0) {
            const int64_t error_us = static_cast<int64_t>(stamp_span_us) - static_cast<int64_t>(tick_span_us);
            record("drift", "offset", static_cast<long>(error_us), "us");
            record("drift", "rate", static_cast<long>((error_us * 1000000) / static_cast<int64_t>(tick_span_us)), "ppm");
        }

        record("drift", "min_step", static_cast<long>(min_step_us == 0xFFFFFFFF ? 0 : min_step_us), "us");
        record("drift", "max_step", static_cast<long>(max_step_us), "us");
    }

    /// What one drain actually costs on the bus, which is what sets the batch size the flight loop can afford
    void trialDrainCost() {
        static constexpr uint16_t kSizes[] = {8, 16, 32};

        for (uint16_t size : kSizes) {
            if (!waitForPackets(size)) {
                record("drain", "timeout", static_cast<long>(size), "packets");
                continue;
            }

            const uint64_t started_us = clock::micros64();
            const bool ok = imuRead(kRegFifoData, g_packets, static_cast<uint16_t>(size * kPacketBytes));
            const uint64_t elapsed_us = clock::micros64() - started_us;

            record(ok ? "drain" : "drain_failed", "packets", static_cast<long>(size), "count");
            record("drain", "elapsed", static_cast<long>(elapsed_us), "us");
        }
    }

    /*
     * Letting the FIFO fill says how deep it really is, and what the count does once it is full says whether stream mode overwrites the oldest or stops.
     * The span still held against how long it was left filling is the proof: an overwriting FIFO holds only its own depth however long it is ignored.
     */
    void trialDepthAndLoss() {
        flushFifo();

        const uint64_t flushed_us = clock::micros64();
        uint16_t highest = 0;

        while ((clock::micros64() - flushed_us) < 200000) {
            const uint16_t held = fifoRecords();

            if (held > highest) {
                highest = held;
            }
        }

        record("fifo", "max_count", static_cast<long>(highest), "raw");

        const uint16_t read = drain();

        if (read == 0) {
            return;
        }

        record("fifo", "read", static_cast<long>(read), "packets");
        record("fifo", "span", static_cast<long>(static_cast<uint16_t>(stampOf(&g_packets[(read - 1) * kPacketBytes]) - stampOf(&g_packets[0]))), "us");
        record("fifo", "filled_for", static_cast<long>(clock::micros64() - flushed_us), "us");
    }

    /// Gravity measured at each full scale setting, which maps the field to a real scale rather than to the one the table names
    void trialFullScale() {
        for (uint8_t selection = 0; selection <= 4; selection++) {
            const uint8_t config = static_cast<uint8_t>((selection << 4) | kOdr3200);

            if (!bringUp(config)) {
                record("scale", "bring_up_failed", static_cast<long>(selection), "sel");
                continue;
            }

            int32_t mean[6] = {};

            if (!meanAxes(mean)) {
                record("scale", "no_data", static_cast<long>(selection), "sel");
                continue;
            }

            const int64_t squared = (static_cast<int64_t>(mean[0]) * mean[0]) + (static_cast<int64_t>(mean[1]) * mean[1]) + (static_cast<int64_t>(mean[2]) * mean[2]);

            record("scale", "selection", static_cast<long>(selection), "sel");
            record("scale", "counts_per_g", static_cast<long>(sqrtf(static_cast<float>(squared))), "count");
        }

        bringUp(kAccelConfig);
    }

    /// The packet carries one temperature byte where the registers carry two, and the byte's scale is not given
    void trialTemperature() {
        uint8_t registers[2] = {};

        if (!waitForPackets(1)) {
            return;
        }

        if (drain() == 0 || !imuRead(kRegTempData1, registers, sizeof(registers))) {
            return;
        }

        const int16_t wide = static_cast<int16_t>((static_cast<uint16_t>(registers[0]) << 8) | registers[1]);

        record("temp", "packet_byte", static_cast<long>(static_cast<int8_t>(g_packets[13])), "count");
        record("temp", "register", static_cast<long>(wide), "count");

        // The register scale is known, so this is the reading the packet byte has to reproduce
        record("temp", "register_c", static_cast<long>((wide / 128) + 25), "degC");
    }

    /// At rest the spread is the dither the quantiser gets, which decides whether a steady small rate is representable at all
    void trialNoise() {
        static constexpr uint16_t kSamples = 512;
        static const char* kNames[] = {"ax", "ay", "az", "gx", "gy", "gz"};

        int64_t sums[6] = {};
        int64_t squares[6] = {};
        uint16_t taken = 0;

        flushFifo();

        const uint64_t started_us = clock::micros64();

        while (taken < kSamples) {
            if ((clock::micros64() - started_us) > kWaitTimeoutUs) {
                return;
            }

            const uint16_t held = drain();

            for (uint16_t index = 0; index < held && taken < kSamples; index++) {
                const uint8_t* packet = &g_packets[index * kPacketBytes];

                if (!headerValid(packet[0])) {
                    continue;
                }

                for (uint16_t axis = 0; axis < 6; axis++) {
                    const int64_t value = axisOf(packet, static_cast<uint16_t>(1 + axis * 2));
                    sums[axis] += value;
                    squares[axis] += value * value;
                }

                taken++;
            }
        }

        for (uint16_t axis = 0; axis < 6; axis++) {
            const int64_t mean = sums[axis] / taken;
            const int64_t variance = (squares[axis] / taken) - (mean * mean);

            record(kNames[axis], "mean", static_cast<long>(mean), "count");

            // Milli-counts, since the interesting figure is a fraction of one step
            record(kNames[axis], "rms", static_cast<long>(variance <= 0 ? 0 : static_cast<int64_t>(1000.0f * sqrtf(static_cast<float>(variance)))), "mcount");
        }
    }

    /*
     * The widest full scale setting measured the same as the one below it, while every narrower setting came out where the table says.
     * The config register reads back correctly, so the setting is landing and something downstream of it is not honouring the widest range.
     * Reading the data registers rather than the FIFO says which: a register path at the wide scale puts the limit in the FIFO, and one that matches the FIFO puts it in the part.
     */
    void trialRegisterScale() {
        if (!bringUp(kAccelConfig)) {
            return;
        }

        int64_t sums[3] = {};

        for (uint16_t sample = 0; sample < kMeanSamples; sample++) {
            uint8_t raw[6] = {};

            if (!imuRead(kRegAccelDataX1, raw, sizeof(raw))) {
                return;
            }

            for (uint16_t axis = 0; axis < 3; axis++) {
                sums[axis] += static_cast<int16_t>((static_cast<uint16_t>(raw[axis * 2]) << 8) | raw[axis * 2 + 1]);
            }

            // A read faster than the output rate would just take the same sample twice
            clock::delayUs(400);
        }

        int64_t squared = 0;

        for (uint16_t axis = 0; axis < 3; axis++) {
            const int64_t mean = sums[axis] / kMeanSamples;
            squared += mean * mean;
        }

        record("reg_scale", "counts_per_g", static_cast<long>(sqrtf(static_cast<float>(squared))), "count");
    }

    /*
     * The high resolution frame is held at a fixed scale whatever the full scale field says, so its top sixteen bits are a reading at that scale.
     * If gravity comes back at half the counts the 16 bit frame gives, this frame carries the wide range the full scale field will not.
     */
    void trialHighRes() {
        if (!bringUp(kAccelConfig, true)) {
            record("hires", "bring_up_failed", 1, "flag");
            return;
        }

        if (!waitForPackets(8)) {
            record("hires", "no_data", 1, "flag");
            return;
        }

        const uint16_t read = drain();

        if (read == 0) {
            return;
        }

        record("hires", "header", static_cast<long>(g_packets[0]), "raw");
        record("hires", "high_res_bit", static_cast<long>((g_packets[0] & kHeaderHighRes) != 0 ? 1 : 0), "flag");
        record("hires", "step", static_cast<long>(static_cast<uint16_t>(stampOf(&g_packets[g_packet_bytes]) - stampOf(&g_packets[0]))), "us");

        int32_t mean[6] = {};

        if (!meanAxes(mean)) {
            record("hires", "no_mean", 1, "flag");
            return;
        }

        const int64_t squared = (static_cast<int64_t>(mean[0]) * mean[0]) + (static_cast<int64_t>(mean[1]) * mean[1]) + (static_cast<int64_t>(mean[2]) * mean[2]);

        record("hires", "counts_per_g", static_cast<long>(sqrtf(static_cast<float>(squared))), "count");
        record("hires", "temperature", static_cast<long>(static_cast<int16_t>(wordAt(g_packets, kHiResTemperatureOffset))), "count");

        bringUp(kAccelConfig);
    }

    /*
     * A drain that arrives after the FIFO has filled is the case the driver reports as an overrun, and what it hands back then decides whether an overrun only loses samples or corrupts the batch.
     * Every header and every step is checked across the whole read, since a first run returned a span far shorter than the packet count called for.
     */
    void trialOverflowIntegrity() {
        flushFifo();

        // Well past the depth, so the part has been overwriting for most of the wait
        clock::delayUs(200000);

        const uint16_t read = drain();

        if (read == 0) {
            return;
        }

        uint16_t valid = 0;
        uint16_t stepped = 0;
        uint16_t previous = 0;

        for (uint16_t index = 0; index < read; index++) {
            const uint8_t* packet = &g_packets[index * g_packet_bytes];

            if (headerValid(packet[0])) {
                valid++;
            }

            const uint16_t stamp = stampOf(packet);

            if (index > 0 && static_cast<uint16_t>(stamp - previous) >= 310 && static_cast<uint16_t>(stamp - previous) <= 315) {
                stepped++;
            }

            previous = stamp;
        }

        record("overflow", "read", static_cast<long>(read), "packets");
        record("overflow", "valid_headers", static_cast<long>(valid), "packets");
        record("overflow", "good_steps", static_cast<long>(stepped), "packets");
        record("overflow", "span", static_cast<long>(static_cast<uint16_t>(stampOf(&g_packets[(read - 1) * g_packet_bytes]) - stampOf(&g_packets[0]))), "us");
    }

    // Full scale goes last, since the sweep leaves the part on whatever setting it finished with
    void runTable() {
        trialResetDelay();
        trialConfigReadback();
        trialStartup();

        bringUp(kAccelConfig);

        trialCountUnits();
        trialDriftAndRate();
        trialDrainCost();
        trialDepthAndLoss();
        trialTemperature();
        trialNoise();
        trialOverflowIntegrity();
        trialFullScale();
        trialRegisterScale();
        trialHighRes();

        stopSensors();
    }

    /*
     * One window with the filters in and one with them bypassed, back to back, with a tap on the board covering both.
     * The delay is the offset between the two edges, which is the only way to reach a group delay the datasheet does not publish.
     */
    void runCapture() {
        static constexpr uint8_t kGyroSettings[] = {kGyroLpfBypass, kGyroLpfQuarterOdr};
        static constexpr uint8_t kAccelSettings[] = {kAccelLpfBypass, kAccelLpfQuarterOdr};

        emit("window,stamp,az,gx\r\n", 20);

        for (uint16_t window = 0; window < 2; window++) {
            resetPart(20000);
            configureQuiet(kGyroSettings[window], kAccelSettings[window], kAccelConfig, false);
            startSensors();
            clock::delayUs(50000);
            flushFifo();

            uint16_t taken = 0;

            while (taken < kCaptureSamples) {
                const uint16_t held = drain();

                for (uint16_t index = 0; index < held && taken < kCaptureSamples; index++) {
                    const uint8_t* packet = &g_packets[index * kPacketBytes];

                    if (!headerValid(packet[0])) {
                        continue;
                    }

                    const int length = snprintf(g_line, sizeof(g_line), "%u,%u,%d,%d\r\n", static_cast<unsigned>(window), static_cast<unsigned>(stampOf(packet)),
                        static_cast<int>(axisOf(packet, 5)), static_cast<int>(axisOf(packet, 7)));

                    if (length > 0) {
                        emit(g_line, static_cast<uint16_t>(length));
                    }

                    taken++;
                }
            }
        }

        stopSensors();
    }

} // namespace

void app_setup(void) {
    hardware::startDevices();
}

void app_loop(void) {
    if (!usbReady()) {
        return;
    }

    if (kCaptureGroupDelay) {
        runCapture();
        return;
    }

    if (!g_done) {
        runTable();
        g_done = true;
    }

    // Every row is already measured, so the table repeats rather than the run
    const uint64_t now_us = clock::micros64();

    // A stopped clock reads zero forever, which would hold the next table permanently in the future and take the output down with it
    if (clock::ready() && now_us < g_next_reprint_us) {
        return;
    }

    g_next_reprint_us = now_us + kReprintPeriodUs;

    emit(kHeader, sizeof(kHeader) - 1);

    for (uint16_t row = 0; row < g_rows_held; row++) {
        emit(g_rows[row], g_row_lengths[row]);
    }
}
