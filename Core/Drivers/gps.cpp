/**
 * @file gps.cpp
 * @brief SAM-M8Q GNSS receiver driver
 */
#include "gps.h"

#include "main.h"

#include "clock.h"

/*
 * Written by claude. Custom, to include the gps timestamping behaviour
 * The receiver is put into UBX only and left to push one navigation solution per interval into its own buffer, which the driver empties a chunk at a time.
 * Chunks rather than whole messages, because a message is a hundred bytes and the bus is slow enough that holding it for one would outlast what the other devices on the board can wait.
 *
 * The pulse is what makes the receiver a clock rather than a position sensor. Its rising edge falls on a whole second of GPS time and is stamped against the local tick in the interrupt, which places it to well under a microsecond.
 * The edge carries no label of its own, so the message behind it supplies one: a solution names the second its own time of week falls in, and the edge standing in that second is the one it names. An edge younger than the solution's offset into its second belongs to the next second instead, and is left alone until the message that names it arrives.
 * A named edge is therefore a local tick and an exact GPS instant measured against each other, one a second. That pair is the whole of what the receiver can offer a clock, and drawing a line through a run of them is what turns it into a rate and an offset. That line is the caller's to fit, since the driver's part ends at the pair.
 * Between edges the solution is dated by carrying the last one forward, which costs only the local oscillator's error over under a second.
 */

namespace {

    /// Bytes waiting, high byte first. The stream itself is read from the register behind them
    constexpr uint8_t kRegPending = 0xFD;
    constexpr uint8_t kRegStream = 0xFF;

    constexpr uint8_t kSync1 = 0xB5;
    constexpr uint8_t kSync2 = 0x62;

    constexpr uint8_t kClassNav = 0x01;
    constexpr uint8_t kClassAck = 0x05;
    constexpr uint8_t kClassCfg = 0x06;

    constexpr uint8_t kIdNavPvt = 0x07;
    constexpr uint8_t kIdAckNak = 0x00;
    constexpr uint8_t kIdAckAck = 0x01;

    constexpr uint8_t kIdCfgPort = 0x00;
    constexpr uint8_t kIdCfgMessage = 0x01;
    constexpr uint8_t kIdCfgRate = 0x08;
    constexpr uint8_t kIdCfgTimePulse = 0x31;

    /// Sync bytes, class, id, length and the two checksum bytes
    constexpr uint16_t kFrameOverhead = 8;

    /// Longest configuration message the driver sends, which is the time pulse's
    constexpr uint16_t kMaxConfigPayload = 32;

    constexpr uint16_t kPvtBytes = 92;

    /// Byte offsets into the navigation solution
    constexpr uint16_t kPvtItow = 0;
    constexpr uint16_t kPvtTimeAccuracy = 12;
    constexpr uint16_t kPvtFixType = 20;
    constexpr uint16_t kPvtFlags = 21;
    constexpr uint16_t kPvtSatellites = 23;
    constexpr uint16_t kPvtLongitude = 24;
    constexpr uint16_t kPvtLatitude = 28;
    constexpr uint16_t kPvtHeightMsl = 36;
    constexpr uint16_t kPvtHorizontalAccuracy = 40;
    constexpr uint16_t kPvtVerticalAccuracy = 44;
    constexpr uint16_t kPvtVelocityNorth = 48;
    constexpr uint16_t kPvtVelocityEast = 52;
    constexpr uint16_t kPvtVelocityDown = 56;

    /// The receiver's own word on whether the solution is usable, which a fix type on its own does not give
    constexpr uint8_t kPvtFixOk = 0x01;

    /// Byte count reads per solution, so a message is found soon after it is put there rather than a whole interval later
    constexpr uint32_t kPollsPerSolution = 4;

    /// Solution intervals without one arriving before the receiver counts as dead
    constexpr uint32_t kStallIntervals = 4;

    constexpr uint8_t kMaxRateHz = 10;

    constexpr uint32_t kMsPerSecond = 1000;
    constexpr uint64_t kTicksPerMs = clock::kTicksPerSecond / kMsPerSecond;

    /// Longest a solution may take to reach the driver and still name the edge it stands behind
    constexpr uint64_t kMaxLatencyTicks = 500 * kTicksPerMs;

    /// Furthest a solution is dated from the last named edge. Past this the local oscillator's own error is what the date is made of
    constexpr uint32_t kMaxCarryMs = 2000;

    /// Max config ack response time
    constexpr uint32_t kAckTimeoutUs = 500000;

    /// Config messages are 40 bytes and need longer to be communicated
    constexpr uint32_t kConfigTimeoutMs = 20;

    /// Repeat attempts to configure the receiver
    constexpr uint8_t kConfigAttempts = 3;

    constexpr uint16_t kPpsPin = GPIO_PIN_4;

    /// Below the clock epoch and the pyro cutoff, above the sample captures. The stamp is taken on entry, so anything that delays entry lands straight in the edge's placement
    constexpr uint32_t kPpsIrqPriority = 2;

    /// Instance holding the pulse line
    Gps* g_owner = nullptr;

    uint32_t readU32(const uint8_t* payload, uint16_t offset) {
        return static_cast<uint32_t>(payload[offset]) | (static_cast<uint32_t>(payload[offset + 1]) << 8) | (static_cast<uint32_t>(payload[offset + 2]) << 16) | (static_cast<uint32_t>(payload[offset + 3]) << 24);
    }

    int32_t readI32(const uint8_t* payload, uint16_t offset) {
        return static_cast<int32_t>(readU32(payload, offset));
    }

    /// 8 bit Fletcher over everything between the sync bytes and the checksum itself
    void checksum(const uint8_t* data, uint16_t length, uint8_t& a, uint8_t& b) {
        a = 0;
        b = 0;

        for (uint16_t index = 0; index < length; index++) {
            a = static_cast<uint8_t>(a + data[index]);
            b = static_cast<uint8_t>(b + a);
        }
    }

} // namespace

Gps::Gps(uint8_t rate_hz)
    : rate_hz_(rate_hz) {
}

bool Gps::attach(i2c::Bus bus) {
    detach();

    bus_ = bus;

    if (!clock::ready()) {
        status_ = DeviceStatus::kClockStopped;
        return false;
    }

    if (rate_hz_ == 0 || rate_hz_ > kMaxRateHz) {
        status_ = DeviceStatus::kBadConfiguration;
        return false;
    }

    // Nothing acknowledges the address if the module is absent, which the byte count register is enough to find out
    uint16_t waiting = 0;

    if (!readPending(waiting)) {
        status_ = DeviceStatus::kNoResponse;
        return false;
    }

    if (!startPulse()) {
        status_ = DeviceStatus::kBadConfiguration;
        return false;
    }

    /* UBX both ways. The receiver comes up sending NMEA, which is several hundred bytes a second of text this driver would read and throw away.
     * The address is carried in bits 7:1 of the mode word.
     */
    const uint8_t port[] = {
        0x00, 0x00, 0x00, 0x00,
        static_cast<uint8_t>(kAddress << 1), 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x01, 0x00,
        0x01, 0x00,
        0x00, 0x00, 0x00, 0x00,
    };

    const uint16_t interval_ms = static_cast<uint16_t>(kMsPerSecond / rate_hz_);

    // One solution per measurement, timed against GPS rather than UTC so the time of week needs no leap second to read
    const uint8_t rate[] = {
        static_cast<uint8_t>(interval_ms), static_cast<uint8_t>(interval_ms >> 8),
        0x01, 0x00,
        0x01, 0x00,
    };

    // The solution, on every measurement, to the port this arrived on
    const uint8_t message[] = {kClassNav, kIdNavPvt, 0x01};

    /* No pulse at all until the receiver holds GNSS time, so an edge that reaches the pin is always one worth naming. A free running pulse would look identical and carry nothing.
     * Rising edge on the whole second of GPS time, 100 ms long. The cable delay is left at zero, since a fixed offset falls straight out of a rate measured between edges.
     */
    const uint8_t pulse[] = {
        0x00, 0x01, 0x00, 0x00,
        0x00, 0x00,
        0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x40, 0x42, 0x0F, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0xA0, 0x86, 0x01, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0xF7, 0x00, 0x00, 0x00,
    };

    // configure() sets kWrongDevice on a receiver that will not acknowledge, kBusError on a transfer that broke down
    const bool ready = configure(kClassCfg, kIdCfgPort, port, sizeof(port))
        && configure(kClassCfg, kIdCfgRate, rate, sizeof(rate))
        && configure(kClassCfg, kIdCfgMessage, message, sizeof(message))
        && configure(kClassCfg, kIdCfgTimePulse, pulse, sizeof(pulse));

    if (!ready) {
        stopPulse();
        return false;
    }

    poll_interval_ticks_ = clock::kTicksPerSecond / (rate_hz_ * kPollsPerSolution);
    stall_ticks_ = (clock::kTicksPerSecond / rate_hz_) * kStallIntervals;
    next_poll_ticks_ = clock::ticks64();
    last_result_ticks_ = clock::ticks64();

    attached_ = true;

    // A receiver still trying to acquire is fine. Lock is read per sample from epoch_ticks and type
    status_ = DeviceStatus::kOk;

    return true;
}

void Gps::detach() {
    abandonStep();
    stopPulse();

    attached_ = false;
    status_ = DeviceStatus::kNotAttached;

    sample_ = {};
    pps_ = {};

    frame_length_ = 0;
    frame_taken_ = 0;
    frame_class_ = 0;
    frame_id_ = 0;
    checksum_a_ = 0;
    checksum_b_ = 0;
    parse_ = Parse::kSync1;

    ack_class_ = 0;
    ack_id_ = 0;
    acked_ = false;
    nacked_ = false;

    pps_ticks_ = 0;
    pps_count_ = 0;
    pps_named_ = 0;

    pending_ = 0;
    streaming_ = false;
    chunk_length_ = 0;
    rejected_ = 0;

    next_poll_ticks_ = 0;
    last_result_ticks_ = 0;
    poll_interval_ticks_ = 0;
    stall_ticks_ = 0;
}

void Gps::update(const clock::Tick& tick) {
    if (!attached_) {
        return;
    }

    if (i2c::busy(bus_)) {
        return;
    }

    const uint32_t pushed = samples_.end();

    if (step_ != Step::kIdle) {
        finishStep();
    }

    const uint64_t now = tick.now_ticks;

    if (samples_.end() != pushed) {
        last_result_ticks_ = now;
    }

    startStep(now);

    // The receiver is answering but not providing solutions
    if (step_ == Step::kIdle && pending_ == 0 && (now - last_result_ticks_) > stall_ticks_) {
        status_ = DeviceStatus::kStalled;
    }
}

const Gps::SampleFeed& Gps::samples() const {
    return samples_;
}

const Gps::PpsFeed& Gps::ppsEdges() const {
    return pps_edges_;
}

uint32_t Gps::rejected() const {
    return rejected_;
}

DeviceStatus Gps::status() const {
    return status_;
}

void Gps::onPps(uint64_t time_ticks) {
    pps_ticks_ = time_ticks;
    pps_count_++;
}

uint32_t Gps::sampleId() const {
    return sample_.id;
}

Gps::Sample Gps::sample() const {
    return sample_;
}

Gps::Reading Gps::reading() const {
    return reading(sample_);
}

Gps::Reading Gps::reading(Sample sample) const {
    return {
        sample.time_ticks,
        sample.epoch_ticks,
        sample.id,
        sample.itow_ms,
        sample.latitude,
        sample.longitude,
        static_cast<float>(sample.height_msl) / 1000.0f,
        {static_cast<float>(sample.velocity_north) / 1000.0f, static_cast<float>(sample.velocity_east) / 1000.0f, static_cast<float>(sample.velocity_down) / 1000.0f},
        static_cast<float>(sample.horizontal_accuracy) / 1000.0f,
        static_cast<float>(sample.vertical_accuracy) / 1000.0f,
        sample.satellites,
        sample.type,
    };
}

Gps::Pps Gps::pps() const {
    return pps_;
}

bool Gps::configure(uint8_t message_class, uint8_t message_id, const uint8_t* payload, uint16_t length) {
    if (length > kMaxConfigPayload) {
        status_ = DeviceStatus::kBadConfiguration;
        return false;
    }

    uint8_t frame[kFrameOverhead + kMaxConfigPayload] = {};

    frame[0] = kSync1;
    frame[1] = kSync2;
    frame[2] = message_class;
    frame[3] = message_id;
    frame[4] = static_cast<uint8_t>(length);
    frame[5] = static_cast<uint8_t>(length >> 8);

    for (uint16_t index = 0; index < length; index++) {
        frame[6 + index] = payload[index];
    }

    uint8_t a = 0;
    uint8_t b = 0;
    checksum(&frame[2], static_cast<uint16_t>(length + 4), a, b);

    frame[6 + length] = a;
    frame[7 + length] = b;

    for (uint8_t attempt = 0; attempt < kConfigAttempts; attempt++) {
        if (!drain() || i2c::transmit(bus_, kAddress, frame, static_cast<uint16_t>(kFrameOverhead + length), kConfigTimeoutMs) != DeviceStatus::kOk) {
            status_ = DeviceStatus::kBusError;
            return false;
        }

        if (awaitAck(message_class, message_id, kAckTimeoutUs)) {
            return true;
        }

        if (status_ == DeviceStatus::kBusError) {
            return false;
        }

        // A refusal is an answer
        if (nacked_) {
            break;
        }
    }

    // Refused or never answered
    status_ = DeviceStatus::kWrongDevice;

    return false;
}

bool Gps::drain() {
    if (!readPending(pending_)) {
        return false;
    }

    streaming_ = false;

    // Not parsed
    while (pending_ > 0) {
        const uint16_t wanted = (pending_ < kChunkBytes) ? pending_ : kChunkBytes;
        uint8_t chunk[kChunkBytes] = {};

        if (!streaming_) {
            if (i2c::transmit(bus_, kAddress, &kRegStream, 1) != DeviceStatus::kOk) {
                return false;
            }

            streaming_ = true;
        }

        if (i2c::receive(bus_, kAddress, chunk, wanted) != DeviceStatus::kOk) {
            streaming_ = false;
            return false;
        }

        pending_ = static_cast<uint16_t>(pending_ - wanted);
    }

    streaming_ = false;
    parse_ = Parse::kSync1;

    return true;
}

bool Gps::readPending(uint16_t& pending) {
    uint8_t bytes[2] = {};

    // A STOP after the address sends the pointer back to the stream. Read in one operation
    if (i2c::readRegister(bus_, kAddress, kRegPending, bytes, sizeof(bytes)) != DeviceStatus::kOk) {
        return false;
    }

    pending = static_cast<uint16_t>((static_cast<uint16_t>(bytes[0]) << 8) | bytes[1]);

    return true;
}

bool Gps::readChunk() {
    if (!streaming_) {
        const uint8_t reg = kRegStream;

        if (i2c::transmit(bus_, kAddress, &reg, 1) != DeviceStatus::kOk) {
            return false;
        }

        streaming_ = true;
    }

    const uint16_t wanted = (pending_ < kChunkBytes) ? pending_ : kChunkBytes;
    uint8_t chunk[kChunkBytes] = {};

    if (i2c::receive(bus_, kAddress, chunk, wanted) != DeviceStatus::kOk) {
        streaming_ = false;
        return false;
    }

    pending_ = static_cast<uint16_t>(pending_ - wanted);

    for (uint16_t index = 0; index < wanted; index++) {
        parse(chunk[index]);
    }

    return true;
}

void Gps::finishStep() {
    const Step step = step_;
    step_ = Step::kIdle;

    if (i2c::result(bus_) != DeviceStatus::kOk) {
        streaming_ = false;
        status_ = DeviceStatus::kBusError;
        return;
    }

    switch (step) {
        case Step::kCounting:
            pending_ = static_cast<uint16_t>((static_cast<uint16_t>(count_[0]) << 8) | count_[1]);

            // The count read leaves the pointer off the stream
            streaming_ = false;
            break;

        case Step::kPointing:
            streaming_ = true;
            break;

        case Step::kReading:
            pending_ = static_cast<uint16_t>(pending_ - chunk_length_);

            for (uint16_t index = 0; index < chunk_length_; index++) {
                parse(chunk_[index]);
            }

            break;

        case Step::kIdle:
            break;
    }
}

void Gps::startStep(uint64_t now) {

    if (pending_ == 0) {
        if (now >= next_poll_ticks_ && i2c::readRegisterAsync(bus_, kAddress, kRegPending, count_, sizeof(count_))) {
            next_poll_ticks_ = now + poll_interval_ticks_;
            step_ = Step::kCounting;
        }

        return;
    }

    if (!streaming_) {
        if (i2c::transmitAsync(bus_, kAddress, &kRegStream, 1)) {
            step_ = Step::kPointing;
        }

        return;
    }

    chunk_length_ = (pending_ < kChunkBytes) ? pending_ : kChunkBytes;

    if (i2c::receiveAsync(bus_, kAddress, chunk_, chunk_length_)) {
        step_ = Step::kReading;
    }
}

void Gps::abandonStep() {
    // Aborted if past the timeout boundary
    while (step_ != Step::kIdle && i2c::busy(bus_)) {
    }

    step_ = Step::kIdle;
}

void Gps::parse(uint8_t byte) {
    switch (parse_) {
        case Parse::kSync1:
            parse_ = (byte == kSync1) ? Parse::kSync2 : Parse::kSync1;
            break;

        case Parse::kSync2:
            // A run of sync bytes leaves the frame waiting on the second rather than starting over
            parse_ = (byte == kSync2) ? Parse::kClass : ((byte == kSync1) ? Parse::kSync2 : Parse::kSync1);
            break;

        case Parse::kClass:
            frame_class_ = byte;
            checksum_a_ = byte;
            checksum_b_ = byte;
            parse_ = Parse::kId;
            break;

        case Parse::kId:
            frame_id_ = byte;
            checksum_a_ = static_cast<uint8_t>(checksum_a_ + byte);
            checksum_b_ = static_cast<uint8_t>(checksum_b_ + checksum_a_);
            parse_ = Parse::kLength0;
            break;

        case Parse::kLength0:
            frame_length_ = byte;
            checksum_a_ = static_cast<uint8_t>(checksum_a_ + byte);
            checksum_b_ = static_cast<uint8_t>(checksum_b_ + checksum_a_);
            parse_ = Parse::kLength1;
            break;

        case Parse::kLength1:
            frame_length_ = static_cast<uint16_t>(frame_length_ | (static_cast<uint16_t>(byte) << 8));
            checksum_a_ = static_cast<uint8_t>(checksum_a_ + byte);
            checksum_b_ = static_cast<uint8_t>(checksum_b_ + checksum_a_);
            frame_taken_ = 0;
            parse_ = (frame_length_ == 0) ? Parse::kChecksumA : Parse::kPayload;
            break;

        case Parse::kPayload:
            checksum_a_ = static_cast<uint8_t>(checksum_a_ + byte);
            checksum_b_ = static_cast<uint8_t>(checksum_b_ + checksum_a_);

            // A message wider than anything the driver keeps is counted through rather than stored, so the frame behind it is still found
            if (frame_taken_ < kMaxPayload) {
                frame_[frame_taken_] = byte;
            }

            frame_taken_++;
            parse_ = (frame_taken_ >= frame_length_) ? Parse::kChecksumA : Parse::kPayload;
            break;

        case Parse::kChecksumA:
            if (byte == checksum_a_) {
                parse_ = Parse::kChecksumB;
            } else {
                rejected_++;
                parse_ = Parse::kSync1;
            }

            break;

        case Parse::kChecksumB:
            if (byte != checksum_b_) {
                rejected_++;
            } else if (frame_length_ <= kMaxPayload) {
                accept();
            }

            parse_ = Parse::kSync1;
            break;
    }
}

void Gps::accept() {
    if (frame_class_ == kClassAck && frame_length_ >= 2 && frame_[0] == ack_class_ && frame_[1] == ack_id_) {
        acked_ = frame_id_ == kIdAckAck;
        nacked_ = frame_id_ == kIdAckNak;
        return;
    }

    if (frame_class_ == kClassNav && frame_id_ == kIdNavPvt && frame_length_ == kPvtBytes) {
        decode();
    }
}

void Gps::decode() {
    const uint32_t itow_ms = readU32(frame_, kPvtItow);
    const uint32_t accuracy_ns = readU32(frame_, kPvtTimeAccuracy);
    const uint8_t fix = frame_[kPvtFixType];

    sample_.time_ticks = clock::ticks64();
    sample_.itow_ms = itow_ms;
    sample_.latitude = readI32(frame_, kPvtLatitude);
    sample_.longitude = readI32(frame_, kPvtLongitude);
    sample_.height_msl = readI32(frame_, kPvtHeightMsl);
    sample_.velocity_north = readI32(frame_, kPvtVelocityNorth);
    sample_.velocity_east = readI32(frame_, kPvtVelocityEast);
    sample_.velocity_down = readI32(frame_, kPvtVelocityDown);
    sample_.horizontal_accuracy = readU32(frame_, kPvtHorizontalAccuracy);
    sample_.vertical_accuracy = readU32(frame_, kPvtVerticalAccuracy);
    sample_.time_accuracy_ns = accuracy_ns;
    sample_.satellites = frame_[kPvtSatellites];

    // Parse and ensure the receiever thinks the fix is valid
    const bool usable = (frame_[kPvtFlags] & kPvtFixOk) != 0 && fix <= static_cast<uint8_t>(FixType::kTimeOnly);
    sample_.type = usable ? static_cast<FixType>(fix) : FixType::kNone;

    sample_.id++;

    placeEpoch(itow_ms, accuracy_ns);
    samples_.push(sample_);

    status_ = DeviceStatus::kOk;
}

void Gps::placeEpoch(uint32_t itow_ms, uint32_t accuracy_ns) {
    uint32_t count = 0;
    uint64_t ticks = 0;

    // The handler writes the stamp before it bumps the count, so an unchanged count means the pair came from the same edge
    do {
        count = pps_count_;
        ticks = pps_ticks_;
    } while (count != pps_count_);

    if (count != pps_named_) {
        const uint64_t elapsed = clock::ticks64() - ticks;
        const uint64_t offset_ticks = static_cast<uint64_t>(itow_ms % kMsPerSecond) * kTicksPerMs;

        /* An edge that has stood there at least as long as this solution's own offset into its second is the one that opened that second.
         * A younger one opened the second after it and is left for the message that can name it, and an older one has a missed message behind it and is refused rather than named wrongly.
         */
        if (elapsed >= offset_ticks && elapsed <= offset_ticks + kMaxLatencyTicks) {
            pps_named_ = count;
            pps_ = {ticks, count, itow_ms - (itow_ms % kMsPerSecond), accuracy_ns};
            pps_edges_.push(pps_);
        }
    }

    const uint32_t carried_ms = itow_ms - pps_.itow_ms;

    // Past the carry the date would be made of the local oscillator's own error rather than of the edge
    if (pps_.id == 0 || itow_ms < pps_.itow_ms || carried_ms > kMaxCarryMs) {
        sample_.epoch_ticks = 0;
        return;
    }

    sample_.epoch_ticks = pps_.time_ticks + static_cast<uint64_t>(carried_ms) * kTicksPerMs;
}

bool Gps::startPulse() {
    if (g_owner != nullptr && g_owner != this) {
        return false;
    }

    __HAL_RCC_GPIOA_CLK_ENABLE();

    GPIO_InitTypeDef init = {};
    init.Pin = kPpsPin;
    init.Mode = GPIO_MODE_IT_RISING;

    // Keep the pps line low when not in use
    init.Pull = GPIO_PULLDOWN;
    init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &init);
    __HAL_GPIO_EXTI_CLEAR_IT(kPpsPin);

    g_owner = this;

    HAL_NVIC_SetPriority(EXTI4_IRQn, kPpsIrqPriority, 0);
    HAL_NVIC_EnableIRQ(EXTI4_IRQn);

    return true;
}

void Gps::stopPulse() {
    if (g_owner != this) {
        return;
    }

    HAL_NVIC_DisableIRQ(EXTI4_IRQn);
    HAL_GPIO_DeInit(GPIOA, kPpsPin);

    g_owner = nullptr;
}

bool Gps::awaitAck(uint8_t message_class, uint8_t message_id, uint32_t timeout_us) {
    ack_class_ = message_class;
    ack_id_ = message_id;
    acked_ = false;
    nacked_ = false;

    const uint64_t deadline_us = clock::micros64() + timeout_us;

    while (clock::micros64() < deadline_us) {
        if (pending_ == 0) {
            if (!readPending(pending_)) {
                status_ = DeviceStatus::kBusError;
                return false;
            }

            streaming_ = false;
            continue;
        }

        if (!readChunk()) {
            status_ = DeviceStatus::kBusError;
            return false;
        }

        if (acked_) {
            return true;
        }

        if (nacked_) {
            return false;
        }
    }

    return false;
}

extern "C" void EXTI4_IRQHandler(void) {
    // Stamp first to minimise delay
    const uint64_t stamp = clock::ticks64();
    __HAL_GPIO_EXTI_CLEAR_IT(kPpsPin);

    if (g_owner != nullptr) {
        g_owner->onPps(stamp);
    }
}
