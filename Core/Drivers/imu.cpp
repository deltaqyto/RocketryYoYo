/**
 * @file imu.cpp
 * @brief ICM-45686 6-axis IMU driver
 */
#include "imu.h"

#include "main.h"

#include "clock.h"
#include "timer.h"

/*
 * The device is set to sample at 3200 Hz into a FIFO. This is drained periodically into the driver.
 * Sample packets use a 20 byte high resolution format, since the device locks out 32g + 4000 dps otherwise. The extra bits of precision are discarded, leaving 16 bit accel + gyro
 * Sample packets are timestamped by the device. This is considered to be relatively accurate between samples, but is prone to drift and differs against the core clock.
 * True per-sample time is recovered by estimating the device time over a longer window and correcting linearly, using the newest sample of a batch as an anchor
 */

namespace {

    // Bank 0 registers on device
    constexpr uint8_t kRegPwrMgmt0 = 0x10;
    constexpr uint8_t kRegFifoData = 0x14;
    constexpr uint8_t kRegInt1Config0 = 0x16;
    constexpr uint8_t kRegInt1Config2 = 0x18;
    constexpr uint8_t kRegAccelConfig0 = 0x1B;
    constexpr uint8_t kRegGyroConfig0 = 0x1C;
    constexpr uint8_t kRegFifoConfig0 = 0x1D;
    constexpr uint8_t kRegFifoConfig1_0 = 0x1E;
    constexpr uint8_t kRegFifoConfig1_1 = 0x1F;
    constexpr uint8_t kRegFifoConfig2 = 0x20;
    constexpr uint8_t kRegFifoConfig3 = 0x21;
    constexpr uint8_t kRegFifoConfig4 = 0x22;
    constexpr uint8_t kRegTmstWomConfig = 0x23;
    constexpr uint8_t kRegInt2Config0 = 0x56;
    constexpr uint8_t kRegInt2Config2 = 0x58;
    constexpr uint8_t kRegWhoAmI = 0x72;
    constexpr uint8_t kRegIregAddr15_8 = 0x7C;
    constexpr uint8_t kRegMisc2 = 0x7F;

    // Indirect access registers
    constexpr uint16_t kIregSmcControl0 = 0xA258;
    constexpr uint16_t kIregSregCtrl = 0xA267;
    constexpr uint16_t kIregGyroSrcCtrl = 0xA4A6;
    constexpr uint16_t kIregGyroUiLpfBw = 0xA4AC;
    constexpr uint16_t kIregAccelSrcCtrl = 0xA57B;
    constexpr uint16_t kIregAccelUiLpfBw = 0xA583;

    constexpr uint8_t kWhoAmI = 0xE9;
    constexpr uint8_t kReadBit = 0x80;
    constexpr uint8_t kSoftReset = 0x02;

    // The register map is written for big endian, which the part only adopts on request
    constexpr uint8_t kSregEndian = 0x02; // Set to big endian

    // Reserved bits of the reset value are carried, since the map gives no meaning to write back into them
    constexpr uint8_t kSmcTimestamp = 0x61; // Timestamp on
    constexpr uint8_t kGyroSrcFilter = 0x3B; // Interpolator and FIR on
    constexpr uint8_t kAccelSrcFilter = 0x15; // Interpolator and FIR on
    constexpr uint8_t kGyroLpfBw = 0x81; // ODR over 4
    constexpr uint8_t kAccelLpfBw = 0x01; // ODR over 4

    // Set to full scale and 3200 hz
    constexpr uint8_t kAccelConfig = 0x04;
    constexpr uint8_t kGyroConfig = 0x04;

    // Both sensors in low noise mode
    constexpr uint8_t kPowerOn = 0x0F;

    constexpr uint8_t kFifoBypass2k = 0x07;
    constexpr uint8_t kFifoStream2k = 0x47;
    constexpr uint8_t kFifoFlush = 0xA0;

    // Set watermark interrupt. Leave 'FIFO_WR_WM_GT_TH' cleared so interrupt only fires once on crossing watermark
    constexpr uint8_t kFifoWatermarkEqual = 0x20;

    constexpr uint8_t kFifoSensorsHiRes = 0x0E;
    constexpr uint8_t kFifoSensorsHiResAndInterface = 0x0F;
    constexpr uint8_t kFifoTimestamp = 0x02;
    constexpr uint8_t kTimestampMicros = 0x00;

    constexpr uint8_t kIntPinShape = 0x01; // Push-pull, pulsed, active high

    constexpr uint8_t kIntFifoThreshold = 0x02;
    constexpr uint8_t kIntFifoFull = 0x01;

    constexpr uint8_t kHeaderAccel = 0x40;
    constexpr uint8_t kHeaderGyro = 0x20;
    constexpr uint8_t kHeaderHighRes = 0x10;
    constexpr uint8_t kHeaderTimestamp = 0x08;
    constexpr uint8_t kHeaderWanted = kHeaderAccel | kHeaderGyro | kHeaderHighRes | kHeaderTimestamp;
    constexpr uint8_t kHeaderMask = 0xFC;

    constexpr uint16_t kAccelOffset = 1;
    constexpr uint16_t kGyroOffset = 7;
    constexpr uint16_t kTemperatureOffset = 13;
    constexpr uint16_t kStampOffset = 15;

    /// Linear conversion from datasheet
    constexpr float kTemperatureCountsPerC = 128.0f;
    constexpr float kTemperatureZeroC = 25.0f;


    /// Per datasheet, 400 us is sufficient
    constexpr uint32_t kResetDelayUs = 2000;

    /// Per datasheet, gyro needs 35 ms from power on to start working
    constexpr uint32_t kStartupDelayUs = 50000;

    /// Per datasheet, wait 4us after indirect operations
    constexpr uint32_t kIndirectGapUs = 10;

    /// Batch intervals without a result before the run counts as dead
    constexpr uint32_t kStallIntervals = 4;

    // Maximum gap before marking a fifo seam (from an overflowing fifo)
    constexpr uint32_t kMaxGapUs = 50000;

    /// Minimum span between timestamps for recovering clock error
    constexpr uint32_t kRateSpanUs = 200000;

    /// Clock correction window size
    constexpr uint32_t kRateWindowUs = 2000000;

    constexpr uint16_t kWatermarkPin = GPIO_PIN_7;
    constexpr uint16_t kOverflowPin = GPIO_PIN_13;

    constexpr uint32_t kCaptureIrqPriority = 5;
    constexpr uint32_t kOverflowIrqPriority = 6;

    TIM_HandleTypeDef g_htim8;

    /// Active IMU instance
    Imu* g_owner = nullptr;

    // Capture counts per clock tick
    uint32_t g_capture_divisor = 1;

    uint16_t wordAt(const uint8_t* packet, uint16_t offset) {
        return static_cast<uint16_t>((static_cast<uint16_t>(packet[offset]) << 8) | packet[offset + 1]);
    }

} // namespace

bool Imu::attach(const spi::Device& device) {
    detach();

    device_ = &device;

    if (!clock::ready()) {
        status_ = DeviceStatus::kClockStopped;
        return false;
    }

    if (!reset()) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    // identify() sets kNoResponse, kBusError, kWrongDevice
    if (!identify()) {
        return false;
    }

    if (!startCapture()) {
        stopCapture();
        status_ = DeviceStatus::kBadConfiguration;
        return false;
    }

    if (!start()) {
        stopCapture();
        status_ = DeviceStatus::kBusError;
        return false;
    }

    clock::delayUs(kStartupDelayUs);

    if (!writeRegister(kRegFifoConfig2, kFifoFlush)) {
        stopCapture();
        status_ = DeviceStatus::kBusError;
        return false;
    }

    // The startup takes long enough for the device to overflow. Clear it.
    edges_taken_ = edge_count_;
    overflowed_ = false;

    stall_ticks_ = (clock::kTicksPerSecond / kSampleRateHz) * kBatchPackets * kStallIntervals;
    last_result_ticks_ = clock::ticks64();

    attached_ = true;

    // No timing until the window elapses
    status_ = DeviceStatus::kTimingLost;

    return true;
}

void Imu::detach() {
    // Turn off both sensors
    if (device_ != nullptr) {
        writeRegister(kRegPwrMgmt0, 0);
    }

    stopCapture();

    attached_ = false;
    device_ = nullptr;
    status_ = DeviceStatus::kNotAttached;

    sample_ = {};
    held_ = 0;
    collect_ticks_ = 0;
    collect_stamp_ = 0;
    previous_stamp_ = 0;
    stamped_ = false;
    stamp_base_ = 0;
    anchor_ticks_ = 0;
    anchor_stamp_ = 0;
    anchored_ = false;
    ticks_per_count_q16_ = 0;
    rated_ = false;
    edge_ticks_ = 0;
    edge_count_ = 0;
    overflowed_ = false;
    edges_taken_ = 0;
    dropped_ = 0;
    id_base_ = 0;
    last_result_ticks_ = 0;
    stall_ticks_ = 0;
}

void Imu::update(const clock::Tick& tick) {
    if (!attached_) {
        return;
    }

    if (overflowed_) {
        resync();
        status_ = DeviceStatus::kOverrun;
        return;
    }

    bool captured = false;
    const uint64_t edge_ticks = edgeTicks(captured);

    if (!captured) {
        // Because the interrupt fires only once after crossing threshold, failing to drain it below the threshold will stop any further interrupts.
        // This has to be caught and the fifo needs to be flushed
        if ((tick.now_ticks - last_result_ticks_) > stall_ticks_) {
            resync();
            status_ = DeviceStatus::kStalled;
        }

        return;
    }

    // collect() sets kBusError or kOverrun as needed
    if (!collect()) {
        resync();
        return;
    }

    id_base_ += held_;
    held_ = kBatchPackets;

    // The last batch is the one that fired the interrupt, so it can be timed
    collect_ticks_ = edge_ticks;
    collect_stamp_ = previous_stamp_;

    last_result_ticks_ = tick.now_ticks;

    trackRate(stamp_base_, edge_ticks);

    if (!rated_) {
        // Drop batches until the timing is estimated
        held_ = 0;
        status_ = DeviceStatus::kTimingLost;
        return;
    }

    for (uint16_t index = 0; index < held_; index++) {
        decode(&batch_[index * kPacketBytes], sample_);
        sample_.id = id_base_ + index;
        samples_.push(sample_);
    }

    status_ = DeviceStatus::kOk;
}

const Imu::SampleFeed& Imu::samples() const {
    return samples_;
}

DeviceStatus Imu::status() const {
    return status_;
}

void Imu::onWatermark(uint64_t time_ticks) {
    edge_ticks_ = time_ticks;
    edge_count_++;
}

void Imu::onOverflow() {
    overflowed_ = true;
}

uint32_t Imu::dropped() const {
    return dropped_;
}

uint32_t Imu::sampleId() const {
    return sample_.id;
}

Imu::Sample Imu::sample() const {
    return sample_;
}

Imu::Reading Imu::reading() const {
    return reading(sample_);
}

Imu::Reading Imu::reading(Sample sample) const {
    Reading out = raw(sample);

    out.accel = correctAccel(out.accel);
    out.gyro = correctGyro(out.gyro, out.temperature);

    return out;
}

void Imu::setCorrection(const calibration::Accel& accel, const calibration::GyroThermal& thermal, const calibration::GyroScale& scale, const calibration::ImuAlignment& alignment) {
    accel_correction_ = accel;
    gyro_thermal_ = thermal;
    gyro_scale_ = scale;
    alignment_ = alignment;
}

Vec3 Imu::correctAccel(Vec3 accel) const {
    return alignment_.rotation * calibration::correct(accel_correction_.axes, accel);
}

Vec3 Imu::correctGyro(Vec3 gyro, float temperature_c) const {
    return alignment_.rotation * (gyro_scale_.scale * (gyro - gyro_thermal_.bias - calibration::driftAt(gyro_thermal_.drift, temperature_c)));
}

float Imu::temperatureC(float counts) {
    return (counts / kTemperatureCountsPerC) + kTemperatureZeroC;
}

Imu::Reading Imu::raw(Sample sample) const {
    const float accel_scale = kAccelRangeMps2 / static_cast<float>(kCountsPerRange);
    const float gyro_scale = kGyroRangeRps / static_cast<float>(kCountsPerRange);

    return {sample.time_ticks, sample.id,
        {static_cast<float>(sample.accel[0]) * accel_scale, static_cast<float>(sample.accel[1]) * accel_scale, static_cast<float>(sample.accel[2]) * accel_scale},
        {static_cast<float>(sample.gyro[0]) * gyro_scale, static_cast<float>(sample.gyro[1]) * gyro_scale, static_cast<float>(sample.gyro[2]) * gyro_scale},
        temperatureC(static_cast<float>(sample.temperature))};
}

bool Imu::writeRegister(uint8_t reg, uint8_t value) {
    const uint8_t tx[2] = {reg, value};

    return device_->write(tx, sizeof(tx)) == DeviceStatus::kOk;
}

bool Imu::readBytes(uint8_t reg, uint8_t* data, uint16_t length) {
    const uint8_t address = static_cast<uint8_t>(reg | kReadBit);

    return device_->writeThenRead(&address, 1, data, length) == DeviceStatus::kOk;
}

bool Imu::indirectWrite(uint16_t address, uint8_t value) {
    const uint8_t tx[4] = {kRegIregAddr15_8, static_cast<uint8_t>(address >> 8), static_cast<uint8_t>(address & 0xFF), value};

    if (device_->write(tx, sizeof(tx)) != DeviceStatus::kOk) {
        return false;
    }

    clock::delayUs(kIndirectGapUs);

    return true;
}

bool Imu::reset() {
    if (!writeRegister(kRegMisc2, kSoftReset)) {
        return false;
    }

    clock::delayUs(kResetDelayUs);

    return true;
}

bool Imu::identify() {
    uint8_t id = 0;

    if (!readBytes(kRegWhoAmI, &id, 1)) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    if (id == 0x00 || id == 0xFF) {
        status_ = DeviceStatus::kNoResponse;
        return false;
    }

    if (id != kWhoAmI) {
        status_ = DeviceStatus::kWrongDevice;
        return false;
    }

    return true;
}

bool Imu::start() {
    const uint8_t watermark_low = static_cast<uint8_t>(kBatchPackets & 0xFF);
    const uint8_t watermark_high = static_cast<uint8_t>(kBatchPackets >> 8);

    return indirectWrite(kIregSregCtrl, kSregEndian)
        // Enable timestamping for time recovery
        && indirectWrite(kIregSmcControl0, kSmcTimestamp)
        && indirectWrite(kIregGyroSrcCtrl, kGyroSrcFilter)
        && indirectWrite(kIregAccelSrcCtrl, kAccelSrcFilter)
        && indirectWrite(kIregGyroUiLpfBw, kGyroLpfBw)
        && indirectWrite(kIregAccelUiLpfBw, kAccelLpfBw)
        && writeRegister(kRegTmstWomConfig, kTimestampMicros)
        && writeRegister(kRegAccelConfig0, kAccelConfig)
        && writeRegister(kRegGyroConfig0, kGyroConfig)
        // Pins must be configured before they are activated
        && writeRegister(kRegInt1Config2, kIntPinShape)
        && writeRegister(kRegInt2Config2, kIntPinShape)
        && writeRegister(kRegFifoConfig0, kFifoBypass2k)
        && writeRegister(kRegFifoConfig2, kFifoWatermarkEqual)
        // The threshold only applies after writing high byte
        && writeRegister(kRegFifoConfig1_0, watermark_low)
        && writeRegister(kRegFifoConfig1_1, watermark_high)
        && writeRegister(kRegFifoConfig4, kFifoTimestamp)

        && writeRegister(kRegFifoConfig3, kFifoSensorsHiRes)
        && writeRegister(kRegFifoConfig3, kFifoSensorsHiResAndInterface)
        && writeRegister(kRegFifoConfig0, kFifoStream2k)
        && writeRegister(kRegInt1Config0, kIntFifoThreshold)
        && writeRegister(kRegInt2Config0, kIntFifoFull)
        && writeRegister(kRegPwrMgmt0, kPowerOn);
}

bool Imu::startCapture() {
    if (g_owner != nullptr && g_owner != this) {
        return false;
    }

    __HAL_RCC_TIM8_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    const uint32_t capture_hz = timer::clockHz(TIM8);

    // To ensure clock conversion is neat, ensure integer divisor between timers
    if (capture_hz == 0U || (capture_hz % clock::kTicksPerSecond) != 0U) {
        return false;
    }

    GPIO_InitTypeDef gpio = {};
    gpio.Pin = kWatermarkPin;
    gpio.Mode = GPIO_MODE_AF_PP;
    // The part drives both lines high-Z until the modes are set. Pull down to keep them stable
    gpio.Pull = GPIO_PULLDOWN;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF3_TIM8;
    HAL_GPIO_Init(GPIOC, &gpio);

    gpio.Pin = kOverflowPin;
    gpio.Mode = GPIO_MODE_IT_RISING;
    gpio.Alternate = 0;
    HAL_GPIO_Init(GPIOA, &gpio);

    g_htim8.Instance = TIM8;
    // Run at full timer rate
    g_htim8.Init.Prescaler = 0U;
    g_htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
    g_htim8.Init.Period = 0xFFFFU;
    g_htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    g_htim8.Init.RepetitionCounter = 0U;
    g_htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_IC_Init(&g_htim8) != HAL_OK) {
        return false;
    }

    TIM_IC_InitTypeDef capture = {};
    capture.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
    capture.ICSelection = TIM_ICSELECTION_DIRECTTI;
    capture.ICPrescaler = TIM_ICPSC_DIV1;
    capture.ICFilter = 0U;

    if (HAL_TIM_IC_ConfigChannel(&g_htim8, &capture, TIM_CHANNEL_2) != HAL_OK) {
        return false;
    }

    g_capture_divisor = capture_hz / clock::kTicksPerSecond;
    g_owner = this;

    HAL_NVIC_SetPriority(TIM8_CC_IRQn, kCaptureIrqPriority, 0);
    HAL_NVIC_EnableIRQ(TIM8_CC_IRQn);

    HAL_NVIC_SetPriority(EXTI15_10_IRQn, kOverflowIrqPriority, 0);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

    return HAL_TIM_IC_Start_IT(&g_htim8, TIM_CHANNEL_2) == HAL_OK;
}

void Imu::stopCapture() {
    if (g_owner != this) {
        return;
    }

    HAL_NVIC_DisableIRQ(TIM8_CC_IRQn);
    HAL_NVIC_DisableIRQ(EXTI15_10_IRQn);
    HAL_TIM_IC_Stop_IT(&g_htim8, TIM_CHANNEL_2);

    // Release the line entirely
    HAL_GPIO_DeInit(GPIOA, kOverflowPin);

    g_owner = nullptr;
}

bool Imu::collect() {
    if (!readBytes(kRegFifoData, batch_, static_cast<uint16_t>(kBatchPackets * kPacketBytes))) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    // Held until the batch is verified fully
    uint32_t missing = 0;

    for (uint16_t index = 0; index < kBatchPackets; index++) {
        const uint8_t* packet = &batch_[index * kPacketBytes];

        // Header issue implies something wrong with the read. Can't be diagnosed online.
        if ((packet[0] & kHeaderMask) != kHeaderWanted) {
            status_ = DeviceStatus::kBusError;
            return false;
        }

        const uint16_t stamp = wordAt(packet, kStampOffset);

        if (!stamped_) {
            stamp_base_ = stamp;
            stamped_ = true;
            previous_stamp_ = stamp;
            continue;
        }

        const uint16_t step = static_cast<uint16_t>(stamp - previous_stamp_);

        if (step > kMaxGapUs) {
            status_ = DeviceStatus::kOverrun;
            return false;
        }

        // Round the step to whole output intervals to count gaps
        const uint32_t intervals = ((static_cast<uint32_t>(step) * kSampleRateHz) + 500000U) / 1000000U;

        if (intervals > 1U) {
            missing += intervals - 1U;
        }

        stamp_base_ += step;
        previous_stamp_ = stamp;
    }

    dropped_ += missing;

    return true;
}

void Imu::decode(const uint8_t* packet, Sample& out) {
    for (uint16_t axis = 0; axis < 3; axis++) {
        out.accel[axis] = static_cast<int16_t>(wordAt(packet, static_cast<uint16_t>(kAccelOffset + axis * 2)));
        out.gyro[axis] = static_cast<int16_t>(wordAt(packet, static_cast<uint16_t>(kGyroOffset + axis * 2)));
    }

    out.temperature = static_cast<int16_t>(wordAt(packet, kTemperatureOffset));

    // A batch spans far less than the stamp wraps in, so no unwrapping is needed
    const uint16_t behind = static_cast<uint16_t>(collect_stamp_ - wordAt(packet, kStampOffset));

    out.time_ticks = collect_ticks_ - ((static_cast<uint64_t>(behind) * ticks_per_count_q16_) >> 16);
}

uint64_t Imu::edgeTicks(bool& captured) {
    uint32_t count = 0;
    uint64_t ticks = 0;

    // Make sure the edge tick wasn't torn
    do {
        count = edge_count_;
        ticks = edge_ticks_;
    } while (count != edge_count_);

    captured = count != edges_taken_;
    edges_taken_ = count;

    return ticks;
}

void Imu::trackRate(uint64_t stamp, uint64_t ticks) {
    if (!anchored_) {
        anchor_stamp_ = stamp;
        anchor_ticks_ = ticks;
        anchored_ = true;
        return;
    }

    const uint64_t stamp_span = stamp - anchor_stamp_;

    // A short span is more likely to pick up on quantisation noise
    if (stamp_span < kRateSpanUs) {
        return;
    }

    ticks_per_count_q16_ = static_cast<uint32_t>(((ticks - anchor_ticks_) << 16) / stamp_span);
    rated_ = true;

    // Track the most recent data to follow oscillator drift
    if (stamp_span >= kRateWindowUs) {
        anchor_stamp_ = stamp;
        anchor_ticks_ = ticks;
    }
}

void Imu::resync() {
    writeRegister(kRegFifoConfig2, kFifoFlush);

    // Estimate how many samples were lost due to the entire fifo being thrown out. Use the onboard clock for this estimate to avoid wrapping issues
    if (collect_ticks_ != 0) {
        dropped_ += static_cast<uint32_t>(((clock::ticks64() - collect_ticks_) * kSampleRateHz) / clock::kTicksPerSecond);
    }

    held_ = 0;
    stamped_ = false;
    previous_stamp_ = 0;
    collect_stamp_ = 0;
    collect_ticks_ = 0;
    stamp_base_ = 0;

    // Drop the rate measurement anchor
    anchored_ = false;

    edges_taken_ = edge_count_;
    overflowed_ = false;

    last_result_ticks_ = clock::ticks64();
}

extern "C" void TIM8_CC_IRQHandler(void) {
    // HAL_TIM_IRQHandler is bypassed, so ensure this was a proper capture event manually
    if ((TIM8->SR & TIM_SR_CC2IF) == 0U) {
        return;
    }
    // This interrupt will occur after the capture event. Work out the elapsed time since then
    const uint32_t captured = TIM8->CCR2;
    // The counter is 16 bit, so the difference has to be brought to that width before use
    const uint32_t elapsed = (TIM8->CNT - captured) & 0xFFFFU;

    // Stamp with the board clock, rolled back by the time since the event
    if (g_owner != nullptr) {
        g_owner->onWatermark(clock::ticks64() - (elapsed / g_capture_divisor));
    }
}

extern "C" void EXTI15_10_IRQHandler(void) {
    if (__HAL_GPIO_EXTI_GET_IT(kOverflowPin) == 0U) {
        return;
    }

    __HAL_GPIO_EXTI_CLEAR_IT(kOverflowPin);

    if (g_owner != nullptr) {
        g_owner->onOverflow();
    }
}
