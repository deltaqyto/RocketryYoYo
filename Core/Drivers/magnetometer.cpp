/**
 * @file magnetometer.cpp
 * @brief MMC5983MA 3-axis magnetometer driver
 */
#include "magnetometer.h"

#include "main.h"

#include "clock.h"
#include "timer.h"

/*
 * The part is left in a continuous run, converting on its own cadence and raising a done flag in Status with every result.
 * A conversion is serviced by reading the outputs and writing that flag back, and the run produces nothing further until both are done.
 * Automatic set/reset flips the sensing bridge to cancel its offset. Flipping inside every conversion costs twice the time, and a degauss period moves the flip onto that period instead.
 * A capture unit times the data ready line, claimed in attach() and released in detach(). It cannot be shared, so a second instance is refused.
 */

namespace {

    constexpr uint8_t kRegXout0 = 0x00;
    constexpr uint8_t kRegStatus = 0x08;
    constexpr uint8_t kRegControl0 = 0x09;
    constexpr uint8_t kRegControl1 = 0x0A;
    constexpr uint8_t kRegControl2 = 0x0B;
    constexpr uint8_t kRegProductId = 0x2F;

    constexpr uint8_t kProductId = 0x30;

    constexpr uint8_t kReadBit = 0x80;
    constexpr uint8_t kSoftReset = 0x80;

    constexpr uint8_t kInterruptEnable = 0x04;
    constexpr uint8_t kAutoSetReset = 0x20;
    constexpr uint8_t kContinuousEnable = 0x08;
    constexpr uint8_t kDegaussEnable = 0x80;

    constexpr uint8_t kMeasureDone = 0x01;

    /// Output bytes only. A longer read reaches Status and clears the done flag on the way
    constexpr uint16_t kFieldBytes = 6;

    /// Power on time after a soft reset
    constexpr uint32_t kResetDelayUs = 15000;

    /// Sample intervals without a result before the run counts as dead
    constexpr uint32_t kStallIntervals = 4;

    /// Zero field is at midway of sensor range
    constexpr int32_t kNullCounts = 32768;

    /// PA15 reaches TIM2 CH1 on AF1
    constexpr uint16_t kIntPin = GPIO_PIN_15;
    constexpr uint32_t kCaptureIrqPriority = 5;

    TIM_HandleTypeDef g_htim2;

    // Instance holding the capture unit
    Magnetometer* g_owner = nullptr;

    // Capture counts per clock tick
    uint32_t g_capture_divisor = 1;

    // Make sure that the sensor config enums were not changed
    static_assert(static_cast<uint8_t>(Magnetometer::Bandwidth::k800Hz) == 0x03, "Bandwidth no longer matches the BW encoding");
    static_assert(static_cast<uint8_t>(Magnetometer::Rate::k1000Hz) == 0x07, "Rate no longer matches the CM_Freq encoding");
    static_assert(static_cast<uint8_t>(Magnetometer::Degauss::k2000) == 0x07, "Degauss no longer matches the Prd_set encoding");

    /// Hz for each Rate. The first stands in for kFastest
    constexpr uint16_t kRateHz[] = {0, 1, 10, 20, 50, 100, 200, 1000};

    /// Indexed by Bandwidth
    constexpr uint16_t kMaxOutputHz[] = {50, 100, 225, 580};

    /// Indexed by Bandwidth
    constexpr Magnetometer::Rate kFastestRate[] = {
        Magnetometer::Rate::k50Hz,
        Magnetometer::Rate::k200Hz,
        Magnetometer::Rate::k100Hz,
        Magnetometer::Rate::k1000Hz,
    };

    bool rateAllowed(Magnetometer::Rate rate, Magnetometer::Bandwidth bandwidth) {
        // The datasheet ties its top two rates to one bandwidth each
        if (rate == Magnetometer::Rate::k200Hz) {
            return bandwidth == Magnetometer::Bandwidth::k200Hz;
        }

        if (rate == Magnetometer::Rate::k1000Hz) {
            return bandwidth == Magnetometer::Bandwidth::k800Hz;
        }

        return kRateHz[static_cast<uint8_t>(rate)] <= kMaxOutputHz[static_cast<uint8_t>(bandwidth)];
    }

} // namespace

Magnetometer::Magnetometer(Bandwidth bandwidth, Rate rate, Degauss degauss)
    : bandwidth_(bandwidth),
      rate_(rate),
      degauss_(degauss) {
}

bool Magnetometer::attach(const spi::Device& device) {
    detach();

    device_ = &device;

    if (!clock::ready()) {
        status_ = DeviceStatus::kClockStopped;
        return false;
    }

    if (!resolve()) {
        status_ = DeviceStatus::kBadConfiguration;
        return false;
    }

    if (!reset()) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    // identify() sets kNoResponse or kWrongDevice
    if (!identify()) {
        return false;
    }

    // Arm the capture hardware before starting the device
    if (!startCapture()) {
        status_ = DeviceStatus::kBadConfiguration;
        return false;
    }

    if (!start()) {
        stopCapture();
        status_ = DeviceStatus::kBusError;
        return false;
    }

    last_result_ticks_ = clock::ticks64();

    attached_ = true;
    status_ = DeviceStatus::kOk;

    return true;
}

void Magnetometer::detach() {
    // Clearing Internal Control 2 leaves the part idle
    if (device_ != nullptr && attached_) {
        writeRegister(kRegControl2, 0);
    }

    stopCapture();

    attached_ = false;
    device_ = nullptr;
    status_ = DeviceStatus::kNotAttached;

    sample_ = {};
    ready_ticks_ = 0;
    ready_count_ = 0;
    reads_ = 0;
    last_result_ticks_ = 0;
    stall_ticks_ = 0;
    resolved_rate_hz_ = 0;
    control0_ = 0;
    control1_ = 0;
    control2_ = 0;
}

void Magnetometer::update(const clock::Tick& tick) {
    if (!attached_) {
        return;
    }

    uint8_t status = 0;

    // Reading the outputs clears the flag, so the status is taken on its own and first
    if (!readBytes(kRegStatus, &status, 1)) {
        status_ = DeviceStatus::kBusError;
        return;
    }

    if ((status & kMeasureDone) == 0) {
        // The device is answering, so a missing result is a device stall
        if ((tick.now_ticks - last_result_ticks_) > stall_ticks_) {
            status_ = DeviceStatus::kStalled;
        }

        return;
    }

    bool captured = false;
    const uint64_t time_ticks = stampTicks(captured);

    uint8_t field[kFieldBytes] = {};

    if (!readBytes(kRegXout0, field, kFieldBytes)) {
        status_ = DeviceStatus::kBusError;
        return;
    }

    for (uint32_t axis = 0; axis < 3; axis++) {
        const uint16_t counts = static_cast<uint16_t>((static_cast<uint16_t>(field[axis * 2]) << 8) | field[axis * 2 + 1]);
        sample_.field[axis] = static_cast<int16_t>(static_cast<int32_t>(counts) - kNullCounts);
    }

    sample_.time_ticks = time_ticks;
    sample_.id++;
    samples_.push(sample_);

    last_result_ticks_ = tick.now_ticks;

    // The run does not start another conversion until the flag goes back
    if (!writeRegister(kRegStatus, kMeasureDone)) {
        status_ = DeviceStatus::kBusError;
        return;
    }

    status_ = captured ? DeviceStatus::kOk : DeviceStatus::kTimingLost;
}

const Magnetometer::SampleFeed& Magnetometer::samples() const {
    return samples_;
}

DeviceStatus Magnetometer::status() const {
    return status_;
}

uint16_t Magnetometer::sampleRateHz() const {
    return resolved_rate_hz_;
}

void Magnetometer::onDataReady(uint64_t time_ticks) {
    ready_ticks_ = time_ticks;
    ready_count_++;
}

uint32_t Magnetometer::sampleId() const {
    return sample_.id;
}

Magnetometer::Sample Magnetometer::sample() const {
    return sample_;
}

Magnetometer::Reading Magnetometer::reading() const {
    return reading(sample_);
}

Magnetometer::Reading Magnetometer::reading(Sample sample) const {
    Reading out = raw(sample);

    out.field = alignment_.rotation * calibration::correct(correction_.axes, out.field);

    return out;
}

void Magnetometer::setCorrection(const calibration::Field& field, const calibration::FieldAlignment& alignment) {
    correction_ = field;
    alignment_ = alignment;
}

Magnetometer::Reading Magnetometer::raw(Sample sample) const {
    // Scale is centered on kNullCounts
    const float scale = kRangeT / static_cast<float>(kNullCounts);

    return {sample.time_ticks, sample.id,
        {static_cast<float>(sample.field[0]) * scale, static_cast<float>(sample.field[1]) * scale, static_cast<float>(sample.field[2]) * scale}};
}

bool Magnetometer::resolve() {
    const Rate rate = (rate_ != Rate::kFastest) ? rate_ : kFastestRate[static_cast<uint8_t>(bandwidth_)];

    // Abort if the config is not possible to achieve
    if (!rateAllowed(rate, bandwidth_)) {
        return false;
    }

    // Periodic degauss is only accepted alongside set/reset
    control0_ = kInterruptEnable | kAutoSetReset;
    control1_ = static_cast<uint8_t>(bandwidth_);
    control2_ = static_cast<uint8_t>(static_cast<uint8_t>(rate) | kContinuousEnable);

    // Without this enable, set/reset flips the bridge inside every measurement
    if (degauss_ != Degauss::kEveryReading) {
        control2_ |= static_cast<uint8_t>(kDegaussEnable | (static_cast<uint8_t>(degauss_) << 4));
    }

    resolved_rate_hz_ = kRateHz[static_cast<uint8_t>(rate)];
    stall_ticks_ = (clock::kTicksPerSecond / resolved_rate_hz_) * kStallIntervals;

    return true;
}

bool Magnetometer::writeRegister(uint8_t reg, uint8_t value) {
    const uint8_t tx[2] = {reg, value};

    return device_->write(tx, sizeof(tx)) == DeviceStatus::kOk;
}

bool Magnetometer::readBytes(uint8_t reg, uint8_t* data, uint16_t length) {
    const uint8_t address = static_cast<uint8_t>(reg | kReadBit);

    return device_->writeThenRead(&address, 1, data, length) == DeviceStatus::kOk;
}

bool Magnetometer::reset() {
    if (!writeRegister(kRegControl1, kSoftReset)) {
        return false;
    }

    clock::delayUs(kResetDelayUs);

    return writeRegister(kRegStatus, kMeasureDone);
}

bool Magnetometer::identify() {
    uint8_t id = 0;

    if (!readBytes(kRegProductId, &id, 1)) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    if (id == 0x00 || id == 0xFF) {
        status_ = DeviceStatus::kNoResponse;
        return false;
    }

    if (id != kProductId) {
        status_ = DeviceStatus::kWrongDevice;
        return false;
    }

    return true;
}

bool Magnetometer::startCapture() {
    if (g_owner != nullptr && g_owner != this) {
        return false;
    }

    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    const uint32_t capture_hz = timer::clockHz(TIM2);

    // To ensure clock conversion is neat, ensure integer divisor between timers
    if (capture_hz == 0U || (capture_hz % clock::kTicksPerSecond) != 0U) {
        return false;
    }

    GPIO_InitTypeDef gpio = {};
    gpio.Pin = kIntPin;
    gpio.Mode = GPIO_MODE_AF_PP;
    // The part holds INT hi-Z until its interrupt is armed. Pull down to keep the line parked until it takes control
    gpio.Pull = GPIO_PULLDOWN;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOA, &gpio);

    g_htim2.Instance = TIM2;
    // Run at full timer rate
    g_htim2.Init.Prescaler = 0U;
    g_htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    g_htim2.Init.Period = 0xFFFFFFFFU;
    g_htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    g_htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_IC_Init(&g_htim2) != HAL_OK) {
        return false;
    }

    TIM_IC_InitTypeDef capture = {};
    capture.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
    capture.ICSelection = TIM_ICSELECTION_DIRECTTI;
    capture.ICPrescaler = TIM_ICPSC_DIV1;
    capture.ICFilter = 0U;

    if (HAL_TIM_IC_ConfigChannel(&g_htim2, &capture, TIM_CHANNEL_1) != HAL_OK) {
        return false;
    }

    g_capture_divisor = capture_hz / clock::kTicksPerSecond;
    g_owner = this;

    HAL_NVIC_SetPriority(TIM2_IRQn, kCaptureIrqPriority, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);

    return HAL_TIM_IC_Start_IT(&g_htim2, TIM_CHANNEL_1) == HAL_OK;
}

void Magnetometer::stopCapture() {
    if (g_owner != this) {
        return;
    }

    HAL_NVIC_DisableIRQ(TIM2_IRQn);
    HAL_TIM_IC_Stop_IT(&g_htim2, TIM_CHANNEL_1);

    g_owner = nullptr;
}

bool Magnetometer::start() {
    return writeRegister(kRegControl1, control1_)
        && writeRegister(kRegControl0, control0_)
        && writeRegister(kRegControl2, control2_);  // Start up the device in continuous mode
}

uint64_t Magnetometer::stampTicks(bool& captured) {
    uint32_t count = 0;
    uint64_t ticks = 0;

    // Make sure the stamp wasn't torn mid-read
    do {
        count = ready_count_;
        ticks = ready_ticks_;
    } while (count != ready_count_);

    captured = count != reads_;

    // No edge was captured for this conversion, so it is stamped at the read that found it
    if (!captured) {
        return clock::ticks64();
    }

    reads_ = count;

    return ticks;
}

extern "C" void TIM2_IRQHandler(void) {
    // HAL_TIM_IRQHandler is bypassed, so ensure this was a proper capture event manually
    if ((TIM2->SR & TIM_SR_CC1IF) == 0U) {
        return;
    }
    // This interrupt will occur after the capture event. Work out the elapsed time since then
    const uint32_t captured = TIM2->CCR1;
    const uint32_t elapsed = TIM2->CNT - captured;

    // Stamp time using the sensor clock, rolled back by elapsed time
    if (g_owner != nullptr) {
        g_owner->onDataReady(clock::ticks64() - (elapsed / g_capture_divisor));
    }
}
