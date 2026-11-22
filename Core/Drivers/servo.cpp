/**
 * @file servo.cpp
 * @brief Combination servo driver
 */
#include "servo.h"

#include <cmath>

#include "main.h"

#include "clock.h"
#include "timer.h"

/*
 * TIM12 based PWM driver + current sense + servo activation + potentiometer feedback
 */

static_assert(Servo::kPositionAtMinPulse != Servo::kPositionAtMaxPulse, "Position range must span a nonzero distance");
static_assert(Servo::kPulseMinUs < Servo::kPulseMaxUs, "Pulse limits are out of order");

namespace {

    // TIM12 is 16 bit
    constexpr uint32_t kMaxPeriod = (1u << 16) - 1u;

    constexpr uint32_t kMicrosPerSecond = 1000000;

    /// Max sample intervals before marking adc as stalled
    constexpr uint32_t kStallIntervals = 4;

    // Default stall period when using rate = 0
    constexpr uint32_t kMinStallIntervalTicks = clock::kTicksPerSecond / 100;

    TIM_HandleTypeDef g_htim12;

    Servo* g_owner = nullptr;

    // Counter ticks in one 20 ms frame, ARR + 1
    uint32_t g_period = 0;

    void config_enable_pin() {
        __HAL_RCC_GPIOA_CLK_ENABLE();

        HAL_GPIO_WritePin(Servo_Enable_GPIO_Port, Servo_Enable_Pin, GPIO_PIN_RESET);

        GPIO_InitTypeDef init = {};
        init.Pin = Servo_Enable_Pin;
        init.Mode = GPIO_MODE_OUTPUT_PP;
        init.Pull = GPIO_NOPULL;
        init.Speed = GPIO_SPEED_FREQ_LOW;
        HAL_GPIO_Init(Servo_Enable_GPIO_Port, &init);
    }

} // namespace

Servo::Servo(uint16_t sample_rate_hz)
    : sample_rate_hz_(sample_rate_hz) {
}

bool Servo::attach(const adc::Channel& current, const adc::Channel& feedback) {
    detach();

    current_ = &current;
    feedback_ = &feedback;

    if (!clock::ready()) {
        status_ = DeviceStatus::kClockStopped;
        return false;
    }

    if (g_owner != nullptr) {
        status_ = DeviceStatus::kBadConfiguration;
        return false;
    }

    if (!current.attach()) {
        status_ = DeviceStatus::kBusError;
        return false;
    }

    if (!feedback.attach()) {
        current.detach();
        status_ = DeviceStatus::kBusError;
        return false;
    }

    config_enable_pin();

    if (!startPwm()) {
        current.detach();
        feedback.detach();
        status_ = DeviceStatus::kBadConfiguration;
        return false;
    }

    sample_interval_ticks_ = (sample_rate_hz_ != 0) ? (clock::kTicksPerSecond / sample_rate_hz_) : 0;
    stall_ticks_ = kStallIntervals * ((sample_interval_ticks_ > kMinStallIntervalTicks) ? sample_interval_ticks_ : kMinStallIntervalTicks);

    attached_ = true;

    next_sample_ticks_ = clock::ticks64();

    // Hold off kOk until update() has read both analog channels
    status_ = DeviceStatus::kNotAttached;

    return true;
}

void Servo::detach() {
    if (attached_) {
        // Disable the servo before detaching
        setEnable(false);

        attached_ = false;
        stopPwm();
        current_->detach();
        feedback_->detach();
    }

    enabled_ = false;
    current_ = nullptr;
    feedback_ = nullptr;
    status_ = DeviceStatus::kNotAttached;

    sample_ = {};
    next_sample_ticks_ = 0;
    current_ticks_ = 0;
    feedback_ticks_ = 0;
}

void Servo::update(const clock::Tick& tick) {
    if (!attached_) {
        return;
    }

    const uint64_t now = tick.now_ticks;

    if (now < next_sample_ticks_) {
        return;
    }

    const DeviceStatus collected = collect();

    if (collected == DeviceStatus::kNotAttached) {
        if (sample_.id != 0 && (now - sample_.time_ticks) > stall_ticks_) {
            status_ = DeviceStatus::kStalled;
        }

        return;
    }

    next_sample_ticks_ = now + sample_interval_ticks_;
    status_ = collected;
}

const Servo::SampleFeed& Servo::samples() const {
    return samples_;
}

DeviceStatus Servo::status() const {
    return status_;
}

void Servo::setEnable(bool enabled) {
    // Only allow enabling when servo is attached
    enabled_ = enabled && attached_;

    HAL_GPIO_WritePin(Servo_Enable_GPIO_Port, Servo_Enable_Pin, enabled_ ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

bool Servo::enabled() const {
    return enabled_;
}

void Servo::setPosition(float position) {
    if (std::isnan(position)) {
        return;
    }

    float fraction = (position - kPositionAtMinPulse) / (kPositionAtMaxPulse - kPositionAtMinPulse);

    if (fraction < 0.0f) {
        fraction = 0.0f;
    } else if (fraction > 1.0f) {
        fraction = 1.0f;
    }

    const float span = static_cast<float>(kPulseMaxUs - kPulseMinUs);

    pulse_us_ = static_cast<uint16_t>(static_cast<float>(kPulseMinUs) + (fraction * span) + 0.5f);

    if (attached_) {
        applyPulse();
    }
}

float Servo::position() const {
    const float fraction = static_cast<float>(pulse_us_ - kPulseMinUs) / static_cast<float>(kPulseMaxUs - kPulseMinUs);

    return kPositionAtMinPulse + (fraction * (kPositionAtMaxPulse - kPositionAtMinPulse));
}

uint32_t Servo::sampleId() const {
    return sample_.id;
}

Servo::Sample Servo::sample() const {
    return sample_;
}

Servo::Reading Servo::reading() const {
    return reading(sample_);
}

Servo::Reading Servo::reading(Sample sample) const {
    Reading out = raw(sample);

    out.motor_current -= current_zero_a_;

    // The amplifier is unidirectional, so clamp >= 0
    if (out.motor_current < 0.0f) {
        out.motor_current = 0.0f;
    }

    return out;
}

void Servo::setCurrentZero(float amps) {
    current_zero_a_ = amps;
}

Servo::Reading Servo::raw(Sample sample) const {
    const float motor_current = adc::volts(sample.motor_current_counts) / (kCurrentGain * kShuntOhms);
    const float feedback = static_cast<float>(sample.feedback_counts) / static_cast<float>(adc::kFullScale);

    return {sample.time_ticks, sample.id, motor_current, feedback};
}

bool Servo::startPwm() {
    const uint32_t timer_clk = timer::clockHz(TIM12);

    if (timer_clk == 0U) {
        return false;
    }

    // Find the smallest prescaler that fits one frame inside 16 bits
    const uint32_t ticks = static_cast<uint32_t>((static_cast<uint64_t>(timer_clk) * kPeriodUs) / kMicrosPerSecond);
    const uint32_t prescaler = (ticks / kMaxPeriod) + 1U;

    g_period = ticks / prescaler;

    if (g_period == 0U) {
        return false;
    }

    g_htim12.Instance = TIM12;
    g_htim12.Init.Prescaler = prescaler - 1U;
    g_htim12.Init.CounterMode = TIM_COUNTERMODE_UP;
    g_htim12.Init.Period = g_period - 1U;
    g_htim12.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    g_htim12.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    TIM_OC_InitTypeDef output = {};
    output.OCMode = TIM_OCMODE_PWM1;
    output.Pulse = 0U;
    output.OCPolarity = TIM_OCPOLARITY_HIGH;
    output.OCFastMode = TIM_OCFAST_DISABLE;

    if (HAL_TIM_PWM_Init(&g_htim12) != HAL_OK || HAL_TIM_PWM_ConfigChannel(&g_htim12, &output, TIM_CHANNEL_2) != HAL_OK) {
        stopPwm();
        return false;
    }

    // PB15 as TIM12 CH2 on AF9
    HAL_TIM_MspPostInit(&g_htim12);

    // The compare register is preloaded by now, so there is a 1 frame delay in application
    applyPulse();

    if (HAL_TIM_PWM_Start(&g_htim12, TIM_CHANNEL_2) != HAL_OK) {
        stopPwm();
        return false;
    }

    g_owner = this;

    return true;
}

void Servo::stopPwm() {
    HAL_TIM_PWM_Stop(&g_htim12, TIM_CHANNEL_2);
    HAL_TIM_PWM_DeInit(&g_htim12);
    __HAL_RCC_TIM12_CLK_DISABLE();

    HAL_GPIO_DeInit(Servo_PWM_GPIO_Port, Servo_PWM_Pin);

    g_owner = nullptr;
}

void Servo::applyPulse() {
    // PWM mode leaves the compare register preloaded, so changes apply next frame
    TIM12->CCR2 = static_cast<uint32_t>((static_cast<uint64_t>(pulse_us_) * g_period) / kPeriodUs);
}

DeviceStatus Servo::collect() {
    uint16_t current_counts = 0;
    uint16_t feedback_counts = 0;
    uint64_t current_ticks = 0;
    uint64_t feedback_ticks = 0;

    if (current_ == nullptr || feedback_ == nullptr) {
        return DeviceStatus::kBusError;
    }

    const DeviceStatus current_status = current_->latest(current_counts, current_ticks);

    if (current_status != DeviceStatus::kOk) {
        return current_status;
    }

    const DeviceStatus feedback_status = feedback_->latest(feedback_counts, feedback_ticks);

    if (feedback_status != DeviceStatus::kOk) {
        return feedback_status;
    }

    if (current_ticks == current_ticks_ || feedback_ticks == feedback_ticks_) {
        return DeviceStatus::kNotAttached;
    }

    current_ticks_ = current_ticks;
    feedback_ticks_ = feedback_ticks;

    // Pick time from the most recent conversion since they happen seperately
    sample_.time_ticks = (current_ticks > feedback_ticks) ? current_ticks : feedback_ticks;
    sample_.id++;
    sample_.motor_current_counts = current_counts;
    sample_.feedback_counts = feedback_counts;
    samples_.push(sample_);

    return DeviceStatus::kOk;
}
