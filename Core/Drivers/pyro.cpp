/**
 * @file pyro.cpp
 * @brief VN5E160S driven pyrotechnic channel driver
 */
#include "pyro.h"

#include "main.h"

#include "clock.h"
#include "timer.h"

/*
 * Pyros will register as kFault once they burn through
 */

namespace {

    struct Pins {
        GPIO_TypeDef* fire_port;
        uint16_t fire_pin;
        GPIO_TypeDef* status_port;
        uint16_t status_pin;
    };

    /// Indexed by Channel
    const Pins kPins[] = {
        {Pyro_A_GPIO_Port, Pyro_A_Pin, Pyro_Sense_A_GPIO_Port, Pyro_Sense_A_Pin},
        {Pyro_B_GPIO_Port, Pyro_B_Pin, Pyro_Sense_B_GPIO_Port, Pyro_Sense_B_Pin},
        {Pyro_C_GPIO_Port, Pyro_C_Pin, Pyro_Sense_C_GPIO_Port, Pyro_Sense_C_Pin},
        {Pyro_D_GPIO_Port, Pyro_D_Pin, Pyro_Sense_D_GPIO_Port, Pyro_Sense_D_Pin},
    };

    static_assert(sizeof(kPins) / sizeof(kPins[0]) == Pyro::kChannels, "Pin table no longer covers every channel");

    /// Per datasheet time to settle after turning off
    constexpr uint32_t kOffSettleUs = 1200;

    /// Per datasheet time to settle after turning on
    constexpr uint32_t kOnSettleUs = 200;

    /// Cutoff tick rate
    constexpr uint32_t kCutoffHz = 1000;

    // TIM6 is 16 bit
    constexpr uint32_t kMaxPeriod = (1u << 16) - 1u;

    constexpr uint32_t kCutoffIrqPriority = 1;

    TIM_HandleTypeDef g_htim6;

    Pyro* g_owner = nullptr;

    /// Milliseconds left on a channel's firing event. 0 = off/done
    volatile uint16_t g_remaining_ms[Pyro::kChannels] = {};

    void config_pins() {
        __HAL_RCC_GPIOA_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();
        __HAL_RCC_GPIOC_CLK_ENABLE();

        for (uint8_t index = 0; index < Pyro::kChannels; index++) {
            const Pins& pins = kPins[index];

            HAL_GPIO_WritePin(pins.fire_port, pins.fire_pin, GPIO_PIN_RESET);

            GPIO_InitTypeDef fire = {};
            fire.Pin = pins.fire_pin;
            fire.Mode = GPIO_MODE_OUTPUT_PP;
            fire.Pull = GPIO_NOPULL;
            fire.Speed = GPIO_SPEED_FREQ_LOW;
            HAL_GPIO_Init(pins.fire_port, &fire);

            GPIO_InitTypeDef status = {};
            status.Pin = pins.status_pin;
            status.Mode = GPIO_MODE_INPUT;
            status.Pull = GPIO_NOPULL;
            HAL_GPIO_Init(pins.status_port, &status);
        }
    }

    void cutoff_isr() {
        for (uint8_t index = 0; index < Pyro::kChannels; index++) {
            if (g_remaining_ms[index] == 0) {
                continue;
            }

            g_remaining_ms[index]--;

            if (g_remaining_ms[index] == 0) {
                HAL_GPIO_WritePin(kPins[index].fire_port, kPins[index].fire_pin, GPIO_PIN_RESET);
            }
        }
    }

} // namespace

bool Pyro::attach() {
    detach();

    if (!clock::ready()) {
        status_ = DeviceStatus::kClockStopped;
        return false;
    }

    // Another instance is holding the pyro lines
    if (g_owner != nullptr) {
        status_ = DeviceStatus::kBadConfiguration;
        return false;
    }

    config_pins();

    const uint64_t now = clock::ticks64();

    for (uint8_t index = 0; index < kChannels; index++) {
        // Turn off all channels
        driveFire(index, false, now);
    }

    if (!startCutoff()) {
        status_ = DeviceStatus::kBadConfiguration;
        return false;
    }

    attached_ = true;
    status_ = DeviceStatus::kOk;

    return true;
}

void Pyro::detach() {
    armed_ = false;

    if (attached_) {
        // Drive all firing channels off
        for (uint8_t index = 0; index < kChannels; index++) {
            g_remaining_ms[index] = 0;
            HAL_GPIO_WritePin(kPins[index].fire_port, kPins[index].fire_pin, GPIO_PIN_RESET);
        }

        stopCutoff();
    }

    for (uint8_t index = 0; index < kChannels; index++) {
        channels_[index] = {};
    }

    attached_ = false;
    status_ = DeviceStatus::kNotAttached;
}

void Pyro::update(const clock::Tick& tick) {
    if (!attached_) {
        return;
    }

    const uint64_t now = tick.now_ticks;

    for (uint8_t index = 0; index < kChannels; index++) {
        // Mark the channel as no longer firing
        if (channels_[index].firing && g_remaining_ms[index] == 0) {
            driveFire(index, false, now);
        }

        readStatus(index, now);
    }
}

DeviceStatus Pyro::status() const {
    return status_;
}

void Pyro::arm() {
    if (attached_) {
        armed_ = true;
    }
}

void Pyro::disarm() {
    armed_ = false;

    if (!attached_) {
        return;
    }

    const uint64_t now = clock::ticks64();

    for (uint8_t index = 0; index < kChannels; index++) {
        if (channels_[index].firing) {
            driveFire(index, false, now);
        }
    }
}

bool Pyro::armed() const {
    return armed_;
}

bool Pyro::fire(Channel channel) {
    const uint8_t index = static_cast<uint8_t>(channel);

    if (!attached_ || !armed_ || index >= kChannels) {
        return false;
    }

    // Ignore duplicate fire commands on a firing channel
    if (channels_[index].firing) {
        return false;
    }

    driveFire(index, true, clock::ticks64());

    return true;
}

bool Pyro::firing(Channel channel) const {
    const uint8_t index = static_cast<uint8_t>(channel);

    return index < kChannels && channels_[index].firing;
}

bool Pyro::anyFiring() const {
    for (uint8_t index = 0; index < kChannels; index++) {
        if (channels_[index].firing) {
            return true;
        }
    }

    return false;
}

Pyro::Diagnostic Pyro::diagnostic(Channel channel) const {
    const uint8_t index = static_cast<uint8_t>(channel);

    if (!attached_ || index >= kChannels) {
        return Diagnostic::kUnknown;
    }

    return channels_[index].diagnostic;
}

bool Pyro::ready(Channel channel) const {
    return !firing(channel) && diagnostic(channel) == Diagnostic::kOk;
}

bool Pyro::startCutoff() {
    __HAL_RCC_TIM6_CLK_ENABLE();

    const uint32_t timer_clk = timer::clockHz(TIM6);

    // Try and find the smallest prescaler that scales a tick to within 16 bit
    const uint32_t ticks = timer_clk / kCutoffHz;
    const uint32_t prescaler = (ticks / kMaxPeriod) + 1U;
    const uint32_t period = ticks / prescaler;

    if (timer_clk == 0U || period == 0U) {
        __HAL_RCC_TIM6_CLK_DISABLE();
        return false;
    }

    g_htim6.Instance = TIM6;
    g_htim6.Init.Prescaler = prescaler - 1U;
    g_htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
    g_htim6.Init.Period = period - 1U;
    g_htim6.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    g_htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_Base_Init(&g_htim6) != HAL_OK) {
        stopCutoff();
        return false;
    }

    // Clear the update flag to avoid immediate firing
    TIM6->SR = 0;

    // Priority registers reset to 0, fix them before use
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, kCutoffIrqPriority, 0);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);

    if (HAL_TIM_Base_Start_IT(&g_htim6) != HAL_OK) {
        stopCutoff();
        return false;
    }

    g_owner = this;

    return true;
}

void Pyro::stopCutoff() {
    HAL_NVIC_DisableIRQ(TIM6_DAC_IRQn);
    HAL_TIM_Base_Stop_IT(&g_htim6);
    HAL_TIM_Base_DeInit(&g_htim6);
    __HAL_RCC_TIM6_CLK_DISABLE();

    g_owner = nullptr;
}

void Pyro::driveFire(uint8_t index, bool up, uint64_t now) {
    const Pins& pins = kPins[index];
    State& state = channels_[index];

    if (up) {
        // Set up turn-off time and start firing
        g_remaining_ms[index] = kFireMs;
        HAL_GPIO_WritePin(pins.fire_port, pins.fire_pin, GPIO_PIN_SET);
    } else {
        // Cancel scheduled turn-off time and stop firing
        g_remaining_ms[index] = 0;
        HAL_GPIO_WritePin(pins.fire_port, pins.fire_pin, GPIO_PIN_RESET);
    }

    state.firing = up;
    state.settle_ticks = now + static_cast<uint64_t>(up ? kOnSettleUs : kOffSettleUs) * clock::kTicksPerUs;

    // Set the line unknown until it settles
    state.diagnostic = Diagnostic::kUnknown;
}

void Pyro::readStatus(uint8_t index, uint64_t now) {
    State& state = channels_[index];

    if (now < state.settle_ticks) {
        state.diagnostic = Diagnostic::kUnknown;
        return;
    }

    // High indicates no problems
    if (HAL_GPIO_ReadPin(kPins[index].status_port, kPins[index].status_pin) == GPIO_PIN_SET) {
        state.diagnostic = Diagnostic::kOk;
        return;
    }

    state.diagnostic = state.firing ? Diagnostic::kFault : Diagnostic::kOpen;
}

// Bypass HAL_TIM_IRQHandler() since it spends far too long on housekeeping
extern "C" void TIM6_DAC_IRQHandler(void) {
    TIM6->SR = ~TIM_SR_UIF;

    if (g_owner != nullptr) {
        cutoff_isr();
    }
}
