/**
 * @file clock.cpp
 * @brief 64 bit hardware clock on timer 5
 */
#include "clock.h"

#include "main.h"
#include "timer.h"

namespace {

    constexpr uint32_t kTickHz = clock::kTicksPerSecond;

    // Take the highest interrupt priority for clock epoch update
    constexpr uint32_t kIrqPriority = 0;

    TIM_HandleTypeDef g_htim5;
    bool g_running = false;

    // Epochs of the 32 bit counter
    volatile uint32_t g_epoch = 0;

    uint64_t g_pass_ticks = 0;

} // namespace

bool clock::init() {
    __HAL_RCC_TIM5_CLK_ENABLE();

    const uint32_t timer_clk = timer::clockHz(TIM5);

    // The tick rate has to divide the timer clock exactly, since fractions are unrepresentable
    if (timer_clk == 0U || (timer_clk % kTickHz) != 0U) {
        return false;
    }

    g_htim5.Instance = TIM5;
    g_htim5.Init.Prescaler = (timer_clk / kTickHz) - 1U;
    g_htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
    g_htim5.Init.Period = 0xFFFFFFFFU;
    g_htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    g_htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_Base_Init(&g_htim5) != HAL_OK) {
        return false;
    }

    // HAL_TIM_Base_Init() pulses EGR.UG, which leaves UIF set
    __HAL_TIM_CLEAR_FLAG(&g_htim5, TIM_FLAG_UPDATE);

    g_epoch = 0;

    HAL_NVIC_SetPriority(TIM5_IRQn, kIrqPriority, 0);
    HAL_NVIC_EnableIRQ(TIM5_IRQn);

    if (HAL_TIM_Base_Start_IT(&g_htim5) != HAL_OK) {
        return false;
    }

    g_running = true;
    return true;
}

bool clock::ready() {
    return g_running;
}

uint32_t clock::ticks() {
    return TIM5->CNT;
}

uint64_t clock::ticks64() {
    if (!g_running) {
        return 0;
    }

    uint32_t epoch;
    uint32_t count;
    bool pending;

    // Keep re-reading until getting a stable epoch
    do {
        epoch = g_epoch;
        count = TIM5->CNT;
        // Check if a timer reset has occurred recently (and we have not updated epoch yet)
        pending = (TIM5->SR & TIM_SR_UIF) != 0U;
    } while (epoch != g_epoch);

    // If the timer reset recently, and the count is low, increment the epoch on our copy only
    if (pending && count < 0x80000000U) {
        epoch++;
    }

    return ((uint64_t)epoch << 32) | count;
}

uint32_t clock::micros() {
    // Truncating the full tick count, ensures a wrapped counter still works for differences
    return (uint32_t)(ticks64() / kTicksPerUs);
}

uint64_t clock::micros64() {
    return ticks64() / kTicksPerUs;
}

clock::Tick clock::nextTick() {
    const uint64_t now = ticks64();
    const Tick tick = {now, static_cast<uint32_t>(now - g_pass_ticks)};

    g_pass_ticks = now;

    return tick;
}

void clock::delayUs(uint32_t us) {
    if (!g_running) {
        return;
    }

    const uint32_t start = TIM5->CNT;
    const uint32_t target = us * kTicksPerUs;

    while ((TIM5->CNT - start) < target) {
    }
}

// Bypass HAL_TIM_IRQHandler and directly update the epoch
extern "C" void TIM5_IRQHandler(void) {
    TIM5->SR = ~TIM_SR_UIF;
    g_epoch++;
}
