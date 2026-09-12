/**
 * @file timer.cpp
 * @brief Counter clocks for the timer peripherals
 */
#include "timer.h"

namespace {

    bool on_apb2(const TIM_TypeDef* instance) {
        return instance == TIM1 || instance == TIM8 || instance == TIM9 || instance == TIM10 || instance == TIM11;
    }

} // namespace

uint32_t timer::clockHz(const TIM_TypeDef* instance) {
    if (instance == nullptr) {
        return 0;
    }

    const bool apb2 = on_apb2(instance);
    const uint32_t bus_hz = apb2 ? HAL_RCC_GetPCLK2Freq() : HAL_RCC_GetPCLK1Freq();
    const uint32_t prescaler = RCC->CFGR & (apb2 ? RCC_CFGR_PPRE2 : RCC_CFGR_PPRE1);

    // Whenever an APB prescaler is not 1 the timers on that bus run at twice its clock
    // Applied by claude.
    return (prescaler != 0U) ? bus_hz * 2U : bus_hz;
}
