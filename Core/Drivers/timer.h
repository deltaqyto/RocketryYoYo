/**
 * @file timer.h
 * @brief Counter clocks for the timer peripherals
 */
#pragma once

#include <stdint.h>

#include "stm32f4xx_hal.h"

namespace timer {

    /// Clock rate for a timer's counter. 0 if instance is null
    uint32_t clockHz(const TIM_TypeDef* instance);

} // namespace timer
