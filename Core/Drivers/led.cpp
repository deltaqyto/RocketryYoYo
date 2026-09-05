/**
 * @file led.cpp
 * @brief RGB status LED on PC13/PC14/PC15 for blink codes
 *
 * Software PWM. Optimised to interrupt on state transitions only, reducing interruption.
 * Uses TIM4 for operations.
 * Supports n blink codes with static colour, colour calibration.
 */
#include "led.h"

#include "main.h"

namespace {

    constexpr uint32_t kPins[] = {GPIO_PIN_13, GPIO_PIN_14, GPIO_PIN_15};
    constexpr uint32_t kAll = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;

    constexpr uint32_t kFrameHz = 120;

    // Cap since the timer is able to count higher by default
    constexpr uint32_t kDutyMax = 255;

    // TIM4 is 16 bit. 2**16 is used as a sentinel value, so cap max period to 2**16-1.
    constexpr uint32_t kMaxPeriod = (1u << 16) - 1u;

    // Take the lowest interrupt priority (15)
    constexpr uint32_t kIrqPriority = (1U << __NVIC_PRIO_BITS) - 1U;

    constexpr rgbled::Rgb kColours[] = {
        {255, 0, 0}, // red
        {0, 255, 0}, // green
        {0, 0, 255}, // blue
        {255, 255, 0}, // yellow
        {0, 255, 255}, // cyan
        {255, 0, 255}, // magenta
        {255, 255, 255}, // white
    };

    TIM_HandleTypeDef g_htim4;

    rgbled::Rgb g_requested{0, 0, 0};
    rgbled::Rgb g_calibration{255, 255, 255};
    rgbled::Program g_program = rgbled::kOff;
    volatile bool g_attached = false;

    // Counter ticks in one frame, ARR + 1
    uint32_t g_period = 0;

    // ISR side program copy. Units in frames
    volatile uint32_t g_duty[3] = {0, 0, 0};
    volatile uint16_t g_on_frames = 0;
    volatile uint16_t g_gap_frames = 0;
    volatile uint16_t g_tail_frames = 0;
    volatile uint8_t g_count = 0;
    volatile uint8_t g_repeat = 0;
    volatile bool g_enabled = true;
    volatile bool g_done = false;

    // Program phase
    uint16_t g_remaining = 0;
    uint8_t g_flash = 0;
    uint8_t g_cycles = 0;
    bool g_lit = false;

    inline volatile uint32_t& compare(uint32_t channel) {
        return (&TIM4->CCR1)[channel];
    }

    uint16_t to_frames(uint16_t ms) {
        if (ms == 0) {
            return 0;
        }

        const uint32_t frames = ((uint32_t)ms * kFrameHz + 500U) / 1000U;
        return (frames != 0U) ? (uint16_t)frames : 1U;
    }

    void stop_timer() {
        HAL_NVIC_DisableIRQ(TIM4_IRQn);
        HAL_TIM_Base_Stop_IT(&g_htim4);
        HAL_TIM_Base_DeInit(&g_htim4);
        __HAL_RCC_TIM4_CLK_DISABLE();
    }

    void config_timer() {
        __HAL_RCC_TIM4_CLK_ENABLE();

        // TIM4 is on APB1. Whenever the APB1 prescaler is not 1 the timer clock runs at twice PCLK1 - derived at runtime so a clock change cannot silently shift the PWM frequency.
        // Applied by claude.
        uint32_t timer_clk = HAL_RCC_GetPCLK1Freq();
        if ((RCC->CFGR & RCC_CFGR_PPRE1) != 0U) {
            timer_clk *= 2U;
        }

        // Find the smallest prescaler that brings one frame inside 16 bits
        const uint32_t ticks = timer_clk / kFrameHz;
        const uint32_t prescaler = (ticks / kMaxPeriod) + 1U;
        g_period = ticks / prescaler;

        g_htim4.Instance = TIM4;
        g_htim4.Init.Prescaler = prescaler - 1U;
        g_htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
        g_htim4.Init.Period = g_period - 1U;
        g_htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
        g_htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

        if (HAL_TIM_Base_Init(&g_htim4) != HAL_OK) {
            Error_Handler();
        }

        // Frozen output compare on channels 1-3. Match raises CCxIF
        TIM4->CCMR1 = 0;
        TIM4->CCMR2 = 0;

        // HAL_TIM_Base_Init() pulses EGR.UG, which leaves UIF set
        TIM4->SR = 0;

        // Priority registers reset to 0. Correct the priority before start_timer()
        HAL_NVIC_SetPriority(TIM4_IRQn, kIrqPriority, 0);
    }

    void start_timer() {
        HAL_NVIC_EnableIRQ(TIM4_IRQn);

        if (HAL_TIM_Base_Start_IT(&g_htim4) != HAL_OK) {
            Error_Handler();
        }
    }

    // Apply revision to blink pattern and colour without light glitching
    void commit(bool restart) {
        const rgbled::Rgb gain = g_calibration;

        const uint32_t scaled[3] = {
            (g_requested.r * gain.r) / kDutyMax,
            (g_requested.g * gain.g) / kDutyMax,
            (g_requested.b * gain.b) / kDutyMax,
        };

        uint32_t ticks[3];
        for (uint32_t i = 0; i < 3; i++) {
            // Worst case is 255 * kMaxPeriod, which does not overflow
            ticks[i] = (scaled[i] * g_period) / kDutyMax;
        }

        const uint16_t on = to_frames(g_program.on_ms);

        // State machine is intolerant to 0 length on times.
        const uint8_t count = (on != 0) ? g_program.count : 0;

        // Disable IRQ for a moment to reapply the led program
        if (g_attached) {
            HAL_NVIC_DisableIRQ(TIM4_IRQn);
        }

        for (uint32_t i = 0; i < 3; i++) {
            g_duty[i] = ticks[i];
        }

        g_on_frames = on;
        g_gap_frames = to_frames(g_program.gap_ms);
        g_tail_frames = to_frames(g_program.tail_ms);
        g_count = count;
        g_repeat = g_program.repeat;

        if (restart) {
            // Leaving g_flash on count -1 causes the next run to begin operation from the start
            g_flash = (count != 0) ? (uint8_t)(count - 1) : 0;
            g_remaining = 0;
            g_cycles = 0;
            g_lit = false;
            g_done = false;
        }

        // Turn IRQ back on
        if (g_attached) {
            HAL_NVIC_EnableIRQ(TIM4_IRQn);
        }
    }

    // Schedule next flash segment
    void next_segment() {
        if (g_lit) {
            const uint16_t dark = ((g_flash + 1) < g_count) ? g_gap_frames : g_tail_frames;

            if (dark != 0) {
                g_lit = false;
                g_remaining = dark;
                return;
            }
        }

        if ((g_flash + 1) < g_count) {
            g_flash++;
        } else {
            if (g_repeat != 0 && g_cycles >= g_repeat) {
                g_done = true;
                return;
            }

            g_cycles++;
            g_flash = 0;
        }

        g_lit = true;
        g_remaining = g_on_frames;
    }

    void advance_frame() {
        if (g_count == 0 || g_done) {
            g_lit = false;
            return;
        }

        if (g_remaining == 0) {
            next_segment();

            if (g_done) {
                g_lit = false;
                return;
            }
        }

        g_remaining--;
    }

    // Light the channels that have any activity and schedule next interrupt
    void arm_frame() {
        uint32_t set = 0;
        uint32_t dier = TIM_DIER_UIE;

        for (uint32_t i = 0; i < 3; i++) {
            const uint32_t on = (g_lit && g_enabled) ? g_duty[i] : 0;

            if (on != 0) {
                set |= kPins[i];
            }

            // g_period is ARR + 1, which allows preventing a match from ever happening
            compare(i) = (on == 0 || on >= g_period) ? g_period : on;

            if (on != 0 && on < g_period) {
                dier |= TIM_DIER_CC1IE << i;
            }
        }

        GPIOC->BSRR = set | ((set ^ kAll) << 16);
        TIM4->DIER = dier;
    }

    void isr() {
        const uint32_t sr = TIM4->SR;

        // Shut down any finished LEDs
        uint32_t reset = 0;
        uint32_t handled = 0;

        for (uint32_t i = 0; i < 3; i++) {
            if ((sr & (TIM_SR_CC1IF << i)) != 0U) {
                reset |= kPins[i];
                handled |= TIM_SR_CC1IF << i;
            }
        }

        if (reset != 0U) {
            GPIOC->BSRR = reset << 16;
            TIM4->SR = ~handled;
        }

        // Start up LEDs
        if ((sr & TIM_SR_UIF) != 0U) {
            TIM4->SR = ~TIM_SR_UIF;
            advance_frame();
            arm_frame();
        }
    }

} // namespace

void rgbled::attach() {
    __HAL_RCC_GPIOC_CLK_ENABLE();

    GPIO_InitTypeDef init = {0};
    init.Pin = kAll;
    init.Mode = GPIO_MODE_OUTPUT_PP;
    init.Pull = GPIO_NOPULL;
    init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &init);

    // Turn off LED until first pwm frame
    GPIOC->BSRR = kAll << 16;

    config_timer();
    commit(true);

    g_attached = true;
    start_timer();
}

void rgbled::detach() {
    // The timer handle names no peripheral until the first attach()
    if (g_attached) {
        g_attached = false;
        stop_timer();
    }

    GPIOC->BSRR = kAll << 16;
    HAL_GPIO_DeInit(GPIOC, kAll);

    g_remaining = 0;
    g_flash = 0;
    g_cycles = 0;
    g_lit = false;
}

void rgbled::play(Colour colour, const Program& program) {
    play(kColours[static_cast<uint8_t>(colour)], program);
}

void rgbled::play(Rgb colour, const Program& program) {
    if (colour == g_requested && program == g_program) {
        return;
    }

    g_requested = colour;
    g_program = program;
    commit(true);
}

bool rgbled::done() {
    return g_done;
}

void rgbled::setEnable(bool enabled) {
    g_enabled = enabled;
}

void rgbled::setCalibration(Rgb gains) {
    g_calibration = gains;
    commit(false);
}

// Bypass HAL_TIM_IRQHandler() since it spends far too long on housekeeping
extern "C" void TIM4_IRQHandler(void) {
    // HAL_TIM_IRQHandler(&g_htim4);
    if (g_attached) {
        isr();
    } else {
        TIM4->SR = 0;
    }
}
