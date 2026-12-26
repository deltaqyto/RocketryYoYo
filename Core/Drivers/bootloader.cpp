/**
 * @file bootloader.cpp
 * @brief Software entry into the STM32 system bootloader
 */
#include "bootloader.h"

#include <stdint.h>

#include "main.h"

#include "clock.h"
#include "usb.h"

namespace {

    constexpr uint32_t kSystemMemory = 0x1FFF0000u;

    // Values of RTC backup register BKP18R, which keeps its value across a reset
    constexpr uint32_t kRequestMagic = 0xB007C0DEu;
    constexpr uint32_t kEnteredMagic = 0xB007ED0Eu;

    constexpr uint32_t kReplyUs = 100000;
    // Long enough for the host to see the device leave
    constexpr uint32_t kDetachUs = 50000;

    bool g_requested = false;
    uint64_t g_due_ticks = 0;

    // Only valid from the reset state, before a clock, a peripheral or an interrupt has been configured
    void jumpToBootloader() {
        RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
        (void)RCC->APB2ENR;
        SYSCFG->MEMRMP = SYSCFG_MEMRMP_MEM_MODE_0;

        SCB->VTOR = kSystemMemory;

        const uint32_t stack = *reinterpret_cast<volatile uint32_t*>(kSystemMemory);
        const uint32_t entry = *reinterpret_cast<volatile uint32_t*>(kSystemMemory + 4u);

        __set_MSP(stack);
        __DSB();
        __ISB();

        reinterpret_cast<void (*)()>(entry)();

        while (true) {
        }
    }

    // Runs after SystemInit() and before main()
    __attribute__((constructor)) void bootGuard() {
        const uint32_t marker = RTC->BKP18R;

        if (marker != kRequestMagic && marker != kEnteredMagic) {
            return;
        }

        RCC->APB1ENR |= RCC_APB1ENR_PWREN;
        (void)RCC->APB1ENR;
        PWR->CR |= PWR_CR_DBP;

        if (marker == kRequestMagic) {
            RTC->BKP18R = kEnteredMagic;
            jumpToBootloader();
        }

        RTC->BKP18R = 0;

        // The bootloader starts an image with its own clocks still set up, so reset again for a clean start
        if (RCC->CFGR != 0 || (RCC->CR & RCC_CR_PLLON) != 0) {
            NVIC_SystemReset();
        }
    }

} // namespace

void bootloader::requestReboot() {
    g_requested = true;
    g_due_ticks = clock::ticks64() + static_cast<uint64_t>(kReplyUs) * clock::kTicksPerUs;
}

void bootloader::update() {
    if (!g_requested || clock::ticks64() < g_due_ticks) {
        return;
    }

    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();
    RTC->BKP18R = kRequestMagic;

    usb::detach();
    clock::delayUs(kDetachUs);

    NVIC_SystemReset();
}
