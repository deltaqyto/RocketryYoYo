/**
 * @file adc.h
 * @brief ADC conversion driver
 */
#pragma once

#include <stdint.h>

#include "stm32f4xx_hal.h"

#include "clock.h"
#include "device_types.h"

namespace adc {

    /// 12 bits output
    inline constexpr uint16_t kFullScale = (1 << 12) - 1;

    /// System voltage
    inline constexpr float kReferenceV = 3.3f;

    enum class Converter : uint8_t {
        k1,
        k2,
    };

    enum class SampleTime : uint8_t {
        k3Cycles,
        k15Cycles,
        k28Cycles,
        k56Cycles,
        k84Cycles,
        k112Cycles,
        k144Cycles,
        k480Cycles,
    };

    /// Init all converters
    bool init();

    /// Init one converter
    bool initConverter(Converter converter);

    /// Check if converter is ready to be used
    bool ready(Converter converter);

    /// Update each converter
    void update(const clock::Tick& tick);

    inline constexpr float volts(uint16_t counts) {
        return (static_cast<float>(counts) * kReferenceV) / static_cast<float>(kFullScale);
    }

    /// One analog input on a converter
    class Channel {
    public:
        /// Channel is a HAL ADC_CHANNEL_n
        constexpr Channel(Converter converter, uint32_t channel, SampleTime sample_time)
            : converter_(converter),
              channel_(channel),
              sample_time_(sample_time) {
        }

        /// Put the channel on its converter's schedule. False if the converter is down, the schedule is full, or the channel is already attached
        bool attach() const;

        /// Take the channel off the schedule
        void detach() const;

        /// Get count and time of the most recent conversion, kNotAttached until one conversion has been completed
        DeviceStatus latest(uint16_t& counts, uint64_t& time_ticks) const;

    private:
        Converter converter_;
        uint32_t channel_;
        SampleTime sample_time_;
    };

} // namespace adc
