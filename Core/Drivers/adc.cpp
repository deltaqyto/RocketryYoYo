/**
 * @file adc.cpp
 * @brief ADC conversion driver
 */
#include "adc.h"

#include "clock.h"

/*
 * ADC converters are handed a number of channels to monitor.
 * These are polled repeatedly and the most recent readings are presented as required
 */

extern "C" ADC_HandleTypeDef hadc1;
extern "C" ADC_HandleTypeDef hadc2;

namespace {

    constexpr uint32_t kConverterCount = 2;
    constexpr uint8_t kMaxPerConverter = 4;

    constexpr uint8_t kNoSlot = 0xFF;

    // The widest sample time takes 23 us
    constexpr uint32_t kConversionTimeoutTicks = 100 * clock::kTicksPerUs;

    ADC_HandleTypeDef* const kHandles[kConverterCount] = {&hadc1, &hadc2};

    /// Indexed by SampleTime
    constexpr uint32_t kSampleTimes[] = {
        ADC_SAMPLETIME_3CYCLES,
        ADC_SAMPLETIME_15CYCLES,
        ADC_SAMPLETIME_28CYCLES,
        ADC_SAMPLETIME_56CYCLES,
        ADC_SAMPLETIME_84CYCLES,
        ADC_SAMPLETIME_112CYCLES,
        ADC_SAMPLETIME_144CYCLES,
        ADC_SAMPLETIME_480CYCLES,
    };

    constexpr uint32_t kRank = 1;

    /// A schedule slot for a converter
    struct Slot {
        const adc::Channel* owner; ///< nullptr while the slot is free
        uint32_t channel;
        uint32_t sample_time;
        uint64_t time_ticks; ///< Unique per conversion
        uint16_t counts;
        DeviceStatus status;
    };

    /// A full converter schedule
    struct Schedule {
        Slot slots[kMaxPerConverter];
        const adc::Channel* in_flight; ///< Owner of the running conversion, nullptr when idle
        uint32_t started_ticks;
        uint8_t position;
        uint8_t loaded; ///< Currently active slot
        bool up;
    };

    Schedule g_schedules[kConverterCount] = {};

    uint32_t index_of(adc::Converter converter) {
        return (uint32_t)converter;
    }

    Schedule* schedule_of(adc::Converter converter) {
        const uint32_t index = index_of(converter);

        if (index >= kConverterCount) {
            return nullptr;
        }

        return &g_schedules[index];
    }

    /// Find a slot assigned to a channel, or a free slot for nullptr. kNoSlot if there is none
    uint8_t find(const Schedule& schedule, const adc::Channel* owner) {
        for (uint8_t index = 0; index < kMaxPerConverter; index++) {
            if (schedule.slots[index].owner == owner) {
                return index;
            }
        }

        return kNoSlot;
    }

    /// Move to the next attached slot (including current one). False if nothing is attached
    bool advance(Schedule& schedule) {
        for (uint8_t step = 1; step <= kMaxPerConverter; step++) {
            const uint8_t index = static_cast<uint8_t>((schedule.position + step) % kMaxPerConverter);

            if (schedule.slots[index].owner != nullptr) {
                schedule.position = index;
                return true;
            }
        }

        return false;
    }

    bool collect(Schedule& schedule, ADC_HandleTypeDef* handle) {
        Slot& slot = schedule.slots[schedule.position];

        // The slot may have been detached or handed to another channel
        const bool owned = slot.owner == schedule.in_flight;

        if ((handle->Instance->SR & ADC_SR_EOC) != 0) {
            // Reading data causes EOC to reset
            const uint16_t counts = static_cast<uint16_t>(handle->Instance->DR);

            if (owned) {
                slot.time_ticks = clock::ticks64();
                slot.counts = counts;
                slot.status = DeviceStatus::kOk;
            }
        } else if (clock::ticks() - schedule.started_ticks < kConversionTimeoutTicks) {
            return false;
        } else if (owned) {
            slot.status = DeviceStatus::kBusError;
        }

        schedule.in_flight = nullptr;
        advance(schedule);

        return true;
    }

    /// Activate the next analog channel and start reading it
    void start(Schedule& schedule, ADC_HandleTypeDef* handle) {
        if (schedule.slots[schedule.position].owner == nullptr && !advance(schedule)) {
            return;
        }

        Slot& slot = schedule.slots[schedule.position];

        if (schedule.loaded != schedule.position) {
            ADC_ChannelConfTypeDef config = {};
            config.Channel = slot.channel;
            config.Rank = kRank;
            config.SamplingTime = slot.sample_time;

            if (HAL_ADC_ConfigChannel(handle, &config) != HAL_OK) {
                slot.status = DeviceStatus::kBusError;
                schedule.loaded = kNoSlot;
                advance(schedule);
                return;
            }

            schedule.loaded = schedule.position;
        }

        schedule.started_ticks = clock::ticks();
        schedule.in_flight = slot.owner;

        SET_BIT(handle->Instance->CR2, ADC_CR2_SWSTART);
    }

} // namespace

bool adc::init() {
    bool ok = true;

    for (uint32_t index = 0; index < kConverterCount; index++) {
        ok = initConverter((Converter)index) && ok;
    }

    return ok;
}

bool adc::initConverter(Converter converter) {
    const uint32_t index = index_of(converter);

    if (index >= kConverterCount) {
        return false;
    }

    ADC_HandleTypeDef* handle = kHandles[index];
    Schedule& schedule = g_schedules[index];

    schedule.up = false;
    schedule.in_flight = nullptr;
    schedule.position = 0;

    schedule.loaded = kNoSlot;

    if (handle->Instance == nullptr) {
        return false;
    }

    if (HAL_ADC_DeInit(handle) != HAL_OK) {
        return false;
    }

    if (HAL_ADC_Init(handle) != HAL_OK) {
        return false;
    }

    __HAL_ADC_ENABLE(handle);

    // Wait for the adc to wake up
    volatile uint32_t spin = ADC_STAB_DELAY_US * (SystemCoreClock / 1000000U);

    while (spin != 0) {
        spin--;
    }

    schedule.up = true;

    return true;
}

bool adc::ready(Converter converter) {
    const Schedule* schedule = schedule_of(converter);

    return schedule != nullptr && schedule->up;
}

void adc::update(const clock::Tick&) {
    for (uint32_t index = 0; index < kConverterCount; index++) {
        Schedule& schedule = g_schedules[index];

        if (!schedule.up) {
            continue;
        }

        ADC_HandleTypeDef* handle = kHandles[index];

        if (schedule.in_flight != nullptr && !collect(schedule, handle)) {
            continue;
        }

        start(schedule, handle);
    }
}

bool adc::Channel::attach() const {
    Schedule* schedule = schedule_of(converter_);

    if (schedule == nullptr || !schedule->up || find(*schedule, this) != kNoSlot) {
        return false;
    }

    const uint8_t free = find(*schedule, nullptr);

    if (free == kNoSlot) {
        return false;
    }

    Slot& slot = schedule->slots[free];
    slot.owner = this;
    slot.channel = channel_;
    slot.sample_time = kSampleTimes[static_cast<uint8_t>(sample_time_)];
    slot.time_ticks = 0;
    slot.counts = 0;
    slot.status = DeviceStatus::kNotAttached;

    // The sequencer may still hold whichever channel used this slot before
    if (schedule->loaded == free) {
        schedule->loaded = kNoSlot;
    }

    return true;
}

void adc::Channel::detach() const {
    Schedule* schedule = schedule_of(converter_);

    if (schedule == nullptr) {
        return;
    }

    const uint8_t index = find(*schedule, this);

    if (index != kNoSlot) {
        schedule->slots[index].owner = nullptr;
    }
}

DeviceStatus adc::Channel::latest(uint16_t& counts, uint64_t& time_ticks) const {
    const Schedule* schedule = schedule_of(converter_);

    if (schedule == nullptr) {
        return DeviceStatus::kNotAttached;
    }

    const uint8_t index = find(*schedule, this);

    if (index == kNoSlot) {
        return DeviceStatus::kNotAttached;
    }

    const Slot& slot = schedule->slots[index];

    // If sensor read ok, return count
    if (slot.status == DeviceStatus::kOk) {
        counts = slot.counts;
        time_ticks = slot.time_ticks;
    }

    return slot.status;
}
