/**
 * @file spi.cpp
 * @brief Bringup of and transfers on the SPI buses
 */
#include "spi.h"

// Configured by the generated MX_SPI*_Init()
extern "C" SPI_HandleTypeDef hspi1;
extern "C" SPI_HandleTypeDef hspi3;

namespace {

    constexpr uint32_t kBusCount = 2;

    /// List of errors indicating the bus is not functional
    constexpr uint32_t kFaults = HAL_SPI_ERROR_MODF | HAL_SPI_ERROR_OVR | HAL_SPI_ERROR_FRE | HAL_SPI_ERROR_FLAG;

    /// Valid prescaler options for the SPI bus
    constexpr uint32_t kPrescalers[] = {SPI_BAUDRATEPRESCALER_2, SPI_BAUDRATEPRESCALER_4, SPI_BAUDRATEPRESCALER_8, SPI_BAUDRATEPRESCALER_16,
                                        SPI_BAUDRATEPRESCALER_32, SPI_BAUDRATEPRESCALER_64, SPI_BAUDRATEPRESCALER_128, SPI_BAUDRATEPRESCALER_256};

    constexpr uint32_t kPrescalerCount = sizeof(kPrescalers) / sizeof(kPrescalers[0]);

    SPI_HandleTypeDef* const kHandles[kBusCount] = {&hspi1, &hspi3};

    bool g_up[kBusCount] = {};

    struct BusConfig {
        uint32_t polarity;
        uint32_t phase;
        uint32_t prescaler;
        bool valid;
    };

    /// Current configuration per bus
    BusConfig g_config[kBusCount] = {};

    /// Devices asserting CS holds
    const spi::Device* g_held[kBusCount] = {};

    uint32_t index_of(spi::Bus bus) {
        return (uint32_t)bus;
    }

    SPI_HandleTypeDef* live_handle(spi::Bus bus) {
        const uint32_t slot = index_of(bus);

        if (slot >= kBusCount || !g_up[slot]) {
            return nullptr;
        }

        return kHandles[slot];
    }

    /// Get base clock rate for a specific SPI bus
    uint32_t bus_clock_hz(spi::Bus bus) {
        return (bus == spi::Bus::k1) ? HAL_RCC_GetPCLK2Freq() : HAL_RCC_GetPCLK1Freq();
    }

    /// Determine slowest division that still clears the cap, returning kPrescalerCount if none work.
    uint32_t prescaler_index(uint32_t bus_hz, uint32_t ceiling_hz) {
        for (uint32_t index = 0; index < kPrescalerCount; index++) {
            if ((bus_hz >> (index + 1)) <= ceiling_hz) {
                return index;
            }
        }

        return kPrescalerCount;
    }

    uint32_t polarity_of(spi::Mode mode) {
        return ((uint32_t)mode & 0x2U) ? SPI_POLARITY_HIGH : SPI_POLARITY_LOW;
    }

    uint32_t phase_of(spi::Mode mode) {
        return ((uint32_t)mode & 0x1U) ? SPI_PHASE_2EDGE : SPI_PHASE_1EDGE;
    }

    DeviceStatus completion_status(SPI_HandleTypeDef* handle, HAL_StatusTypeDef result) {
        // Check for fault flags or a hal error
        if (result != HAL_OK || (HAL_SPI_GetError(handle) & kFaults) != 0U) {
            return DeviceStatus::kBusError;
        }

        return DeviceStatus::kOk;
    }

    void enable_port_clock(GPIO_TypeDef* port) {
        if (port == GPIOA) {
            __HAL_RCC_GPIOA_CLK_ENABLE();
        } else if (port == GPIOB) {
            __HAL_RCC_GPIOB_CLK_ENABLE();
        } else if (port == GPIOC) {
            __HAL_RCC_GPIOC_CLK_ENABLE();
        } else if (port == GPIOD) {
            __HAL_RCC_GPIOD_CLK_ENABLE();
        } else if (port == GPIOE) {
            __HAL_RCC_GPIOE_CLK_ENABLE();
        }
    }

} // namespace

bool spi::init() {
    bool ok = true;

    for (uint32_t slot = 0; slot < kBusCount; slot++) {
        ok = initBus((Bus)slot) && ok;
    }

    return ok;
}

bool spi::initBus(Bus bus) {
    const uint32_t slot = index_of(bus);

    if (slot >= kBusCount) {
        return false;
    }

    SPI_HandleTypeDef* handle = kHandles[slot];

    g_up[slot] = false;

    // Wipe the config map since the bus comes up un-set
    g_config[slot] = {};

    // Flush any CS holds on the bus
    g_held[slot] = nullptr;

    // Make sure MX_SPI*_Init() actually ran and set up the bus handle
    // HAL_SPI_DeInit() null checks the handle but not the instance inside it, so it would fault
    if (handle->Instance == nullptr) {
        return false;
    }

    // Re-init bus from scratch
    if (HAL_SPI_DeInit(handle) != HAL_OK) {
        return false;
    }
    if (HAL_SPI_Init(handle) != HAL_OK) {
        return false;
    }

    g_up[slot] = true;
    return true;
}

bool spi::ready(Bus bus) {
    SPI_HandleTypeDef* handle = live_handle(bus);

    if (handle == nullptr) {
        return false;
    }

    return HAL_SPI_GetState(handle) == HAL_SPI_STATE_READY && (HAL_SPI_GetError(handle) & kFaults) == 0U;
}

bool spi::Device::attach() const {
    if (live_handle(bus_) == nullptr) {
        return false;
    }

    // This device runs too slow for the bus to handle
    if (prescaler_index(bus_clock_hz(bus_), clock_hz_) >= kPrescalerCount) {
        return false;
    }

    enable_port_clock(cs_port_);

    // Set CS high, then turn on output mode
    HAL_GPIO_WritePin(cs_port_, cs_pin_, GPIO_PIN_SET);

    GPIO_InitTypeDef init = {0};
    init.Pin = cs_pin_;
    init.Mode = GPIO_MODE_OUTPUT_PP;
    init.Pull = GPIO_PULLUP;
    init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(cs_port_, &init);

    return true;
}

uint32_t spi::Device::clockHz() const {
    const uint32_t bus_hz = bus_clock_hz(bus_);
    const uint32_t index = prescaler_index(bus_hz, clock_hz_);

    if (index >= kPrescalerCount) {
        return 0;
    }

    return bus_hz >> (index + 1);
}

DeviceStatus spi::Device::transfer(const uint8_t* tx, uint8_t* rx, uint16_t length, uint32_t timeout_ms) const {
    SPI_HandleTypeDef* handle = live_handle(bus_);
    const DeviceStatus framed = beginFrame();

    if (framed != DeviceStatus::kOk) {
        return framed;
    }

    // The HAL reads but does not write through the transmit pointer
    const HAL_StatusTypeDef result = HAL_SPI_TransmitReceive(handle, const_cast<uint8_t*>(tx), rx, length, timeout_ms);

    endFrame();

    return completion_status(handle, result);
}

DeviceStatus spi::Device::write(const uint8_t* data, uint16_t length, uint32_t timeout_ms) const {
    SPI_HandleTypeDef* handle = live_handle(bus_);
    const DeviceStatus framed = beginFrame();

    if (framed != DeviceStatus::kOk) {
        return framed;
    }

    const HAL_StatusTypeDef result = HAL_SPI_Transmit(handle, const_cast<uint8_t*>(data), length, timeout_ms);

    endFrame();

    return completion_status(handle, result);
}

DeviceStatus spi::Device::read(uint8_t* rx, uint16_t length, uint32_t timeout_ms) const {
    // Just send out the rx buffer, since a pure rx op is not possible.
    return transfer(rx, rx, length, timeout_ms);
}

DeviceStatus spi::Device::writeThenRead(const uint8_t* tx, uint16_t tx_length, uint8_t* rx, uint16_t rx_length, uint32_t timeout_ms) const {
    SPI_HandleTypeDef* handle = live_handle(bus_);
    const DeviceStatus framed = beginFrame();

    if (framed != DeviceStatus::kOk) {
        return framed;
    }

    HAL_StatusTypeDef result = HAL_SPI_Transmit(handle, const_cast<uint8_t*>(tx), tx_length, timeout_ms);

    // The chip select stays down between the two, since a device given a register address expects the burst that follows in the same frame
    if (result == HAL_OK) {
        result = HAL_SPI_TransmitReceive(handle, rx, rx, rx_length, timeout_ms);
    }

    endFrame();

    return completion_status(handle, result);
}

bool spi::Device::hold() const {
    const uint32_t slot = index_of(bus_);

    if (live_handle(bus_) == nullptr || (g_held[slot] != nullptr && g_held[slot] != this)) {
        return false;
    }

    g_held[slot] = this;
    HAL_GPIO_WritePin(cs_port_, cs_pin_, GPIO_PIN_RESET);

    return true;
}

void spi::Device::release() const {
    const uint32_t slot = index_of(bus_);

    if (g_held[slot] != this) {
        return;
    }

    g_held[slot] = nullptr;
    HAL_GPIO_WritePin(cs_port_, cs_pin_, GPIO_PIN_SET);
}

DeviceStatus spi::Device::idleClocks(uint16_t length, uint32_t timeout_ms) const {
    SPI_HandleTypeDef* handle = live_handle(bus_);

    if (handle == nullptr) {
        return DeviceStatus::kNotAttached;
    }

    // Idle clocking needs to run while CS isn't being held
    if (g_held[index_of(bus_)] != nullptr) {
        return DeviceStatus::kBusError;
    }

    if (!configure()) {
        return DeviceStatus::kNotAttached;
    }

    uint8_t filler = 0xFF;
    HAL_StatusTypeDef result = HAL_OK;

    // Manually transmit one by one
    for (uint16_t index = 0; index < length && result == HAL_OK; index++) {
        result = HAL_SPI_Transmit(handle, &filler, 1, timeout_ms);
    }

    return completion_status(handle, result);
}

bool spi::Device::configure() const {
    const uint32_t slot = index_of(bus_);
    SPI_HandleTypeDef* handle = live_handle(bus_);

    if (handle == nullptr) {
        return false;
    }

    const uint32_t index = prescaler_index(bus_clock_hz(bus_), clock_hz_);

    if (index >= kPrescalerCount) {
        return false;
    }

    const BusConfig wanted = {polarity_of(mode_), phase_of(mode_), kPrescalers[index], true};
    const BusConfig& live = g_config[slot];

    // Skip if the bus is already configured properly
    if (live.valid && live.polarity == wanted.polarity && live.phase == wanted.phase && live.prescaler == wanted.prescaler) {
        return true;
    }

    // Rewriting through the handle to avoid needing to duplicate cubemx config
    handle->Init.CLKPolarity = wanted.polarity;
    handle->Init.CLKPhase = wanted.phase;
    handle->Init.BaudRatePrescaler = wanted.prescaler;

    // Mark the bus as unconfigured if it fails init
    if (HAL_SPI_Init(handle) != HAL_OK) {
        g_config[slot] = {};
        return false;
    }

    g_config[slot] = wanted;
    return true;
}

DeviceStatus spi::Device::beginFrame() const {
    const uint32_t slot = index_of(bus_);

    if (live_handle(bus_) == nullptr) {
        return DeviceStatus::kNotAttached;
    }

    // Another device has a CS hold
    if (g_held[slot] != nullptr && g_held[slot] != this) {
        return DeviceStatus::kBusError;
    }

    if (!configure()) {
        return DeviceStatus::kNotAttached;
    }

    if (g_held[slot] == nullptr) {
        HAL_GPIO_WritePin(cs_port_, cs_pin_, GPIO_PIN_RESET);
    }

    return DeviceStatus::kOk;
}

void spi::Device::endFrame() const {
    if (g_held[index_of(bus_)] == this) {
        return;
    }

    HAL_GPIO_WritePin(cs_port_, cs_pin_, GPIO_PIN_SET);
}
