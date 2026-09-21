/**
 * @file i2c.cpp
 * @brief I2C bringup and transfers
 */
#include "i2c.h"

#include "clock.h"
#include "pinmap.h"

extern "C" I2C_HandleTypeDef hi2c1;
extern "C" I2C_HandleTypeDef hi2c2;
extern "C" I2C_HandleTypeDef hi2c3;

namespace {

    constexpr uint32_t kBusCount = 3;

    /// Errors that imply the entire bus is faulty
    constexpr uint32_t kFaults = HAL_I2C_ERROR_BERR | HAL_I2C_ERROR_ARLO | HAL_I2C_ERROR_OVR | HAL_I2C_ERROR_TIMEOUT;  // NACK is not present because it could be a device problem

    /// Max delay time for the bus to clear
    constexpr uint32_t kBusyWaitUs = 200;

    /// Period for 1/2 bit @ 100 kHz
    constexpr uint32_t kRecoveryHalfBitUs = 5;

    /// Sufficient clock cycles to clear a stuck device
    constexpr uint32_t kRecoveryClocks = 9;

    I2C_HandleTypeDef* const kHandles[kBusCount] = {&hi2c1, &hi2c2, &hi2c3};

    bool g_up[kBusCount] = {};

    uint32_t g_transfers[kBusCount] = {};

    uint32_t index_of(i2c::Bus bus) {
        return (uint32_t)bus;
    }

    bool lines_free(I2C_HandleTypeDef* handle) {
        // If BUSY is set and no master transmission is being sent, a device is jamming the bus
        if (HAL_I2C_GetState(handle) == HAL_I2C_STATE_READY && __HAL_I2C_GET_FLAG(handle, I2C_FLAG_BUSY) != RESET) {
            return false;
        }

        return (HAL_I2C_GetError(handle) & kFaults) == 0U;
    }

    bool wait_not_busy(I2C_HandleTypeDef* handle) {
        if (__HAL_I2C_GET_FLAG(handle, I2C_FLAG_BUSY) == RESET) {
            return true;
        }

        if (!clock::ready()) {
            return false;
        }

        const uint32_t start = clock::ticks();

        while ((clock::ticks() - start) < kBusyWaitUs * clock::kTicksPerUs) {
            if (__HAL_I2C_GET_FLAG(handle, I2C_FLAG_BUSY) == RESET) {
                return true;
            }
        }

        return false;
    }

    /// Determine if device failed to ACK and narrow error to no-response
    DeviceStatus transfer_error(I2C_HandleTypeDef* handle) {
        return (HAL_I2C_GetError(handle) & HAL_I2C_ERROR_AF) ? DeviceStatus::kNoResponse : DeviceStatus::kBusError;
    }

    void take_lines(const pinmap::I2cPins& pins) {
        // ODR still reads 0 from reset, since alternate function mode bypasses it and HAL_GPIO_DeInit leaves it alone.
        // Drive the lines high before the mode change, otherwise both come up as outputs clamping the bus to ground
        HAL_GPIO_WritePin(pins.scl_port, pins.scl_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(pins.sda_port, pins.sda_pin, GPIO_PIN_SET);

        GPIO_InitTypeDef init = {0};
        init.Mode = GPIO_MODE_OUTPUT_OD;
        init.Pull = GPIO_PULLUP;
        init.Speed = GPIO_SPEED_FREQ_LOW;

        init.Pin = pins.scl_pin;
        HAL_GPIO_Init(pins.scl_port, &init);

        init.Pin = pins.sda_pin;
        HAL_GPIO_Init(pins.sda_port, &init);
    }

} // namespace

bool i2c::init() {
    bool ok = true;

    for (uint32_t slot = 0; slot < kBusCount; slot++) {
        ok = initBus((Bus)slot) && ok;
    }

    return ok;
}

bool i2c::initBus(Bus bus) {
    const uint32_t slot = index_of(bus);

    if (slot >= kBusCount) {
        return false;
    }

    I2C_HandleTypeDef* handle = kHandles[slot];

    g_up[slot] = false;

    if (handle->Instance == nullptr) {
        return false;
    }

    // Re init the i2c hardware
    if (HAL_I2C_DeInit(handle) != HAL_OK) {
        return false;
    }

    if (HAL_I2C_Init(handle) != HAL_OK) {
        return false;
    }

    // Make sure nothing is stuck
    g_up[slot] = lines_free(handle);

    return g_up[slot];
}

I2C_HandleTypeDef* i2c::handle(Bus bus) {
    const uint32_t slot = index_of(bus);

    if (slot >= kBusCount || !g_up[slot]) {
        return nullptr;
    }

    return kHandles[slot];
}

bool i2c::ready(Bus bus) {
    I2C_HandleTypeDef* h = handle(bus);

    if (h == nullptr) {
        return false;
    }

    return lines_free(h);
}

DeviceStatus i2c::transmit(Bus bus, uint8_t address, const uint8_t* data, uint16_t length, uint32_t timeout_ms) {
    I2C_HandleTypeDef* h = handle(bus);

    if (h == nullptr) {
        return DeviceStatus::kNotAttached;
    }

    if (!wait_not_busy(h)) {
        return DeviceStatus::kBusError;
    }

    g_transfers[index_of(bus)]++;

    // The HAL writes nothing through its buffer pointer on a transmit
    if (HAL_I2C_Master_Transmit(h, (uint16_t)(address << 1), const_cast<uint8_t*>(data), length, timeout_ms) != HAL_OK) {
        return transfer_error(h);
    }

    return DeviceStatus::kOk;
}

DeviceStatus i2c::receive(Bus bus, uint8_t address, uint8_t* data, uint16_t length, uint32_t timeout_ms) {
    I2C_HandleTypeDef* h = handle(bus);

    if (h == nullptr) {
        return DeviceStatus::kNotAttached;
    }

    if (!wait_not_busy(h)) {
        return DeviceStatus::kBusError;
    }

    g_transfers[index_of(bus)]++;

    if (HAL_I2C_Master_Receive(h, (uint16_t)(address << 1), data, length, timeout_ms) != HAL_OK) {
        return transfer_error(h);
    }

    return DeviceStatus::kOk;
}

DeviceStatus i2c::readRegister(Bus bus, uint8_t address, uint8_t reg, uint8_t* data, uint16_t length, uint32_t timeout_ms) {
    I2C_HandleTypeDef* h = handle(bus);

    if (h == nullptr) {
        return DeviceStatus::kNotAttached;
    }

    if (!wait_not_busy(h)) {
        return DeviceStatus::kBusError;
    }

    g_transfers[index_of(bus)]++;

    if (HAL_I2C_Mem_Read(h, (uint16_t)(address << 1), reg, I2C_MEMADD_SIZE_8BIT, data, length, timeout_ms) != HAL_OK) {
        return transfer_error(h);
    }

    return DeviceStatus::kOk;
}

bool i2c::recover(Bus bus) {
    const uint32_t slot = index_of(bus);

    if (slot >= kBusCount || !clock::ready()) {
        return false;
    }

    if (kHandles[slot]->Instance == nullptr) {
        return false;
    }

    const pinmap::I2cPins& pins = pinmap::kI2cPins[slot];

    // The peripheral has to be turned off before manual control
    g_up[slot] = false;
    HAL_I2C_DeInit(kHandles[slot]);

    take_lines(pins);

    // Clock the bus until the device lets go
    for (uint32_t pulse = 0; pulse < kRecoveryClocks && HAL_GPIO_ReadPin(pins.sda_port, pins.sda_pin) == GPIO_PIN_RESET; pulse++) {
        HAL_GPIO_WritePin(pins.scl_port, pins.scl_pin, GPIO_PIN_RESET);
        clock::delayUs(kRecoveryHalfBitUs);
        HAL_GPIO_WritePin(pins.scl_port, pins.scl_pin, GPIO_PIN_SET);
        clock::delayUs(kRecoveryHalfBitUs);
    }

    // Check SDA to make sure it has been released
    HAL_GPIO_WritePin(pins.sda_port, pins.sda_pin, GPIO_PIN_RESET);
    clock::delayUs(kRecoveryHalfBitUs);
    HAL_GPIO_WritePin(pins.scl_port, pins.scl_pin, GPIO_PIN_SET);
    clock::delayUs(kRecoveryHalfBitUs);
    HAL_GPIO_WritePin(pins.sda_port, pins.sda_pin, GPIO_PIN_SET);
    clock::delayUs(kRecoveryHalfBitUs);

    if (HAL_GPIO_ReadPin(pins.sda_port, pins.sda_pin) == GPIO_PIN_RESET) {
        return false;
    }

    return initBus(bus);
}

uint32_t i2c::transfers(Bus bus) {
    const uint32_t slot = index_of(bus);

    if (slot >= kBusCount) {
        return 0;
    }

    return g_transfers[slot];
}
