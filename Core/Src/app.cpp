/**
 * @file app.cpp
 * @brief Application entry points
 */
#include "app.h"

#include "hardware.h"

void app_setup(void) {
    hardware::startDevices();
}

void app_loop(void) {
    hardware::updateIndicator();
}
