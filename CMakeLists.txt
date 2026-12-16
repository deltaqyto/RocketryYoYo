cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Set C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME mx)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM, C, and C++ languages
enable_language(C CXX ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Core/Calibration/calibration_bench.cpp
    Core/Calibration/calibration_runner.cpp
    Core/Calibration/calibration_set.cpp
    Core/Calibration/fits/ellipsoid_fit.cpp
    Core/Calibration/fits/plane_fit.cpp
    Core/Calibration/fits/symmetric_eigen.cpp
    Core/Calibration/procedures/pad.cpp
    Core/Calibration/procedures/poses.cpp
    Core/Calibration/procedures/procedures.cpp
    Core/Calibration/procedures/roll.cpp
    Core/Calibration/procedures/shunt_zero.cpp
    Core/Calibration/procedures/soak.cpp
    Core/Calibration/procedures/spin.cpp
    Core/Calibration/procedures/sweep.cpp
    Core/Calibration/procedures/tumble.cpp
    Core/Calibration/procedures/voltage_steps.cpp
    Core/Comms/radio_link.cpp
    Core/Comms/transfer.cpp
    Core/Comms/transfer_synthetic.cpp
    Core/Drivers/adc.cpp
    Core/Drivers/barometer.cpp
    Core/Drivers/clock.cpp
    Core/Drivers/flash.cpp
    Core/Drivers/gps.cpp
    Core/Drivers/hardware.cpp
    Core/Drivers/i2c.cpp
    Core/Drivers/imu.cpp
    Core/Drivers/led.cpp
    Core/Drivers/magnetometer.cpp
    Core/Drivers/pyro.cpp
    Core/Drivers/radio.cpp
    Core/Drivers/sd_card.cpp
    Core/Drivers/servo.cpp
    Core/Drivers/spi.cpp
    Core/Drivers/timer.cpp
    Core/Drivers/usb.cpp
    Core/Drivers/voltage_sense.cpp
    Core/Estimation/estimator.cpp
    Core/Estimation/navigation.cpp
    Core/FSM/detectors/apogee_detector.cpp
    Core/FSM/detectors/burnout_detector.cpp
    Core/FSM/detectors/landing_detector.cpp
    Core/FSM/detectors/launch_detector.cpp
    Core/FSM/detectors/main_altitude_detector.cpp
    Core/FSM/detectors/step_detector.cpp
    Core/FSM/flight.cpp
    Core/FSM/fsm.cpp
    Core/FSM/states/apogee.cpp
    Core/FSM/states/armed.cpp
    Core/FSM/states/bench.cpp
    Core/FSM/states/boost.cpp
    Core/FSM/states/burnout.cpp
    Core/FSM/states/calibration.cpp
    Core/FSM/states/coast.cpp
    Core/FSM/states/drogue_descent.cpp
    Core/FSM/states/landed.cpp
    Core/FSM/states/main_deployment.cpp
    Core/FSM/states/main_descent.cpp
    Core/Frames/frames.cpp
    Core/Frames/timebase.cpp
    Core/Math/crc32.cpp
    Core/Math/math_utils.cpp
    Core/Modes/device_modes.cpp
    Core/Pyro/pyro_control.cpp
    Core/Sensing/sensing.cpp
    Core/Sensing/sensor_calibration.cpp
    Core/Storage/config_store.cpp
    Core/Storage/log_head.cpp
    Core/Storage/log_offload.cpp
    Core/Storage/log_packers.cpp
    Core/Storage/log_store.cpp
    Core/Storage/logging.cpp
    Core/Storage/sd_disk.cpp
)

# An experiment's source is used to replace app.cpp
set(EXPERIMENT "" CACHE STRING "Experiment to build")

if(EXPERIMENT)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE experiments/${EXPERIMENT})
else()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/app.cpp)
endif()

# Force the state machine into the bench calibration state at boot
option(CALIBRATION_BENCH "Boot into the bench calibration state" OFF)
set(CALIBRATION_BENCH_START "" CACHE STRING "calibration::ProcedureId enumerator to start at boot")

if(CALIBRATION_BENCH)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE CALIBRATION_BENCH)

    if(CALIBRATION_BENCH_START)
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE CALIBRATION_BENCH_START=${CALIBRATION_BENCH_START})
    endif()
endif()

# Build identity for the flight log's Session record
find_package(Git QUIET)

set(BUILD_IDENTITY_CPP ${CMAKE_CURRENT_BINARY_DIR}/generated/build_identity.cpp)

add_custom_target(build_identity
    COMMAND ${CMAKE_COMMAND}
        -D SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
        -D OUTPUT=${BUILD_IDENTITY_CPP}
        -D GIT_EXECUTABLE=${GIT_EXECUTABLE}
        -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/build_identity.cmake
    BYPRODUCTS ${BUILD_IDENTITY_CPP}
    COMMENT "Stamping build identity"
)

add_dependencies(${CMAKE_PROJECT_NAME} build_identity)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${BUILD_IDENTITY_CPP})

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    Core/Calibration
    Core/Calibration/fits
    Core/Comms
    Core/Drivers
    Core/Estimation
    Core/FSM
    Core/Frames
    Core/Math
    Core/Modes
    Core/Pyro
    Core/Sensing
    Core/Site
    Core/Storage
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    $<$<NOT:$<CONFIG:Debug>>:NDEBUG>
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# newlib-nano omits float support in printf/snprintf by default
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -u _printf_float)

add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND arm-none-eabi-objcopy -O binary
    $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
    ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin
)
