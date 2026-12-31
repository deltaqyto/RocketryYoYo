/**
 * @file log_packers.h
 * @brief Log packer definitions
 */
#pragma once

#include "barometer.h"
#include "fsm.h"
#include "gps.h"
#include "imu.h"
#include "log_records.h"
#include "magnetometer.h"
#include "pyro_control.h"
#include "roll_program.h"
#include "sensing.h"
#include "sensor_calibration.h"
#include "servo.h"
#include "voltage_sense.h"

namespace flightlog {

    ImuSample pack(const Imu::Sample& sample);

    ImuIncrement pack(const sensing::ImuIncrement& increment);

    TimeFit pack(const sensing::TimeFit& snapshot);

    MagSample pack(const Magnetometer::Sample& sample);

    BaroSample pack(const Barometer::Sample& sample);

    GpsSolution pack(const Gps::Sample& sample);

    PpsEdge pack(const Gps::Pps& pps);

    BatterySample pack(const VoltageSense::Sample& sample);

    ServoSample pack(const Servo::Sample& sample);

    StateEntry pack(const fsm::Entry& entry);

    PyroEvent pack(const pyro_control::Event& event);

    CalibrationRun pack(const calibration::Run& run);

    FinCommand pack(const rollprogram::Command& command);

} // namespace flightlog
