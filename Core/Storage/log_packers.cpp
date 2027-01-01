/**
 * @file log_packers.cpp
 * @brief Log packer definitions
 */
#include "log_packers.h"

static_assert(VoltageSense::kAverageScale == 16, "BatterySample documents the average in 1/16 counts");
static_assert(sensing::kImuIncrementSamples == 4, "ImuIncrement documents sums of 4 samples");

flightlog::ImuSample flightlog::pack(const Imu::Sample& sample) {
    ImuSample packet = {};

    packet.id = sample.id;

    for (uint8_t axis = 0; axis < 3; axis++) {
        packet.accel[axis] = sample.accel[axis];
        packet.gyro[axis] = sample.gyro[axis];
    }

    packet.temperature = sample.temperature;

    return packet;
}

flightlog::ImuIncrement flightlog::pack(const sensing::ImuIncrement& increment) {
    ImuIncrement packet = {};

    packet.id = increment.id;

    for (uint8_t axis = 0; axis < 3; axis++) {
        packet.accel[axis] = increment.accel[axis];
        packet.gyro[axis] = increment.gyro[axis];
    }

    packet.temperature = increment.temperature;

    return packet;
}

flightlog::TimeFit flightlog::pack(const sensing::TimeFit& snapshot) {
    TimeFit packet = {};

    packet.valid = snapshot.valid ? 1 : 0;
    packet.edges = snapshot.edges;
    packet.rate_ppm = snapshot.rate_ppm;
    packet.residual_ns = snapshot.residual_ns;

    return packet;
}

flightlog::MagSample flightlog::pack(const Magnetometer::Sample& sample) {
    MagSample packet = {};

    packet.id = sample.id;

    for (uint8_t axis = 0; axis < 3; axis++) {
        packet.field[axis] = sample.field[axis];
    }

    return packet;
}

flightlog::BaroSample flightlog::pack(const Barometer::Sample& sample) {
    BaroSample packet = {};

    packet.id = sample.id;
    packet.pressure = sample.pressure;
    packet.temperature = sample.temperature;

    return packet;
}

flightlog::GpsSolution flightlog::pack(const Gps::Sample& sample) {
    GpsSolution packet = {};

    packet.epoch_ticks = sample.epoch_ticks;
    packet.id = sample.id;
    packet.itow_ms = sample.itow_ms;
    packet.latitude = sample.latitude;
    packet.longitude = sample.longitude;
    packet.height_msl = sample.height_msl;
    packet.velocity_north = sample.velocity_north;
    packet.velocity_east = sample.velocity_east;
    packet.velocity_down = sample.velocity_down;
    packet.horizontal_accuracy = sample.horizontal_accuracy;
    packet.vertical_accuracy = sample.vertical_accuracy;
    packet.time_accuracy_ns = sample.time_accuracy_ns;
    packet.satellites = sample.satellites;
    packet.fix_type = static_cast<uint8_t>(sample.type);

    return packet;
}

flightlog::PpsEdge flightlog::pack(const Gps::Pps& pps) {
    PpsEdge packet = {};

    packet.id = pps.id;
    packet.itow_ms = pps.itow_ms;
    packet.accuracy_ns = pps.accuracy_ns;

    return packet;
}

flightlog::BatterySample flightlog::pack(const VoltageSense::Sample& sample) {
    BatterySample packet = {};

    packet.id = sample.id;
    packet.voltage_counts = sample.voltage_counts;
    packet.average_voltage_counts = sample.average_voltage_counts;

    return packet;
}

flightlog::ServoSample flightlog::pack(const Servo::Sample& sample) {
    ServoSample packet = {};

    packet.id = sample.id;
    packet.motor_current_counts = sample.motor_current_counts;
    packet.feedback_counts = sample.feedback_counts;

    return packet;
}

flightlog::StateEntry flightlog::pack(const fsm::Entry& entry) {
    StateEntry packet = {};

    packet.state = static_cast<uint8_t>(entry.state);
    packet.previous = static_cast<uint8_t>(entry.previous);
    packet.cause = static_cast<uint8_t>(entry.cause);
    packet.code = entry.code;

    return packet;
}

flightlog::PyroEvent flightlog::pack(const pyro_control::Event& event) {
    PyroEvent packet = {};

    packet.type = static_cast<uint8_t>(event.type);
    packet.charge = static_cast<uint8_t>(event.charge);

    return packet;
}

flightlog::CalibrationRun flightlog::pack(const calibration::Run& run) {
    CalibrationRun packet = {};

    packet.gyro_zero[0] = run.gyro_zero.x;
    packet.gyro_zero[1] = run.gyro_zero.y;
    packet.gyro_zero[2] = run.gyro_zero.z;
    packet.gyro_zero_c = run.gyro_zero_c;
    packet.pad_pressure_pa = run.pad_pressure_pa;
    packet.pad_temperature_c = run.pad_temperature_c;
    packet.temperature_supplied = run.temperature_supplied ? 1 : 0;

    return packet;
}

flightlog::FinCommand flightlog::pack(const rollprogram::Command& command) {
    FinCommand packet = {};

    packet.id = command.id;
    packet.angle_deg = command.angle_deg;

    return packet;
}
