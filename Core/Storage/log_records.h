/**
 * @file log_records.h
 * @brief Packet types used in the flight log
 */
#pragma once

#include <stdint.h>

/*
 * Packet definitions written 1:1 into the log.
 * In flight, packets reach the log only through flightlog::Head.
 */

namespace flightlog {

    /// Packet type. 0x00 and 0xFF are never used
    enum class Record : uint8_t {
        kSession = 1,
        kDeviceChange = 2,
        kImuSample = 3,
        kMagSample = 4,
        kBaroSample = 5,
        kGpsSolution = 6,
        kPpsEdge = 7,
        kBatterySample = 8,
        kServoSample = 9,
        kImuIncrement = 10,
        kStateEntry = 11,
        kPyroEvent = 12,
        kCalibrationChunk = 13,
        kCalibrationRun = 14,
        kTimeFit = 15,
        kFinCommand = 16,
    };


    extern const uint32_t kCatalogueHash; ///< Leading 32 bits of the SHA-256 of this file's text, line endings as LF
    extern const uint32_t kCommit; ///< Leading 32 bits of the git commit hash
    extern const bool kDirty; ///< Was built from a tree with uncommitted changes or untracked files, or without git

// Packed, so each record is exactly as written
#pragma pack(push, 1)

    /// Build identity, generated at build time - used to identify the format of a log, since there is no index or schema stored
    struct Session {
        static constexpr Record kType = Record::kSession;

        uint32_t catalogue_hash;
        uint32_t commit;
        uint8_t dirty;
    };

    /// A driver's status changed
    struct DeviceChange {
        static constexpr Record kType = Record::kDeviceChange;

        uint8_t subsystem; ///< hardware::Subsystem code
        uint8_t status; ///< DeviceStatus
    };

    /// ICM-45686 counts
    struct ImuSample {
        static constexpr Record kType = Record::kImuSample;

        uint32_t id; ///< Driver sample id
        int16_t accel[3];
        int16_t gyro[3];
        int16_t temperature;
    };

    /// MMC5983MA counts
    struct MagSample {
        static constexpr Record kType = Record::kMagSample;

        uint32_t id; ///< Driver sample id
        int16_t field[3];
    };

    /// MS5611 compensated sample
    struct BaroSample {
        static constexpr Record kType = Record::kBaroSample;

        uint32_t id; ///< Driver sample id
        int32_t pressure; ///< Pa
        int32_t temperature; ///< 1/100 degrees Celsius
    };

    /// SAM-M8Q solution. Record time is when the message finished arriving
    struct GpsSolution {
        static constexpr Record kType = Record::kGpsSolution;

        uint64_t epoch_ticks; ///< Gps::Sample::epoch_ticks
        uint32_t id; ///< Driver sample id
        uint32_t itow_ms;
        int32_t latitude; ///< 1e-7 degrees
        int32_t longitude; ///< 1e-7 degrees
        int32_t height_msl; ///< mm
        int32_t velocity_north; ///< mm/s
        int32_t velocity_east; ///< mm/s
        int32_t velocity_down; ///< mm/s
        uint32_t horizontal_accuracy; ///< mm
        uint32_t vertical_accuracy; ///< mm
        uint32_t time_accuracy_ns;
        uint8_t satellites;
        uint8_t fix_type; ///< Gps::FixType
    };

    /// Named PPS edge. Record time is the rising edge
    struct PpsEdge {
        static constexpr Record kType = Record::kPpsEdge;

        uint32_t id; ///< Count of edges
        uint32_t itow_ms; ///< Whole second the edge opened on
        uint32_t accuracy_ns;
    };

    /// Battery divider counts
    struct BatterySample {
        static constexpr Record kType = Record::kBatterySample;

        uint32_t id; ///< Driver sample id
        uint16_t voltage_counts;
        uint16_t average_voltage_counts; ///< Window mean in 1/16 counts
    };

    /// Servo current and feedback counts
    struct ServoSample {
        static constexpr Record kType = Record::kServoSample;

        uint32_t id; ///< Driver sample id
        uint16_t motor_current_counts;
        uint16_t feedback_counts;
    };

    /// 4 consecutive ICM-45686 samples summed, in counts. Record time is of the newest sample
    struct ImuIncrement {
        static constexpr Record kType = Record::kImuIncrement;

        uint32_t id; ///< Driver sample id of the newest sample
        int32_t accel[3];
        int32_t gyro[3];
        int32_t temperature;
    };

    /// FSM entered a state
    struct StateEntry {
        static constexpr Record kType = Record::kStateEntry;

        uint8_t state; ///< fsm::StateId
        uint8_t previous; ///< fsm::Entry::previous
        uint8_t cause; ///< fsm::Entry::Cause
        uint8_t code; ///< fsm::Entry::code
    };

    /// Charge firing or reset event
    struct PyroEvent {
        static constexpr Record kType = Record::kPyroEvent;

        uint8_t type; ///< pyro_control::Event::Type
        uint8_t charge; ///< pyro_control::Event::charge
    };

    /// Part of one stored calibration record, as it was applied
    struct CalibrationChunk {
        static constexpr Record kType = Record::kCalibrationChunk;

        static constexpr uint8_t kFigureBytes = 48;

        uint16_t record; ///< config::RecordId
        uint8_t version; ///< Layout of the record
        uint8_t source; ///< config::Source
        uint16_t offset; ///< Of figures[0] within the record
        uint16_t record_bytes;
        uint8_t figures[kFigureBytes]; ///< Zero past the end of the record
    };

    /// Pad conditions as they were applied. Record time is when they were taken
    struct CalibrationRun {
        static constexpr Record kType = Record::kCalibrationRun;

        float gyro_zero[3]; ///< rad/s in IMU axes
        float gyro_zero_c;
        float pad_pressure_pa;
        float pad_temperature_c;
        uint8_t temperature_supplied; ///< 1 if pad_temperature_c was supplied from outside, 0 if read from the barometer
    };

    /// GPS tick fit over the PPS edges. Record time is the newest edge
    struct TimeFit {
        static constexpr Record kType = Record::kTimeFit;

        uint8_t valid; ///< 1 if the fit has enough edges
        uint8_t edges; ///< Edges held in the window
        float rate_ppm; ///< Local tick vs GPS time, positive when the local tick runs fast
        float residual_ns; ///< RMS of the edges about the line
    };

    /// Fin angle commanded by the roll program
    struct FinCommand {
        static constexpr Record kType = Record::kFinCommand;

        uint32_t id; ///< Command id
        float angle_deg;
    };

#pragma pack(pop)

    /// Bytes a packet of that type occupies. 0 if not registered
    constexpr uint16_t payloadBytes(Record type) {
        switch (type) {
            case Record::kSession:
                return sizeof(Session);
            case Record::kDeviceChange:
                return sizeof(DeviceChange);
            case Record::kImuSample:
                return sizeof(ImuSample);
            case Record::kMagSample:
                return sizeof(MagSample);
            case Record::kBaroSample:
                return sizeof(BaroSample);
            case Record::kGpsSolution:
                return sizeof(GpsSolution);
            case Record::kPpsEdge:
                return sizeof(PpsEdge);
            case Record::kBatterySample:
                return sizeof(BatterySample);
            case Record::kServoSample:
                return sizeof(ServoSample);
            case Record::kImuIncrement:
                return sizeof(ImuIncrement);
            case Record::kStateEntry:
                return sizeof(StateEntry);
            case Record::kPyroEvent:
                return sizeof(PyroEvent);
            case Record::kCalibrationChunk:
                return sizeof(CalibrationChunk);
            case Record::kCalibrationRun:
                return sizeof(CalibrationRun);
            case Record::kTimeFit:
                return sizeof(TimeFit);
            case Record::kFinCommand:
                return sizeof(FinCommand);
        }

        return 0;
    }

} // namespace flightlog
