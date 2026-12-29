/**
 * @file calibration_set.cpp
 * @brief The stored calibration records in use
 */
#include "calibration_set.h"

#include <string.h>

#include "fin_angle.h"
#include "hardware.h"
#include "imu.h"
#include "magnetometer.h"
#include "procedure.h"
#include "servo.h"
#include "voltage_sense.h"

namespace {

    calibration::Accel g_accel;
    calibration::GyroThermal g_gyro_thermal;
    calibration::GyroScale g_gyro_scale;
    calibration::Field g_field;
    calibration::Battery g_battery;
    calibration::ServoMap g_servo_map;
    calibration::ImuAlignment g_imu_alignment;
    calibration::FieldAlignment g_field_alignment;
    calibration::ServoCurrentZero g_servo_current_zero;
    calibration::ServoDefault g_servo_default;
    calibration::Run g_pad_run = {};

    template <typename Record>
    config::Slot slotFor(Record& record) {
        return {Record::kId, Record::kVersion, static_cast<uint16_t>(sizeof(Record)), &record, config::Source::kMissing};
    }

    // A new record needs a member above, a row here and a case in fillUnity()
    config::Slot g_slots[] = {
        slotFor(g_accel),
        slotFor(g_gyro_thermal),
        slotFor(g_gyro_scale),
        slotFor(g_field),
        slotFor(g_battery),
        slotFor(g_servo_map),
        slotFor(g_imu_alignment),
        slotFor(g_field_alignment),
        slotFor(g_servo_current_zero),
        slotFor(g_servo_default),
        slotFor(g_pad_run),
    };

    constexpr uint8_t kSlotCount = sizeof(g_slots) / sizeof(g_slots[0]);

    constexpr uint32_t kImageBytes = sizeof(calibration::Accel) + sizeof(calibration::GyroThermal) + sizeof(calibration::GyroScale) + sizeof(calibration::Field) + sizeof(calibration::Battery) + sizeof(calibration::ServoMap) + sizeof(calibration::ImuAlignment) + sizeof(calibration::FieldAlignment) + sizeof(calibration::ServoCurrentZero) + sizeof(calibration::ServoDefault) + sizeof(calibration::Run) + kSlotCount * sizeof(config::RecordHeader);

    static_assert(kImageBytes <= config::kMaxImageBytes, "The records must fit one copy");

    struct Name {
        config::RecordId id;
        const char* text;
    };

    constexpr Name kNames[] = {
        {config::RecordId::kAccel, "accel"},
        {config::RecordId::kGyroThermal, "gyro_drift"},
        {config::RecordId::kGyroScale, "gyro_scale"},
        {config::RecordId::kField, "field"},
        {config::RecordId::kBattery, "battery"},
        {config::RecordId::kServoMap, "servo"},
        {config::RecordId::kImuAlignment, "imu_align"},
        {config::RecordId::kFieldAlignment, "field_align"},
        {config::RecordId::kServoCurrentZero, "servo_zero"},
        {config::RecordId::kServoDefault, "servo_default"},
        {config::RecordId::kPadRun, "pad"},
    };

    config::Store g_store;

    config::Slot* slotOf(config::RecordId id) {
        for (config::Slot& slot : g_slots) {
            if (slot.id == id) {
                return &slot;
            }
        }

        return nullptr;
    }

    calibration::ServoMap unityServoMap() {
        calibration::ServoMap map;

        for (uint8_t point = 0; point < calibration::ServoMap::kPoints; point++) {
            const float position = static_cast<float>(point) / static_cast<float>(calibration::ServoMap::kPoints - 1);

            map.angle_deg[point] = position * Servo::kPositionAtMinPulse;
            map.midline[point] = position;
            map.half_width[point] = 0.0f;
        }

        return map;
    }

} // namespace

config::Store& calibration::store() {
    return g_store;
}

config::Outcome calibration::load(Flash& flash) {
    const config::Outcome outcome = g_store.load(flash, g_slots, kSlotCount);

    // Kept for reading back, but never put into use
    for (config::Slot& slot : g_slots) {
        if (perBoot(slot.id) && slot.source != config::Source::kMissing) {
            slot.source = config::Source::kStale;
        }
    }

    return outcome;
}

bool calibration::perBoot(config::RecordId id) {
    for (ProcedureId procedure_id : kProcedures) {
        const Procedure* const procedure = procedureFor(procedure_id);

        if (procedure->perBoot() && contains(procedure->writes(), id)) {
            return true;
        }
    }

    return false;
}

bool calibration::complete() {
    for (const config::Slot& slot : g_slots) {
        if (!perBoot(slot.id) && slot.source == config::Source::kMissing) {
            return false;
        }
    }

    return true;
}

void calibration::apply() {
    finangle::setMap(g_servo_map);

    if (complete()) {
        hardware::imu().setCorrection(g_accel, g_gyro_thermal, g_gyro_scale, g_imu_alignment);
        hardware::magnetometer().setCorrection(g_field, g_field_alignment);
        hardware::voltageSense().setCalibration(g_battery.gain, g_battery.offset_v);
    }

    if (sourceOf(config::RecordId::kServoCurrentZero) == config::Source::kMeasured) {
        hardware::servo().setCurrentZero(g_servo_current_zero.zero_a);
    }
}

bool calibration::save() {
    return g_store.save();
}

void calibration::fillUnity(config::RecordId id) {
    switch (id) {
        case config::RecordId::kAccel:
            put(Accel{}, config::Source::kUnity);
            break;
        case config::RecordId::kGyroThermal:
            put(GyroThermal{}, config::Source::kUnity);
            break;
        case config::RecordId::kGyroScale:
            put(GyroScale{}, config::Source::kUnity);
            break;
        case config::RecordId::kField:
            put(Field{}, config::Source::kUnity);
            break;
        case config::RecordId::kBattery: {
            Battery battery;
            battery.gain = VoltageSense::kGain;
            battery.offset_v = VoltageSense::kOffsetV;
            put(battery, config::Source::kUnity);
            break;
        }
        case config::RecordId::kServoMap:
            put(unityServoMap(), config::Source::kUnity);
            break;
        case config::RecordId::kImuAlignment:
            put(ImuAlignment{}, config::Source::kUnity);
            break;
        case config::RecordId::kFieldAlignment:
            put(FieldAlignment{}, config::Source::kUnity);
            break;
        case config::RecordId::kServoDefault: {
            ServoDefault servo_default;
            servo_default.angle_deg = 90.0f;
            put(servo_default, config::Source::kUnity);
            break;
        }
        case config::RecordId::kServoCurrentZero:
        case config::RecordId::kPadRun:
            // Measured on every power-up, so never filled in
            break;
    }
}

void calibration::forget(config::RecordId id) {
    config::Slot* const slot = slotOf(id);

    if (slot != nullptr) {
        slot->source = config::Source::kMissing;
    }
}

config::Source calibration::sourceOf(config::RecordId id) {
    const config::Slot* const slot = slotOf(id);

    return slot != nullptr ? slot->source : config::Source::kMissing;
}

uint8_t calibration::recordCount() {
    return kSlotCount;
}

const config::Slot& calibration::recordAt(uint8_t index) {
    return g_slots[index];
}

const char* calibration::nameOf(config::RecordId id) {
    for (const Name& name : kNames) {
        if (name.id == id) {
            return name.text;
        }
    }

    return nullptr;
}

const void* calibration::figuresOf(config::RecordId id) {
    const config::Slot* const slot = slotOf(id);

    return slot != nullptr ? slot->data : nullptr;
}

void calibration::putFigures(config::RecordId id, const void* figures, uint16_t bytes, config::Source source) {
    config::Slot* const slot = slotOf(id);

    if (slot == nullptr || slot->bytes != bytes) {
        return;
    }

    memcpy(slot->data, figures, bytes);
    slot->source = source;
}
