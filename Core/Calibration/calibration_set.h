/**
 * @file calibration_set.h
 * @brief The stored calibration records in use
 */
#pragma once

#include <stdint.h>

#include "config_store.h"
#include "sensor_calibration.h"

namespace calibration {

    /// Fill every record from the flash. perBoot() records are marked kStale
    config::Outcome load(Flash& flash);

    /// Store for load()/save(). The ground link hands it to config::bindStore() after load().
    config::Store& store();

    /// Written by a procedure that runs on every power-up
    bool perBoot(config::RecordId id);

    /// Every record that is not perBoot() is filled
    bool complete();

    /// Hand the records to the drivers. The sensor corrections only once complete(), and a perBoot() record only once measured
    void apply();

    /// Write every filled record to the flash. Blocks for up to about 500 ms
    bool save();

    /// Fill one record with figures that change nothing. Does nothing to a perBoot() record. In RAM until save()
    void fillUnity(config::RecordId id);

    /// Drop one record. In RAM until save()
    void forget(config::RecordId id);

    config::Source sourceOf(config::RecordId id);

    uint8_t recordCount();

    /// Record by index, up to recordCount()
    const config::Slot& recordAt(uint8_t index);

    /// Short lower case name. Null if id is not a record
    const char* nameOf(config::RecordId id);

    /// Figures of a record. Null if id is not a record
    const void* figuresOf(config::RecordId id);

    /// Replace a record's figures. bytes must match the record
    void putFigures(config::RecordId id, const void* figures, uint16_t bytes, config::Source source);

    template <typename Record>
    const Record& get() {
        return *static_cast<const Record*>(figuresOf(Record::kId));
    }

    /// In RAM until save()
    template <typename Record>
    void put(const Record& record, config::Source source) {
        putFigures(Record::kId, &record, sizeof(Record), source);
    }

} // namespace calibration
