/**
 * @file procedures.cpp
 * @brief Calibration procedures
 */
#include "procedures.h"

#include <string.h>

calibration::Procedure* calibration::procedureFor(ProcedureId id) {
    switch (id) {
        case ProcedureId::kPoses:
            return &procedures::poses();
        case ProcedureId::kSoak:
            return &procedures::soak();
        case ProcedureId::kSpin:
            return &procedures::spin();
        case ProcedureId::kTumble:
            return &procedures::tumble();
        case ProcedureId::kVoltageSteps:
            return &procedures::voltageSteps();
        case ProcedureId::kSweep:
            return &procedures::sweep();
        case ProcedureId::kRoll:
            return &procedures::roll();
        case ProcedureId::kShuntZero:
            return &procedures::shuntZero();
        case ProcedureId::kPad:
            return &procedures::pad();
    }

    return nullptr;
}

bool calibration::procedureIdOf(const char* name, ProcedureId& out) {
    for (ProcedureId id : kProcedures) {
        if (strcmp(procedureFor(id)->name(), name) == 0) {
            out = id;
            return true;
        }
    }

    return false;
}
