/**
 * @file landed.cpp
 * @brief Landed state
 */
#include "landed.h"

#include "navigation.h"

void fsm::states::Landed::entry(const clock::Tick&) {
    navigation::estimator().setStationary(true);
}
