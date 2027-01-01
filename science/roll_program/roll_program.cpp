/**
 * @file roll_program.cpp
 * @brief Roll program interface and runner
 */
#include "roll_program.h"

#include "fin_control.h"
#include "navigation.h"

namespace {

    rollprogram::CommandFeed g_commands;

    // Null while no program is running, so update() stays inert
    const rollprogram::Program* g_program = nullptr;

    uint64_t g_start_ticks = 0;
    float g_last_angle_deg = 0.0f;
    uint32_t g_command_id = 0;
    bool g_have_last = false;

} // namespace

void rollprogram::start(const clock::Tick& tick, const Program& program) {
    if (g_program != nullptr) {
        return;
    }

    const estimation::Mode mode = navigation::estimator().mode();

    // Programs read live state from their first evaluation, so activation is refused until a solution exists
    if (mode == estimation::Mode::kUninitialised || mode == estimation::Mode::kAligning || mode == estimation::Mode::kFailed) {
        return;
    }

    g_program = &program;
    g_start_ticks = tick.now_ticks;
    g_have_last = false;
}

void rollprogram::stop(const clock::Tick& tick) {
    g_program = nullptr;

    // Skip a redundant stop so neither the servo command nor the feed is re-pushed
    if (fincontrol::finCommandDeg() == fincontrol::kNeutralFinDeg) {
        return;
    }

    fincontrol::setFinNeutral();
    g_commands.push({tick.now_ticks, g_command_id++, fincontrol::kNeutralFinDeg});
}

void rollprogram::update(const clock::Tick& tick) {
    if (g_program == nullptr) {
        return;
    }

    // On a lost solution the state freezes, so fall back to neutral rather than flying on stale state
    if (navigation::estimator().mode() == estimation::Mode::kFailed) {
        stop(tick);
        return;
    }

    // TODO: Choose the evaluation rate for the roll program

    const Input input{tick.now_ticks, tick.now_ticks - g_start_ticks, fincontrol::kNeutralFinDeg, navigation::estimator()};

    const float angle_deg = g_program->angleDeg(input);

    fincontrol::setFinDeg(angle_deg);

    // Log on change so a held angle does not fill the feed
    if (!g_have_last || angle_deg != g_last_angle_deg) {
        g_have_last = true;
        g_last_angle_deg = angle_deg;

        g_commands.push({tick.now_ticks, g_command_id++, angle_deg});
    }
}

const rollprogram::CommandFeed& rollprogram::commands() {
    return g_commands;
}