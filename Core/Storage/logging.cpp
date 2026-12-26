/**
 * @file logging.cpp
 * @brief Flight log, with its session record
 */
#include "logging.h"

#include "flash.h"
#include "log_head.h"

namespace {

    using flightlog::Logger;
    using flightlog::Packet;

    // Checked erased by attach(), at the cost of a blocking read of every page in it
    constexpr uint32_t kReserveBytes = 64 * 1024;

    // Pages left for the live loggers while backfill runs
    constexpr uint16_t kBackfillFreePages = 4;

    /// The build identity, once per start
    class SessionLogger : public Logger {
    public:
        void begin(Start) override {
            pending_ = true;
        }

        Result emit(Packet& out) override {
            if (!pending_) {
                return Result::kSkipped;
            }

            flightlog::Session session = {};
            session.catalogue_hash = flightlog::kCatalogueHash;
            session.commit = flightlog::kCommit;
            session.dirty = flightlog::kDirty ? 1 : 0;

            out.set(session, clock::ticks64());
            pending_ = false;

            return Result::kEmitted;
        }

    private:
        bool pending_ = false;
    };

    flightlog::Store g_store;
    flightlog::Head g_head(g_store, kBackfillFreePages);

    SessionLogger g_session;

    bool g_registered = false;

} // namespace

bool logging::attach(Flash& flash) {
    if (!g_registered) {
        // Turns go in registration order
        g_head.add(g_session);
        g_registered = true;
    }

    return g_store.attach(flash, kReserveBytes);
}

bool logging::add(flightlog::Logger& logger) {
    if (!g_registered) {
        // Attach the logger first.
        return false;
    }

    return g_head.add(logger);
}

void logging::setEnable(bool enabled) {
    if (enabled) {
        g_head.start();
    } else {
        g_head.stop();
    }
}

bool logging::enabled() {
    return g_head.started();
}

void logging::update(const clock::Tick& tick, uint64_t deadline_ticks) {
    g_head.update(tick, deadline_ticks);
}

const flightlog::Store& logging::store() {
    return g_store;
}

bool logging::redirect(flightlog::PageSink& sink) {
    return g_store.redirect(sink);
}

bool logging::wipe() {
    g_store.wipe();

    if (!g_store.wiping()) {
        return false;
    }

    // The erase takes the session record with it, so send it again
    g_session.begin(Logger::Start::kNewest);

    return true;
}

uint32_t logging::lost() {
    return g_head.missed() + g_store.dropped();
}
