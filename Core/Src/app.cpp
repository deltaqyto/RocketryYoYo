/**
 * @file app.cpp
 * @brief Application entry points
 */
#include "app.h"

#include "barometer.h"
#include "bootloader.h"
#include "calibration_logger.h"
#include "calibration_runner.h"
#include "calibration_set.h"
#include "clock.h"
#include "config_access.h"
#include "device_modes.h"
#include "feed_logger.h"
#include "fin_control.h"
#include "flight.h"
#include "fsm.h"
#include "gnd_bridge.h"
#include "gnd_bulk.h"
#include "gnd_dispatch.h"
#include "gnd_radio.h"
#include "gnd_usb.h"
#include "gps.h"
#include "hardware.h"
#include "led.h"
#include "log_offload.h"
#include "logging.h"
#include "magnetometer.h"
#include "navigation.h"
#include "pyro.h"
#include "pyro_control.h"
#include "radio_link.h"
#include "roll_program.h"
#include "sensing.h"
#include "servo.h"
#include "state_feed_logger.h"
#include "status_logger.h"
#include "usb.h"
#include "voltage_sense.h"

namespace {

    // Marks in the .bin which board the image was built for
#if GROUND_BOARD
    const char kImageRole[] = "YOYO_IMAGE_ROLE=ground";
#else
    const char kImageRole[] = "YOYO_IMAGE_ROLE=flight";
#endif

    // Volatile read stops the linker discarding the string
    void keepImageRole() {
        (void)*static_cast<const volatile char*>(kImageRole);
    }

    // Static locals so construction is deferred until the radio has been started
    RadioLink& groundRadioLink() {
        static RadioLink link{hardware::radio()};
        return link;
    }

    gnd::RadioTransport& groundRadioTransport() {
        static gnd::RadioTransport transport{groundRadioLink(), hardware::radio()};
        return transport;
    }

    gnd::UsbTransport& groundUsbTransport() {
        static gnd::UsbTransport transport;
        return transport;
    }

} // namespace

#if GROUND_BOARD

// The ground board only bridges the host to the flight board, so most of the hardware can be turned off

namespace {

    gnd::Bridge& groundBridge() {
        static gnd::Bridge bridge{groundUsbTransport(), groundRadioTransport(), groundRadioLink(), hardware::radio()};
        return bridge;
    }

} // namespace

void app_setup(void) {
    keepImageRole();
    hardware::startDevices();

    // A ground board never fires anything
    hardware::pyro().detach();

    usb::attach(nullptr);
}

void app_loop(void) {
    const clock::Tick tick = clock::nextTick();

    hardware::update(tick);
    groundRadioLink().update(tick);
    groundRadioTransport().update(tick);
    groundBridge().update(tick);
    bootloader::update();
}

#else

namespace {

    // Logging takes whatever is left of each pass up to this. TODO: Tune
    constexpr uint32_t kPassUs = 1000;

    // Device faults keep the LED for their red blink code
    constexpr rgbled::Program kUncalibratedBlink{200, 300, 1000, 3, 0};

    // Drivers whose status goes in the log
    const hardware::Subsystem kLoggedDevices[] = {
        hardware::Subsystem::kImu,
        hardware::Subsystem::kMag,
        hardware::Subsystem::kBarometer,
        hardware::Subsystem::kGps,
        hardware::Subsystem::kVoltageSense,
        hardware::Subsystem::kFlash,
        hardware::Subsystem::kSdCard,
        hardware::Subsystem::kServo,
        hardware::Subsystem::kPyro,
        hardware::Subsystem::kRadio,
    };

    /// The radio is off from takeoff until landing
    bool inFlight() {
        const fsm::StateId active = fsm::active();

        return active >= fsm::StateId::kBoost && active <= fsm::StateId::kMainDescent;
    }

    /// Attach the log and the card it is offloaded to, and register the loggers. False if either cannot take a flight or a logger was refused
    bool startServices() {
        bool ok = logging::attach(hardware::flash());

        // A card that will not mount is as unusable as one that never answered
        if (!log_offload::attach()) {
            hardware::reportFault(hardware::Subsystem::kSdCard);
            ok = false;
        }

        static flightlog::FeedLogger<sensing::ImuIncrementFeed> imu_log(sensing::imuIncrements());
        static flightlog::FeedLogger<sensing::TimeFitFeed> time_fit_log(sensing::timeFit());
        static flightlog::FeedLogger<Magnetometer::SampleFeed> magnetometer_log(hardware::magnetometer().samples());
        static flightlog::FeedLogger<Barometer::SampleFeed> barometer_log(hardware::barometer().samples());
        static flightlog::FeedLogger<Gps::SampleFeed> gps_log(hardware::gps().samples());
        static flightlog::FeedLogger<Gps::PpsFeed> pps_log(hardware::gps().ppsEdges());
        static flightlog::FeedLogger<VoltageSense::SampleFeed> battery_log(hardware::voltageSense().samples());
        static flightlog::FeedLogger<Servo::SampleFeed> servo_log(fincontrol::samples());
        static flightlog::FeedLogger<rollprogram::CommandFeed> roll_log(rollprogram::commands());

        static flightlog::StatusLogger status_log(kLoggedDevices);
        static flightlog::StateFeedLogger<fsm::EntryFeed> fsm_log(fsm::entries());
        static flightlog::FeedLogger<pyro_control::EventFeed> pyro_log(pyro_control::events());
        static flightlog::CalibrationLogger calibration_log;
        static flightlog::StateFeedLogger<fsm::flight::PadRunFeed> calibration_run_log(fsm::flight::padRuns());

        flightlog::Logger* const loggers[] = {&status_log, &fsm_log, &pyro_log, &calibration_log, &calibration_run_log, &imu_log, &time_fit_log, &magnetometer_log, &barometer_log, &gps_log, &pps_log, &battery_log, &servo_log, &roll_log};

        for (flightlog::Logger* logger : loggers) {
            if (!logging::add(*logger)) {
                ok = false;
            }
        }

        return ok && logging::store().hasRoom();
    }

} // namespace

void app_setup(void) {
    keepImageRole();
    hardware::startDevices();

    calibration::load(hardware::flash());

    // Record level protocol access reads through the live store. Its storage outlives the binding, so it is never unbound
    config::bindStore(calibration::store());
    calibration::apply();

    const bool services_started = startServices();

    if (!calibration::complete() && hardware::faults() == 0) {
        rgbled::play(rgbled::Colour::magenta, kUncalibratedBlink);
    }

    // Calibration leaves for Error by itself while a record is missing
    fsm::start(fsm::flight::requiredStarted() && services_started ? fsm::StateId::kPadCalibration : fsm::StateId::kError);

    calibration::runner::begin();

    // Attach USB at boot so any ground state is reachable over the protocol
    usb::attach(nullptr);

    // USB is always served, and the radio too when it came up
    gnd::attachUsb(groundUsbTransport());

    if (hardware::status(hardware::Subsystem::kRadio) == DeviceStatus::kOk) {
        gnd::attachRadio(groundRadioTransport());
        gnd::bulk::attach(groundRadioTransport(), groundRadioLink());
    }
}

void app_loop(void) {
    const clock::Tick tick = clock::nextTick();

    hardware::update(tick);
    groundRadioLink().update(tick);

    if (inFlight()) {
        groundRadioTransport().suspend();
    } else {
        groundRadioTransport().update(tick);
    }

    calibration::runner::update(tick);
    sensing::update(tick);
    fincontrol::update(tick);
    navigation::update(tick);
    rollprogram::update(tick);
    fsm::update(tick);

    gnd::update(tick);
    bootloader::update();

    device_modes::update(tick);
    log_offload::update(tick);
    logging::update(tick, tick.now_ticks + kPassUs * clock::kTicksPerUs);
}

#endif // GROUND_BOARD
