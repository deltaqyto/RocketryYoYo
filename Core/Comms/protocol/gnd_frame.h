/**
 * @file gnd_frame.h
 * @brief Ground link protocol frame format and command codes
 */
#pragma once

#include <stdint.h>

namespace gnd {

    /// Wire identity constant: bump on any change to the frame format
    inline constexpr uint32_t kProtocolVersion = 1;

    /// First byte of every frame
    inline constexpr uint8_t kMagic = 0x59; ///< ASCII 'Y'

    /// Header size: magic u8, type u8, id u16, code u16, length u16. Little endian for everything.
    inline constexpr uint16_t kHeaderBytes = 8;

    /// Trailing CRC-32, little endian, over header+payload with this field zeroed
    inline constexpr uint16_t kCrcBytes = 4;

    /// Maximum payload size for a frame
    inline constexpr uint16_t kMaxPayloadBytes = 512;

    /// Highest bit indicates a command is for the ground board
    inline constexpr uint16_t kGroundCodeBit = 0x8000;

    enum class MessageType : uint8_t {
        kHello = 0x01,
        kHelloAck = 0x02,
        kRequest = 0x03,
        kResponse = 0x04,
        kEvent = 0x05,
        kTelemetry = 0x06,
        kBulkCtrl = 0x07,
        kBulkData = 0x08,

        kCount,
    };

    /// Board roles used in pairing negotiations
    enum class Role : uint8_t {
        kFlightBoard = 0,
        kGroundBoardAdmin = 1,

        kCount,
    };

    /// Command catalog
    enum class CommandCode : uint16_t {
        // Flight-board commands

        kStatusGet = 0x0001, ///< status.get: no parameters. Response carries a fault bitmask and per-subsystem statuses

        // calibration
        kCalibProcedures = 0x0101, ///< calib.procedures: no parameters. Response lists procedure ids
        kCalibStart = 0x0102, ///< calib.start: u8 procedure id
        kCalibFinish = 0x0103, ///< calib.finish: no parameters
        kCalibAbort = 0x0104, ///< calib.abort: no parameters
        kCalibUnity = 0x0105, ///< calib.unity: u16 record id, or 0 for all records. Answers accepted. Completion arrives as an event
        kCalibForget = 0x0106, ///< calib.forget: u16 record id. Answers accepted. Completion arrives as an event
        kCalibProgress = 0x0107, ///< calib.progress: no parameters. Also pushed as events on state change
        kCalibInput = 0x0108, ///< calib.input: u8 input id, then an f32 value to set it, or nothing to clear it

        // Diagnostic mode entry
        kDiagEnter = 0x0201, ///< diag.enter: no parameters

        // fsm
        kFsmState = 0x0301, ///< fsm.state: no parameters. Response carries the numeric state id
        kFsmJump = 0x0302, ///< fsm.jump: u8 target state id. Ground-reachable targets only

        // log
        kLogRead = 0x0401, ///< log.read: u32 offset, u16 length. Response carries u32 offset, u32 bytes in the log, then the bytes
        kLogWipe = 0x0402, ///< log.wipe: the confirm token bytes. Answers accepted. Completion arrives as an event

        // config - Record identity is (id, version) with a CRC over the payload
        kConfigGet = 0x0501, ///< config.get: u16 record id. Response carries id, version, source, len, crc, bytes
        kConfigSet = 0x0502, ///< config.set: u16 record id, u8 version, u8 source, u16 byte count, then the bytes. Answers accepted. Completion arrives as an event

        // stream
        kStreamSubscribe = 0x0601, ///< stream.subscribe: u32 source bitmask (bit N selects flightlog record type N). Empty mask stops

        // pyro
        kPyroTestMode = 0x0701, ///< pyro.test.mode: u8 mode, 0 = enter test state, 1 = exit
        kPyroFire = 0x0702, ///< pyro.fire: u8 charge id + the confirm token bytes. Only in the pyro test state
        kPyroReset = 0x0703, ///< pyro.reset: no parameters

        // bootloader
        kDfuEnter = 0x0801, ///< dfu.enter: no parameters. Reboots into the system bootloader. USB only, and needs no HELLO

        // -------------------------------

        // Ground-board commands
        kGroundStatus = 0x8001, ///< ground.status: no parameters. Response carries u8 paired, u8 radio DeviceStatus
        kGroundLinkStats = 0x8002, ///< ground.link_stats: no parameters. Response carries u32 streamed, delivered, failed, received, lost, retransmits
        kGroundDfuEnter = 0x8003, ///< ground.dfu_enter: no parameters. Reboots the ground board into the system bootloader

        // Ground station protocol control commands
        kBulkSessionOpen = 0x1000, ///< Rides BULK_CTRL
        kBulkSessionClose = 0x1001,
        kBulkSessionAbort = 0x1002,

        kCount,
    };

    /// Events classes, stored in command code for EVENT frames
    enum class EventCode : uint16_t {
        kFaultChanged = 0x0001, ///< Fault mask changed
        kFsmTransition = 0x0002, ///< FSM transition
        kPyroEvent = 0x0003, ///< Charge fired or reset
        kBulkProgress = 0x0004, ///< Bulk-session progress
        kDeferredComplete = 0x0005, ///< A slow operation finished. Payload: the code of the command that was accepted
        kCalibProgress = 0x0006, ///< Calibration runner snapshot changed. Payload as the calib.progress response detail

        kCount,
    };

    /// Refusal reasons
    enum class RefusalCode : uint16_t {
        kBadVersion = 1, ///< HELLO version or enum-layout id does not match exactly
        kStateNotPermitted = 2, ///< This command is not allowed in the current FSM state
        kBadToken = 3, ///< The confirm token did not match
        kBadParam = 4, ///< Parameter out of range or malformed: unknown id, bad source tag, truncated payload
        kNotSupported = 5, ///< Command is not yet implemented
        kRunnerRefused = 6, ///< The calibration runner refused for unspecified reason
        kBusy = 7, ///< The deferred action slot was occupied
        kAlreadyFired = 8, ///< The pyro charge is latched from an earlier fire (or is mid-fire)
        kNotLinked = 9, ///< This transport has not negotiated a link yet
        kNoPeer = 10, ///< Ground board only: no flight board is paired

        kCount,
    };

    /// Outcome of a request. Must be set as first byte of response payloads
    enum class ResponseStatus : uint8_t {
        kOk = 0, ///< Command succeeded. Command-specific response bytes follow
        kRefused = 1, ///< u16 RefusalCode follows
        kAccepted = 2, ///< Slow operation queued. The completion EVENT decides the outcome
        kError = 3, ///< Internal failure while running the command

        kCount,
    };

    /// Enum-layout id, for a sanity check on the protocol versions
    inline constexpr uint32_t kEnumLayoutId = static_cast<uint32_t>(MessageType::kCount)
        + static_cast<uint32_t>(Role::kCount)
        + static_cast<uint32_t>(CommandCode::kCount)
        + static_cast<uint32_t>(EventCode::kCount)
        + static_cast<uint32_t>(RefusalCode::kCount)
        + static_cast<uint32_t>(ResponseStatus::kCount);

    /// Parsed frame header
    struct Header {
        MessageType type;
        uint16_t id; ///< Sequence number, per direction
        uint16_t code;
        uint16_t length; ///< Payload bytes
    };

    /// A decoded frame. payload points into the received buffer and is valid while it is
    struct Frame {
        Header header;
        const uint8_t* payload;
    };

    /// Write a whole frame into buffer. False if capacity is too small or length > kMaxPayloadBytes. On success returns the total bytes written
    uint16_t encodeFrame(uint8_t* buffer, uint16_t capacity, MessageType type, uint16_t id, uint16_t code, const uint8_t* payload, uint16_t length);

    /// Validate magic, length bound and CRC of a received frame. out is filled on success
    bool decodeFrame(const uint8_t* data, uint16_t length, Frame& out);

} // namespace gnd
