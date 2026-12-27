/**
 * @file gnd_dispatch.cpp
 * @brief Ground link protocol dispatcher
 */
#include "gnd_dispatch.h"
#include "gnd_dispatch_detail.h"

#include <string.h>

#include "bootloader.h"
#include "fsm.h"
#include "gnd_bulk.h"
#include "gnd_frame.h"
#include "gnd_stream.h"
#include "gnd_transport.h"

namespace {

    using CommandCode = gnd::CommandCode;
    using MessageType = gnd::MessageType;
    using RefusalCode = gnd::RefusalCode;
    using ResponseStatus = gnd::ResponseStatus;
    using Transport = gnd::Transport;

    /// Total bytes for a frame
    constexpr uint16_t kFrameBytes = gnd::kHeaderBytes + gnd::kMaxPayloadBytes + gnd::kCrcBytes;

    /// Placeholder code for frames that answer the link (HELLO_ACK)
    constexpr CommandCode kNoCommand = static_cast<CommandCode>(0);

    Transport* g_usb_transport = nullptr;
    Transport* g_radio_transport = nullptr;

    Transport* g_peer = nullptr; ///< Transport holding the link
    Transport* g_reply = nullptr; ///< Where the next frame is sent

    bool g_linked = false; ///< True once a matching HELLO has been answered
    bool g_was_ground = true;

    uint8_t g_rx[kFrameBytes] = {};

    /// One frame waiting for transport room. A full pending slot holds the newest unsent frame
    uint8_t g_pending[kFrameBytes] = {};
    uint16_t g_pending_length = 0;
    Transport* g_pending_to = nullptr;

    /// The last RESPONSE frame, resent unchanged when a REQUEST repeats its id and code
    uint8_t g_last_response[kFrameBytes] = {};
    uint16_t g_last_response_length = 0;
    uint16_t g_last_request_id = 0;
    uint16_t g_last_request_code = 0;
    bool g_have_last_request = false;

    /// Scratch for building response and event payloads, at most one whole payload
    uint8_t g_build[gnd::kMaxPayloadBytes] = {};

    using namespace gnd::detail;

    bool sendFrame(const uint8_t* frame, uint16_t length) {
        if (g_reply == nullptr || length == 0 || length > sizeof(g_pending)) {
            return false;
        }

        memcpy(g_pending, frame, length);
        g_pending_length = length;
        g_pending_to = g_reply;

        if (g_pending_to->push(g_pending, g_pending_length)) {
            g_pending_length = 0;
            return true;
        }

        return false;
    }

    /// True when the command may run in the active ground state
    bool stateAllows(CommandCode code) {
        if (fsm::active() != fsm::StateId::kPyroTest) {
            return true;
        }

        // The pyro test state takes queries and pyro commands only
        switch (code) {
            case CommandCode::kStatusGet:
            case CommandCode::kFsmState:
            case CommandCode::kCalibProgress:
            case CommandCode::kCalibProcedures:
            case CommandCode::kPyroTestMode:
            case CommandCode::kPyroFire:
            case CommandCode::kPyroReset:
                return true;
            default:
                return false;
        }
    }

    void handleDfuEnter(uint16_t id) {
        // A board rebooted over the radio would be left in a bootloader that nothing can reach
        if (g_reply != g_usb_transport) {
            refuse(CommandCode::kDfuEnter, id, RefusalCode::kNotSupported);
            return;
        }

        if (!stateAllows(CommandCode::kDfuEnter)) {
            refuse(CommandCode::kDfuEnter, id, RefusalCode::kStateNotPermitted);
            return;
        }

        respond(ResponseStatus::kOk, RefusalCode::kBadParam, CommandCode::kDfuEnter, id, nullptr, 0);
        bootloader::requestReboot();
    }

    void handleRequest(const gnd::Frame& frame) {
        const uint16_t id = frame.header.id;
        const CommandCode code = static_cast<CommandCode>(frame.header.code);

        // Each side refuses codes outside its own half
        if ((frame.header.code & gnd::kGroundCodeBit) != 0) {
            refuse(code, id, RefusalCode::kNotSupported);
            return;
        }

        if (!fsm::isGroundState(fsm::active())) {
            refuse(code, id, RefusalCode::kStateNotPermitted);
            return;
        }

        // Ahead of the link gate, so a board whose HELLO would be refused can still be reflashed
        if (code == CommandCode::kDfuEnter) {
            handleDfuEnter(id);
            return;
        }

        if (!g_linked || g_reply != g_peer) {
            refuse(code, id, RefusalCode::kNotLinked);
            return;
        }

        // Dedup a repeated request by seq and resend the same response. Ahead of the state gate, as the first attempt may have changed state
        if (g_have_last_request && id == g_last_request_id && frame.header.code == g_last_request_code) {
            sendFrame(g_last_response, g_last_response_length);
            return;
        }

        if (!stateAllows(code)) {
            refuse(code, id, RefusalCode::kStateNotPermitted);
            return;
        }

        switch (code) {
            case CommandCode::kStatusGet:
                handleStatusGet(id);
                break;
            case CommandCode::kCalibProcedures:
                handleCalibProcedures(id);
                break;
            case CommandCode::kCalibStart:
                handleCalibStart(frame, id);
                break;
            case CommandCode::kCalibFinish:
                handleCalibFinish(id);
                break;
            case CommandCode::kCalibAbort:
                handleCalibAbort(id);
                break;
            case CommandCode::kCalibUnity:
                handleCalibUnity(frame, id);
                break;
            case CommandCode::kCalibForget:
                handleCalibForget(frame, id);
                break;
            case CommandCode::kCalibProgress:
                handleCalibProgress(id);
                break;
            case CommandCode::kCalibInput:
                handleCalibInput(frame, id);
                break;
            case CommandCode::kDiagEnter:
                handleDiagEnter(id);
                break;
            case CommandCode::kFsmState:
                handleFsmState(id);
                break;
            case CommandCode::kFsmJump:
                handleFsmJump(frame, id);
                break;
            case CommandCode::kLogRead:
                handleLogRead(frame, id);
                break;
            case CommandCode::kLogWipe:
                handleLogWipe(frame, id);
                break;
            case CommandCode::kConfigGet:
                handleConfigGet(frame, id);
                break;
            case CommandCode::kConfigSet:
                handleConfigSet(frame, id);
                break;
            case CommandCode::kPyroTestMode:
                handlePyroTestMode(frame, id);
                break;
            case CommandCode::kPyroFire:
                handlePyroFire(frame, id);
                break;
            case CommandCode::kPyroReset:
                handlePyroReset(id);
                break;
            case CommandCode::kStreamSubscribe:
                gnd::stream::handleSubscribe(frame, id);
                break;
            case CommandCode::kBulkSessionOpen:
                gnd::bulk::handleOpen(frame, id, g_reply == g_radio_transport);
                break;
            default:
                refuse(code, id, RefusalCode::kNotSupported);
                break;
        }
    }

    void handleHello(const gnd::Frame& frame) {
        // Layout: u32 protocol version, u32 enum-layout id, u8 role
        if (frame.header.length < 9) {
            refuse(kNoCommand, frame.header.id, RefusalCode::kBadParam);
            return;
        }

        // No handshake while the FSM is out of a ground state
        if (!fsm::isGroundState(fsm::active())) {
            refuse(kNoCommand, frame.header.id, RefusalCode::kStateNotPermitted);
            return;
        }

        const uint32_t version = get32(frame.payload);
        const uint32_t layout = get32(frame.payload + 4);

        if (version != gnd::kProtocolVersion || layout != gnd::kEnumLayoutId) {
            refuse(kNoCommand, frame.header.id, RefusalCode::kBadVersion);

            if (g_reply == g_peer) {
                g_linked = false;
                gnd::stream::stop();
            }

            return;
        }

        uint8_t payload[9] = {};
        put32(payload, gnd::kProtocolVersion);
        put32(payload + 4, gnd::kEnumLayoutId);
        payload[8] = static_cast<uint8_t>(gnd::Role::kFlightBoard);

        g_peer = g_reply;
        g_linked = true;

        g_have_last_request = false;
        restartEvents();

        // A new session starts with nothing subscribed and no transfer running
        gnd::stream::stop();
        gnd::bulk::stop();

        send(MessageType::kHelloAck, frame.header.id, static_cast<uint16_t>(kNoCommand), payload, sizeof(payload));
    }

    void handleFrame(uint16_t received) {
        gnd::Frame frame = {};

        if (!gnd::decodeFrame(g_rx, received, frame)) {
            return;
        }

        switch (frame.header.type) {
            case MessageType::kHello:
                handleHello(frame);
                break;
            case MessageType::kRequest:
                handleRequest(frame);
                break;
            default:
                break;
        }
    }

    /// Serve one attached transport
    void pollTransport(Transport* const transport) {
        if (transport == nullptr) {
            return;
        }

        if (g_pending_length > 0 && g_pending_to == transport) {
            return;
        }

        const uint16_t received = transport->receive(g_rx, sizeof(g_rx));

        if (received > 0) {
            g_reply = transport;
            handleFrame(received);
        }
    }

} // namespace

namespace gnd {
    namespace detail {

        bool send(MessageType type, uint16_t id, uint16_t code, const uint8_t* payload, uint16_t length) {
            uint8_t scratch[kFrameBytes];

            const uint16_t encoded = gnd::encodeFrame(scratch, sizeof(scratch), type, id, code, payload, length);
            return sendFrame(scratch, encoded);
        }

        void respond(ResponseStatus status, RefusalCode refusal, CommandCode code, uint16_t id, const uint8_t* detail, uint16_t detail_bytes) {
            uint16_t length = 0;

            g_build[length++] = static_cast<uint8_t>(status);

            if (status == ResponseStatus::kRefused) {
                put16(g_build + length, static_cast<uint16_t>(refusal));
                length += 2;
            }

            if (detail_bytes > sizeof(g_build) - length) {
                detail_bytes = static_cast<uint16_t>(sizeof(g_build) - length);
            }

            if (detail_bytes > 0) {
                memcpy(g_build + length, detail, detail_bytes);
                length += detail_bytes;
            }

            uint8_t scratch[kFrameBytes];
            const uint16_t encoded = gnd::encodeFrame(scratch, sizeof(scratch), MessageType::kResponse, id, static_cast<uint16_t>(code), g_build, length);

            if (encoded == 0) {
                return;
            }

            // Cache the linked peer's responses: a retransmitted request must get this exact frame again
            if (g_linked && g_reply == g_peer) {
                memcpy(g_last_response, scratch, encoded);
                g_last_response_length = encoded;
                g_last_request_id = id;
                g_last_request_code = static_cast<uint16_t>(code);
                g_have_last_request = true;
            }

            sendFrame(scratch, encoded);
        }

        void refuse(CommandCode code, uint16_t id, RefusalCode refusal) {
            respond(ResponseStatus::kRefused, refusal, code, id, nullptr, 0);
        }

    } // namespace detail
} // namespace gnd

namespace gnd {

    void attachUsb(Transport& transport) {
        g_usb_transport = &transport;
    }

    void attachRadio(Transport& transport) {
        g_radio_transport = &transport;
    }

    void update(const clock::Tick& tick) {
        const bool ground = fsm::isGroundState(fsm::active());

        // Retire any frame still waiting for transport room
        if (g_pending_length > 0 && g_pending_to->hasRoom() && g_pending_to->push(g_pending, g_pending_length)) {
            g_pending_length = 0;
        }

        // The link drops when the FSM leaves a ground state
        if (g_was_ground && !ground) {
            // Report the transition that ended the link
            if (g_linked && g_pending_length == 0) {
                g_reply = g_peer;
                detail::emitEvent(tick);
            }

            g_linked = false;
            g_have_last_request = false;
            stream::stop();
            bulk::stop();
            detail::dropDeferred();
            detail::dropLogWipeReport();
        }

        g_was_ground = ground;

        if (fsm::active() == fsm::StateId::kPyroTest) {
            stream::stop();
        }

        bulk::update(tick, g_pending_length == 0);

        if (g_linked && g_pending_length == 0 && g_peer->hasRoom()) {
            g_reply = g_peer;

            detail::flushDeferred();

            if (g_pending_length == 0 && g_peer->hasRoom()) {
                detail::reportLogWipe();
            }

            if (g_pending_length == 0 && g_peer->hasRoom()) {
                detail::emitEvent(tick);
            }

            // Telemetry goes out behind the events, while transport room is left
            if (g_pending_length == 0 && g_peer->hasRoom()) {
                stream::pump();
            }
        }

        pollTransport(g_usb_transport);
        pollTransport(g_radio_transport);
    }

} // namespace gnd
