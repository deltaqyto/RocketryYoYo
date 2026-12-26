/**
 * @file gnd_bridge.cpp
 * @brief Ground board role
 */
#include "gnd_bridge.h"

#include "bootloader.h"
#include "gnd_dispatch_detail.h"
#include "gnd_radio.h"
#include "gnd_transport.h"
#include "radio.h"
#include "radio_link.h"

namespace gnd {

    Bridge::Bridge(Transport& host, RadioTransport& radio, const RadioLink& link, const Radio& device)
        : host_(host),
          radio_(radio),
          link_(link),
          device_(device) {
    }

    void Bridge::update() {
        // Nothing can be sent to an unpaired board
        if (!radio_.isPaired()) {
            up_length_ = 0;
        }

        if (up_length_ > 0 && radio_.push(up_, up_length_)) {
            up_length_ = 0;
        }

        if (down_length_ == 0) {
            const uint16_t received = radio_.receive(down_, sizeof(down_));
            Frame frame = {};

            if (received > 0 && decodeFrame(down_, received, frame)) {
                down_length_ = received;
            }
        }

        if (down_length_ > 0 && host_.push(down_, down_length_)) {
            down_length_ = 0;
        }

        // The host is only read once both directions have room for what it sends
        if (up_length_ == 0 && down_length_ == 0) {
            const uint16_t received = host_.receive(up_, sizeof(up_));

            if (received > 0) {
                fromHost(received);
            }
        }
    }

    void Bridge::fromHost(uint16_t length) {
        Frame frame = {};

        if (!decodeFrame(up_, length, frame)) {
            return;
        }

        const bool request = frame.header.type == MessageType::kRequest;

        if (request && (frame.header.code & kGroundCodeBit) != 0) {
            answer(frame);
        } else if (radio_.isPaired()) {
            up_length_ = length;
        } else if (request || frame.header.type == MessageType::kHello) {
            refuse(frame, RefusalCode::kNoPeer);
        }
    }

    void Bridge::answer(const Frame& frame) {
        const uint8_t ok = static_cast<uint8_t>(ResponseStatus::kOk);

        switch (static_cast<CommandCode>(frame.header.code)) {
            case CommandCode::kGroundStatus: {
                const uint8_t payload[] = {ok, static_cast<uint8_t>(radio_.isPaired() ? 1 : 0), static_cast<uint8_t>(device_.status())};
                reply(frame, payload, sizeof(payload));
                break;
            }
            case CommandCode::kGroundLinkStats: {
                const uint32_t counts[] = {link_.streamed(), link_.delivered(), link_.failed(), link_.received(), device_.lost(), device_.retransmits()};

                uint8_t payload[1 + sizeof(counts)] = {ok};

                for (uint8_t index = 0; index < sizeof(counts) / sizeof(counts[0]); index++) {
                    detail::put32(payload + 1 + index * 4, counts[index]);
                }

                reply(frame, payload, sizeof(payload));
                break;
            }
            case CommandCode::kGroundDfuEnter:
                reply(frame, &ok, sizeof(ok));
                bootloader::requestReboot();
                break;
            default:
                refuse(frame, RefusalCode::kNotSupported);
                break;
        }
    }

    void Bridge::reply(const Frame& frame, const uint8_t* payload, uint16_t length) {
        down_length_ = encodeFrame(down_, sizeof(down_), MessageType::kResponse, frame.header.id, frame.header.code, payload, length);
    }

    void Bridge::refuse(const Frame& frame, RefusalCode refusal) {
        uint8_t payload[3] = {static_cast<uint8_t>(ResponseStatus::kRefused)};
        detail::put16(payload + 1, static_cast<uint16_t>(refusal));

        reply(frame, payload, sizeof(payload));
    }

} // namespace gnd
