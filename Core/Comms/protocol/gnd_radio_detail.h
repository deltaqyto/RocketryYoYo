/**
 * @file gnd_radio_detail.h
 * @brief Wire constants and helpers for radio transport layer
 */
#pragma once

#include <stdint.h>

#include "clock.h"
#include "gnd_frame.h"

#ifndef GROUND_BOARD
#define GROUND_BOARD 0
#endif

namespace gnd {
    namespace radio_detail {

        /// Address for pairing
        inline constexpr uint8_t kBootstrapAddress[5] = {0xE7, 0xE7, 0xE7, 0xE7, 0xE7};

        inline constexpr uint8_t kKindShift = 6;
        inline constexpr uint8_t kKindMask = 0x03;
        inline constexpr uint8_t kFragmentFlag = 0x20;
        inline constexpr uint8_t kSeqMask = 0x1F;

        /// Frame bytes for whole and fragment datagrams
        inline constexpr uint8_t kWholeDataBytes = 29;
        inline constexpr uint8_t kFragmentDataBytes = 27;

        /// Largest gnd frame is 524 bytes
        inline constexpr uint8_t kMaxParts = 20;

        // Pairing datagram sizes: byte 0 kind/seq, bytes 1-2 id, three uid words, then the HELLO role byte
        inline constexpr uint8_t kHelloAckBytes = 15;
        inline constexpr uint8_t kHelloBytes = 16;

        inline constexpr uint64_t kTicksPerMs = clock::kTicksPerSecond / 1000;

        inline constexpr uint64_t kHelloPeriodTicks = 2ull * clock::kTicksPerSecond;
        inline constexpr uint64_t kHelloJitterTicks = 200ull * kTicksPerMs;
        inline constexpr uint64_t kAckSlotMinTicks = 50ull * kTicksPerMs;
        inline constexpr uint64_t kAckSlotMaxTicks = 250ull * kTicksPerMs;
        inline constexpr uint64_t kAckCollectTicks = 350ull * kTicksPerMs;
        inline constexpr uint64_t kPairWaitTicks = 1500ull * kTicksPerMs;
        inline constexpr uint64_t kGroundBackoffMinTicks = 5ull * clock::kTicksPerSecond;
        inline constexpr uint64_t kGroundBackoffMaxTicks = 15ull * clock::kTicksPerSecond;
        inline constexpr uint64_t kResponseTimeoutTicks = 250ull * kTicksPerMs;
        inline constexpr uint8_t kMaxResends = 2;

        /// Delay before repeating a send that failed, plus jitter so two boards that collided do not collide again
        inline constexpr uint64_t kRetryHoldoffTicks = 10ull * kTicksPerMs;
        inline constexpr uint64_t kRetryJitterTicks = 30ull * kTicksPerMs;

        // TODO: Tune this value
        /// Listening time after a frame that answers nothing, so back to back frames cannot shut the peer out
        inline constexpr uint64_t kListenGapTicks = 10ull * kTicksPerMs;

        /// Longest gap between parts before a part-received frame stops holding off our own transmissions
        inline constexpr uint64_t kReassemblyQuietTicks = 50ull * kTicksPerMs;

        /// A paired board with nothing queued sends an empty heartbeat datagram this often, plus jitter so the two boards do not transmit in lockstep
        inline constexpr uint64_t kHeartbeatPeriodTicks = 1ull * clock::kTicksPerSecond;
        inline constexpr uint64_t kHeartbeatJitterTicks = 100ull * kTicksPerMs;

        /// Nothing heard from or acknowledged by the peer for this long unpairs the board
        inline constexpr uint64_t kLinkLostTicks = 5ull * clock::kTicksPerSecond;

        /// Datagram size with no frame bytes: byte 0 kind/seq, bytes 1-2 id
        inline constexpr uint8_t kHeartbeatBytes = 3;

        /// Read the three UID words of this chip. Lives in its own file so host tests can link a stand-in
        void readBoardUid(uint32_t (&words)[3]);

        /// Lexicographic order over the raw UID words
        inline bool uidLess(const uint32_t (&a)[3], const uint32_t (&b)[3]) {
            for (uint8_t i = 0; i < 3; i++) {
                if (a[i] != b[i]) {
                    return a[i] < b[i];
                }
            }
            return false;
        }

        /// Pair pipe address from both uids. Symmetric, so both boards derive the same one
        inline void deriveAddress(const uint32_t (&a)[3], const uint32_t (&b)[3], uint8_t (&out)[5]) {
            const uint32_t x0 = a[0] ^ b[0];
            const uint32_t x1 = a[1] ^ b[1];
            const uint32_t x2 = a[2] ^ b[2];

            out[0] = static_cast<uint8_t>(x0);
            out[1] = static_cast<uint8_t>(x0 >> 8);
            out[2] = static_cast<uint8_t>(x0 >> 16);
            out[3] = static_cast<uint8_t>(x0 >> 24);
            out[4] = static_cast<uint8_t>(x1 ^ x2);
        }

        // xorshift, so each board pair gets a different but reproducible slot and backoff
        inline uint32_t randomWord(uint32_t seed) {
            uint32_t x = seed | 0x9E3779B9u;
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            return x;
        }

        inline uint16_t read16(const uint8_t* at) {
            return static_cast<uint16_t>(at[0]) | static_cast<uint16_t>(static_cast<uint16_t>(at[1]) << 8);
        }

        inline void write16(uint8_t* at, uint16_t value) {
            at[0] = static_cast<uint8_t>(value);
            at[1] = static_cast<uint8_t>(value >> 8);
        }

        inline uint32_t read32(const uint8_t* at) {
            return static_cast<uint32_t>(at[0]) | (static_cast<uint32_t>(at[1]) << 8) | (static_cast<uint32_t>(at[2]) << 16) | (static_cast<uint32_t>(at[3]) << 24);
        }

        inline void write32(uint8_t* at, uint32_t value) {
            for (uint8_t i = 0; i < 4; i++) {
                at[i] = static_cast<uint8_t>(value >> (i * 8));
            }
        }

    } // namespace radio_detail
} // namespace gnd
