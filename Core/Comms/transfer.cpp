/**
 * @file transfer.cpp
 * @brief Bulk transfer over the radio link
 */
#include "transfer.h"

#include <string.h>

#include "crc32.h"
#include "radio.h"
#include "radio_link.h"

/*
 * The receiver owns every timer and retry. The sender listens unless it is answering, so any exchange that goes missing is recovered by the receiver timing out and asking again, and every request is safe to answer twice.
 * A block goes out as up to 137 unacknowledged chunks behind one acknowledged BLOCK_END, which carries the CRC. The receiver asks again for exactly the chunks it is missing, so a lossy link costs the lost chunks rather than the block.
 * Byte 0 of every packet is the type in the high nibble and the low 4 bits of the block index in the low nibble, so a straggler from another block is dropped on sight.
 * The radio drops a packet whose PID and CRC both match the one before it, so every packet carries something that moves: a chunk index, or a sequence number on the receiver's packets that their answers echo.
 *
 * HELLO      [0] header, [1] seq, [2] source
 * INFO       [0] header, [1] seq echo, [2] version, [3] source count, [4] source, [5..12] size in bytes
 * REQUEST    [0] header, [1] seq, [2] source, [3..6] block, [7..24] bitmap of wanted chunks
 * CHUNK      [0] header, [1] chunk index, [2..31] data
 * BLOCK_END  [0] header, [1] seq echo, [2..5] block, [6..9] CRC of the block, [10] flags
 *
 * Multi-byte fields are little endian.
 */

namespace {

    constexpr uint8_t kTypeHello = 1;
    constexpr uint8_t kTypeInfo = 2;
    constexpr uint8_t kTypeRequest = 3;
    constexpr uint8_t kTypeChunk = 4;
    constexpr uint8_t kTypeEnd = 5;

    constexpr uint8_t kHelloLength = 3;
    constexpr uint8_t kInfoLength = 13;
    constexpr uint8_t kRequestLength = 7 + transfer::kBitmapBytes;
    constexpr uint8_t kChunkHeader = 2;
    constexpr uint8_t kEndLength = 11;

    /// Every byte of the block is 0xFF, so no chunks were sent
    constexpr uint8_t kFlagBlank = 0x01;

    /// The source could not be read, or the block is not in it
    constexpr uint8_t kFlagUnreadable = 0x02;

    constexpr uint8_t kErased = 0xFF;

    static_assert(kRequestLength <= Radio::kMaxPayload, "REQUEST must fit one packet");
    static_assert(kChunkHeader + transfer::kChunkBytes <= Radio::kMaxPayload, "CHUNK must fit one packet");
    static_assert(transfer::kChunksPerBlock <= 255, "chunk index must fit one byte");

    uint8_t header(uint8_t type, uint32_t block) {
        return static_cast<uint8_t>((type << 4) | (block & 0x0F));
    }

    uint8_t typeOf(const uint8_t* packet) {
        return static_cast<uint8_t>(packet[0] >> 4);
    }

    bool tagMatches(const uint8_t* packet, uint32_t block) {
        return (packet[0] & 0x0F) == (block & 0x0F);
    }

    void put32(uint8_t* out, uint32_t value) {
        for (uint8_t index = 0; index < 4; index++) {
            out[index] = static_cast<uint8_t>(value >> (8 * index));
        }
    }

    uint32_t get32(const uint8_t* in) {
        uint32_t value = 0;

        for (uint8_t index = 0; index < 4; index++) {
            value |= static_cast<uint32_t>(in[index]) << (8 * index);
        }

        return value;
    }

    void put64(uint8_t* out, uint64_t value) {
        for (uint8_t index = 0; index < 8; index++) {
            out[index] = static_cast<uint8_t>(value >> (8 * index));
        }
    }

    uint64_t get64(const uint8_t* in) {
        uint64_t value = 0;

        for (uint8_t index = 0; index < 8; index++) {
            value |= static_cast<uint64_t>(in[index]) << (8 * index);
        }

        return value;
    }

    bool testBit(const uint8_t* bitmap, uint32_t bit) {
        return (bitmap[bit / 8] & (1u << (bit % 8))) != 0;
    }

    void setBit(uint8_t* bitmap, uint32_t bit) {
        bitmap[bit / 8] = static_cast<uint8_t>(bitmap[bit / 8] | (1u << (bit % 8)));
    }

    /// Short only on the final block of a source
    uint32_t blockLength(uint64_t size, uint32_t block) {
        const uint64_t remaining = size - static_cast<uint64_t>(block) * transfer::kBlockBytes;
        return remaining < transfer::kBlockBytes ? static_cast<uint32_t>(remaining) : transfer::kBlockBytes;
    }

    uint8_t chunkCount(uint32_t block_length) {
        return static_cast<uint8_t>((block_length + transfer::kChunkBytes - 1) / transfer::kChunkBytes);
    }

    uint32_t chunkLength(uint32_t block_length, uint8_t chunk) {
        const uint32_t remaining = block_length - chunk * transfer::kChunkBytes;
        return remaining < transfer::kChunkBytes ? remaining : transfer::kChunkBytes;
    }

    uint64_t ticksFromUs(uint32_t us) {
        return static_cast<uint64_t>(us) * clock::kTicksPerUs;
    }

    // xorshift32, so a fault pattern repeats from one run to the next
    bool chance(uint32_t& state, uint16_t permille) {
        if (permille == 0) {
            return false;
        }

        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;

        return state % 1000 < permille;
    }

} // namespace

transfer::Sender::Sender(RadioLink& link, Source* const* sources, uint8_t count)
    : link_(link),
      sources_(sources),
      prng_(0x2545F491u),
      count_(count) {
}

void transfer::Sender::update(const clock::Tick& tick) {
    switch (state_) {
        case State::kStarting:
            if (link_.beginReceive()) {
                state_ = State::kListening;
            }
            break;

        case State::kListening: {
            uint8_t packet[Radio::kMaxPayload];

            // Whatever is left behind a request stays queued until the answer is done
            while (state_ == State::kListening) {
                const uint8_t length = link_.receive(packet);

                if (length == 0) {
                    break;
                }

                handle(packet, length, tick);
            }
            break;
        }

        case State::kReplying:
            if (reply(packet_length_, stats_.infos_failed)) {
                state_ = State::kSettling;
            }
            break;

        case State::kStreaming:
            stream(tick);
            break;

        case State::kEnding:
            if (reply(packet_length_, stats_.ends_failed)) {
                state_ = State::kSettling;
            }
            break;

        case State::kSettling:
            // beginReceive() flushes the transmit queue, which can still hold chunks when BLOCK_END was dropped
            if (link_.idle() && link_.beginReceive()) {
                state_ = State::kListening;
            }
            break;
    }
}

void transfer::Sender::reset() {
    stats_ = {};
    state_ = State::kStarting;
    cache_valid_ = false;
    last_seq_valid_ = false;
    sent_ = false;
    rolled_ = false;
}

void transfer::Sender::setConfig(const Config& config) {
    config_ = config;
}

const transfer::Sender::Config& transfer::Sender::config() const {
    return config_;
}

const transfer::Sender::Stats& transfer::Sender::stats() const {
    return stats_;
}

transfer::Sender::State transfer::Sender::state() const {
    return state_;
}

void transfer::Sender::handle(const uint8_t* packet, uint8_t length, const clock::Tick& tick) {
    switch (typeOf(packet)) {
        case kTypeHello:
            handleHello(packet, length);
            break;

        case kTypeRequest:
            handleRequest(packet, length, tick);
            break;

        default:
            break;
    }
}

void transfer::Sender::handleHello(const uint8_t* packet, uint8_t length) {
    if (length < kHelloLength) {
        return;
    }

    const uint8_t source = packet[2];
    stats_.hellos++;

    // A new transfer starts its sequence numbers afresh, so the last one served says nothing about it
    last_seq_valid_ = false;

    packet_[0] = header(kTypeInfo, 0);
    packet_[1] = packet[1];
    packet_[2] = kProtocolVersion;
    packet_[3] = count_;
    packet_[4] = source;
    put64(packet_ + 5, source < count_ ? sources_[source]->sizeBytes() : 0);
    packet_length_ = kInfoLength;

    if (!link_.beginTransmit()) {
        state_ = State::kStarting;
        return;
    }

    sent_ = false;
    state_ = State::kReplying;
}

void transfer::Sender::handleRequest(const uint8_t* packet, uint8_t length, const clock::Tick& tick) {
    if (length < kRequestLength) {
        return;
    }

    const uint8_t seq = packet[1];
    const uint8_t source = packet[2];
    const uint32_t block = get32(packet + 3);

    if (!tagMatches(packet, block)) {
        return;
    }

    // The receiver numbers every request it sends, so a repeat of the last one is a copy of a request already served
    if (last_seq_valid_ && seq == last_seq_) {
        stats_.duplicates++;
        return;
    }

    last_seq_ = seq;
    last_seq_valid_ = true;
    block_ = block;
    stats_.requests++;

    if (!link_.beginTransmit()) {
        // Served again on the receiver's retry
        last_seq_valid_ = false;
        state_ = State::kStarting;
        return;
    }

    if (!load(source, block)) {
        end(kFlagUnreadable);
        return;
    }

    chunk_count_ = chunkCount(cached_length_);

    if (cached_blank_) {
        memset(wanted_, 0, sizeof(wanted_));
    } else {
        memcpy(wanted_, packet + 7, sizeof(wanted_));
    }

    // The receiver takes time to see its acknowledgement and turn to receive, and a chunk sent before then reaches nobody
    next_send_ticks_ = tick.now_ticks + ticksFromUs(config_.guard_us);
    next_chunk_ = 0;
    rolled_ = false;
    state_ = State::kStreaming;
}

bool transfer::Sender::load(uint8_t source, uint32_t block) {
    // Repair requests for the same block are served from the copy already read
    if (cache_valid_ && source == cached_source_ && block == cached_block_) {
        return true;
    }

    cache_valid_ = false;

    if (source >= count_) {
        return false;
    }

    Source& from = *sources_[source];
    const uint64_t size = from.sizeBytes();
    const uint64_t offset = static_cast<uint64_t>(block) * kBlockBytes;

    if (offset >= size) {
        return false;
    }

    const uint32_t length = blockLength(size, block);

    if (!from.read(offset, buffer_, length)) {
        stats_.read_failures++;
        return false;
    }

    bool blank = true;

    for (uint32_t index = 0; index < length && blank; index++) {
        blank = buffer_[index] == kErased;
    }

    cached_source_ = source;
    cached_block_ = block;
    cached_length_ = length;
    cached_crc_ = crc::crc32(buffer_, length);
    cached_blank_ = blank;
    cache_valid_ = true;
    stats_.blocks_read++;

    return true;
}

void transfer::Sender::stream(const clock::Tick& tick) {
    while (true) {
        while (next_chunk_ < chunk_count_ && !testBit(wanted_, next_chunk_)) {
            next_chunk_++;
        }

        if (next_chunk_ >= chunk_count_) {
            end(cached_blank_ ? kFlagBlank : 0);
            return;
        }

        if (tick.now_ticks < next_send_ticks_) {
            return;
        }

        // Rolled once per chunk, so a chunk refused by a full queue is not tested again on the next pass
        if (!rolled_ && chance(prng_, config_.drop_chunk_permille)) {
            stats_.chunks_dropped++;
        } else {
            rolled_ = true;

            const uint32_t length = chunkLength(cached_length_, next_chunk_);
            uint8_t packet[Radio::kMaxPayload];

            packet[0] = header(kTypeChunk, block_);
            packet[1] = next_chunk_;
            memcpy(packet + kChunkHeader, buffer_ + next_chunk_ * kChunkBytes, length);

            if (!link_.stream(packet, static_cast<uint8_t>(kChunkHeader + length))) {
                return;
            }

            stats_.chunks_sent++;
            stats_.bytes_sent += length;
        }

        next_chunk_++;
        rolled_ = false;

        if (config_.gap_us > 0) {
            next_send_ticks_ = tick.now_ticks + ticksFromUs(config_.gap_us);
            return;
        }
    }
}

void transfer::Sender::end(uint8_t flags) {
    packet_[0] = header(kTypeEnd, block_);
    packet_[1] = last_seq_;
    put32(packet_ + 2, block_);
    put32(packet_ + 6, (flags & kFlagUnreadable) != 0 ? 0 : cached_crc_);
    packet_[10] = flags;
    packet_length_ = kEndLength;
    sent_ = false;

    if (chance(prng_, config_.drop_end_permille)) {
        stats_.ends_dropped++;
        state_ = State::kSettling;
        return;
    }

    stats_.ends_sent++;
    state_ = State::kEnding;
}

bool transfer::Sender::reply(uint8_t length, uint32_t& failed) {
    if (!sent_) {
        // Refused while chunks fill the transmit queue, so it is offered again each pass
        sent_ = link_.sendReliable(packet_, length);
        return false;
    }

    const RadioLink::Outcome outcome = link_.outcome();

    if (outcome == RadioLink::Outcome::kPending) {
        return false;
    }

    // Undelivered is left for the receiver to time out and ask again
    if (outcome != RadioLink::Outcome::kDelivered) {
        failed++;
    }

    sent_ = false;
    return true;
}

transfer::Receiver::Receiver(RadioLink& link, Sink& sink)
    : link_(link),
      sink_(sink),
      prng_(0x9E3779B9u) {
}

bool transfer::Receiver::start(uint8_t source) {
    if (active()) {
        return false;
    }

    const uint64_t now = clock::ticks64();

    stats_ = {};
    stats_.started_ticks = now;
    failure_ = Failure::kNone;
    source_ = source;
    size_ = 0;
    block_count_ = 0;
    block_ = 0;
    sink_open_ = false;
    progress_ticks_ = now + ticksFromUs(config_.abandon_us);

    hello();
    return true;
}

void transfer::Receiver::stop() {
    if (active()) {
        fail(Failure::kStopped);
    }
}

void transfer::Receiver::update(const clock::Tick& tick) {
    if (!active()) {
        uint8_t discard[Radio::kMaxPayload];

        // Left unread, stale packets would hold the radio's receive queue full
        while (link_.receive(discard) > 0) {
        }

        return;
    }

    if (tick.now_ticks >= progress_ticks_) {
        fail(Failure::kAbandoned);
        return;
    }

    switch (state_) {
        case State::kHello:
            if (deliver(tick)) {
                state_ = State::kAwaitInfo;
            }
            break;

        case State::kRequest:
            if (deliver(tick)) {
                state_ = State::kAwaitBlock;
            }
            break;

        case State::kAwaitInfo:
        case State::kAwaitBlock: {
            const State waiting = state_;
            uint8_t packet[Radio::kMaxPayload];

            // Whatever is left behind a packet that moved the state on is read in the state it moved to
            while (state_ == waiting) {
                const uint8_t length = link_.receive(packet);

                if (length == 0) {
                    break;
                }

                handle(packet, length, tick);
            }

            if (state_ == waiting && tick.now_ticks >= deadline_ticks_) {
                stats_.timeouts++;

                if (waiting == State::kAwaitInfo) {
                    hello();
                } else {
                    requestMissing();
                }
            }
            break;
        }

        case State::kStoring:
            // The block buffer belongs to the sink until it is no longer busy, so the next block is not asked for before then
            if (!sink_.busy()) {
                block_++;

                if (block_ >= block_count_) {
                    complete(tick);
                } else {
                    startBlock();
                }
            }
            break;

        default:
            break;
    }
}

bool transfer::Receiver::active() const {
    return state_ != State::kIdle && state_ != State::kComplete && state_ != State::kFailed;
}

void transfer::Receiver::setConfig(const Config& config) {
    config_ = config;
}

const transfer::Receiver::Config& transfer::Receiver::config() const {
    return config_;
}

const transfer::Receiver::Stats& transfer::Receiver::stats() const {
    return stats_;
}

transfer::Receiver::State transfer::Receiver::state() const {
    return state_;
}

transfer::Receiver::Failure transfer::Receiver::failure() const {
    return failure_;
}

uint8_t transfer::Receiver::source() const {
    return source_;
}

uint64_t transfer::Receiver::sizeBytes() const {
    return size_;
}

uint32_t transfer::Receiver::blockCount() const {
    return block_count_;
}

void transfer::Receiver::handle(const uint8_t* packet, uint8_t length, const clock::Tick& tick) {
    const uint8_t type = typeOf(packet);

    if (state_ == State::kAwaitInfo && type == kTypeInfo) {
        handleInfo(packet, length, tick);
    } else if (state_ == State::kAwaitBlock && type == kTypeChunk) {
        handleChunk(packet, length, tick);
    } else if (state_ == State::kAwaitBlock && type == kTypeEnd) {
        handleEnd(packet, length, tick);
    }
}

void transfer::Receiver::handleInfo(const uint8_t* packet, uint8_t length, const clock::Tick& tick) {
    // Only the answer to the latest HELLO counts
    if (length < kInfoLength || packet[1] != seq_) {
        return;
    }

    if (chance(prng_, config_.ignore_permille)) {
        stats_.ignored++;
        return;
    }

    if (packet[2] != kProtocolVersion) {
        fail(Failure::kVersion);
        return;
    }

    if (source_ >= packet[3] || packet[4] != source_) {
        fail(Failure::kNoSource);
        return;
    }

    size_ = get64(packet + 5);

    // Divided before rounding up, since a size near the top of the range would overflow
    const uint64_t blocks = size_ / kBlockBytes + (size_ % kBlockBytes != 0 ? 1 : 0);

    if (blocks > 0xFFFFFFFFull) {
        fail(Failure::kTooLarge);
        return;
    }

    block_count_ = static_cast<uint32_t>(blocks);

    if (!sink_.begin(source_, size_)) {
        fail(Failure::kRefused);
        return;
    }

    sink_open_ = true;
    progress_ticks_ = tick.now_ticks + ticksFromUs(config_.abandon_us);
    block_ = 0;

    if (block_count_ == 0) {
        complete(tick);
        return;
    }

    startBlock();
}

void transfer::Receiver::handleChunk(const uint8_t* packet, uint8_t length, const clock::Tick& tick) {
    if (length <= kChunkHeader || !tagMatches(packet, block_)) {
        stats_.chunks_stray++;
        return;
    }

    const uint8_t chunk = packet[1];
    const uint32_t data_length = static_cast<uint32_t>(length - kChunkHeader);

    if (chunk >= chunk_count_ || data_length != chunkLength(block_length_, chunk)) {
        stats_.chunks_stray++;
        return;
    }

    // Still being answered, so the request is not yet due again
    deadline_ticks_ = tick.now_ticks + ticksFromUs(config_.timeout_us);

    if (testBit(received_, chunk)) {
        stats_.chunks_duplicate++;
        return;
    }

    memcpy(buffer_ + chunk * kChunkBytes, packet + kChunkHeader, data_length);
    setBit(received_, chunk);
    stats_.chunks_received++;
    progress_ticks_ = tick.now_ticks + ticksFromUs(config_.abandon_us);
}

void transfer::Receiver::handleEnd(const uint8_t* packet, uint8_t length, const clock::Tick& tick) {
    // One answering an earlier request may describe chunks that were asked for again since
    if (length < kEndLength || packet[1] != seq_ || get32(packet + 2) != block_) {
        return;
    }

    if (chance(prng_, config_.ignore_permille)) {
        stats_.ignored++;
        return;
    }

    const uint8_t flags = packet[10];

    if ((flags & kFlagUnreadable) != 0) {
        fail(Failure::kUnreadable);
        return;
    }

    if ((flags & kFlagBlank) != 0) {
        memset(buffer_, kErased, block_length_);

        for (uint8_t chunk = 0; chunk < chunk_count_; chunk++) {
            setBit(received_, chunk);
        }
    }

    if (missing()) {
        requestMissing();
        return;
    }

    // Every chunk passed the radio's own CRC, so nothing says which one is wrong and all of them are asked for again
    if (crc::crc32(buffer_, block_length_) != get32(packet + 6)) {
        stats_.crc_failures++;
        memset(received_, 0, sizeof(received_));
        requestMissing();
        return;
    }

    if (!sink_.write(block_, buffer_, block_length_)) {
        fail(Failure::kSinkWrite);
        return;
    }

    if ((flags & kFlagBlank) != 0) {
        stats_.blank_blocks++;
    }

    stats_.blocks++;
    stats_.bytes += block_length_;
    progress_ticks_ = tick.now_ticks + ticksFromUs(config_.abandon_us);
    state_ = State::kStoring;
}

void transfer::Receiver::hello() {
    seq_++;

    packet_[0] = header(kTypeHello, 0);
    packet_[1] = seq_;
    packet_[2] = source_;
    packet_length_ = kHelloLength;

    sent_ = false;
    state_ = State::kHello;
}

void transfer::Receiver::startBlock() {
    block_length_ = blockLength(size_, block_);
    chunk_count_ = chunkCount(block_length_);
    memset(received_, 0, sizeof(received_));

    first_request_ = true;
    requestMissing();
}

void transfer::Receiver::requestMissing() {
    // Left empty once every chunk is in, which asks for BLOCK_END alone
    uint8_t wanted[kBitmapBytes] = {};

    for (uint8_t chunk = 0; chunk < chunk_count_; chunk++) {
        if (!testBit(received_, chunk)) {
            setBit(wanted, chunk);
        }
    }

    request(wanted);
}

void transfer::Receiver::request(const uint8_t* wanted) {
    if (!first_request_) {
        stats_.re_requests++;
    }

    first_request_ = false;
    stats_.requests++;
    seq_++;

    packet_[0] = header(kTypeRequest, block_);
    packet_[1] = seq_;
    packet_[2] = source_;
    put32(packet_ + 3, block_);
    memcpy(packet_ + 7, wanted, kBitmapBytes);
    packet_length_ = kRequestLength;

    sent_ = false;
    state_ = State::kRequest;
}

bool transfer::Receiver::deliver(const clock::Tick& tick) {
    if (!sent_) {
        if (link_.direction() != RadioLink::Direction::kTransmit && !link_.beginTransmit()) {
            return false;
        }

        sent_ = link_.sendReliable(packet_, packet_length_);
        return false;
    }

    const RadioLink::Outcome outcome = link_.outcome();

    if (outcome == RadioLink::Outcome::kPending) {
        return false;
    }

    if (outcome == RadioLink::Outcome::kDelivered) {
        // A refusal leaves the outcome delivered, so the turn is tried again next pass
        if (!link_.beginReceive()) {
            return false;
        }

        sent_ = false;
        deadline_ticks_ = tick.now_ticks + ticksFromUs(config_.timeout_us);
        return true;
    }

    stats_.request_failures++;

    // The sender may hold the packet already with only the acknowledgement lost, so the retry is numbered afresh to keep it distinct
    seq_++;
    packet_[1] = seq_;
    sent_ = false;
    return false;
}

void transfer::Receiver::complete(const clock::Tick& tick) {
    sink_.finish(true);
    sink_open_ = false;
    stats_.finished_ticks = tick.now_ticks;
    state_ = State::kComplete;
}

void transfer::Receiver::fail(Failure failure) {
    if (sink_open_) {
        sink_.finish(false);
        sink_open_ = false;
    }

    stats_.finished_ticks = clock::ticks64();
    failure_ = failure;
    state_ = State::kFailed;
}

bool transfer::Receiver::missing() const {
    for (uint8_t chunk = 0; chunk < chunk_count_; chunk++) {
        if (!testBit(received_, chunk)) {
            return true;
        }
    }

    return false;
}
