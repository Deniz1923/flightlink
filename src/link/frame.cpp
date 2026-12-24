#include "flightlink/link/frame.hpp"

#include <algorithm>

#include "flightlink/link/byte_io.hpp"
#include "flightlink/link/crc16.hpp"

namespace flightlink::link {

std::optional<std::size_t> encode_frame(
    const Frame& frame,
    std::span<std::byte> out_buffer) noexcept {
    if (frame.length > kMaxPayloadBytes) {
        return std::nullopt;
    }
    const std::size_t total = kHeaderBytes + frame.length + kTrailerBytes;
    if (out_buffer.size() < total) {
        return std::nullopt;
    }

    // Magic bytes are followed by version..payload; CRC covers bytes [2, 8+N-1].
    out_buffer[0] = kMagic0;
    out_buffer[1] = kMagic1;
    write_u8(out_buffer, 2, kProtocolVersion);
    write_u8(out_buffer, 3, static_cast<std::uint8_t>(frame.msg_id));
    write_u16_le(out_buffer, 4, frame.seq);
    write_u16_le(out_buffer, 6, frame.length);

    std::copy_n(frame.payload.begin(), frame.length, out_buffer.begin() + static_cast<std::ptrdiff_t>(kHeaderBytes));

    const auto crc_span = out_buffer.subspan(2, (kHeaderBytes - 2) + frame.length);
    const std::uint16_t crc = crc16_ccitt(crc_span);
    write_u16_le(out_buffer, kHeaderBytes + frame.length, crc);
    return total;
}

void FrameDecoder::reset() noexcept {
    state_ = State::Sync0;
    pos_ = 0;
    expected_len_ = 0;
    rx_crc_lo_ = 0;
}

void FrameDecoder::reset_to_sync(std::byte current_byte) noexcept {
    reset();
    if (current_byte == kMagic0) {
        buf_[0] = current_byte;
        state_ = State::Sync1;
    }
}

std::optional<Frame> FrameDecoder::push_byte(std::byte b) noexcept {
    switch (state_) {
        case State::Sync0:
            if (b == kMagic0) {
                buf_[0] = b;
                state_ = State::Sync1;
            }
            return std::nullopt;

        case State::Sync1:
            if (b == kMagic1) {
                buf_[1] = b;
                pos_ = 2;
                state_ = State::Header;
            } else if (b == kMagic0) {
                buf_[0] = b;
                state_ = State::Sync1;
            } else {
                reset();
            }
            return std::nullopt;

        case State::Header:
            buf_[pos_++] = b;
            if (pos_ == kHeaderBytes) {
                const auto version = std::to_integer<std::uint8_t>(buf_[2]);
                expected_len_ = read_u16_le(std::span<const std::byte>(buf_.data(), kHeaderBytes), 6);
                if (version != kProtocolVersion || expected_len_ > kMaxPayloadBytes) {
                    ++malformed_count_;
                    reset_to_sync(b);
                    return std::nullopt;
                }
                state_ = (expected_len_ == 0) ? State::Crc0 : State::Payload;
            }
            return std::nullopt;

        case State::Payload:
            buf_[pos_++] = b;
            if (pos_ == kHeaderBytes + expected_len_) {
                state_ = State::Crc0;
            }
            return std::nullopt;

        case State::Crc0:
            rx_crc_lo_ = std::to_integer<std::uint8_t>(b);
            state_ = State::Crc1;
            return std::nullopt;

        case State::Crc1: {
            const auto rx_crc_hi = std::to_integer<std::uint8_t>(b);
            const std::uint16_t rx_crc = static_cast<std::uint16_t>(
                static_cast<std::uint16_t>(rx_crc_lo_) |
                (static_cast<std::uint16_t>(rx_crc_hi) << 8U));

            const std::span<const std::byte> crc_span(buf_.data() + 2, (kHeaderBytes - 2) + expected_len_);
            const std::uint16_t computed_crc = crc16_ccitt(crc_span);

            if (rx_crc != computed_crc) {
                ++bad_crc_count_;
                reset_to_sync(b);
                return std::nullopt;
            }

            Frame out{};
            out.msg_id = static_cast<MsgId>(std::to_integer<std::uint8_t>(buf_[3]));
            out.seq = read_u16_le(std::span<const std::byte>(buf_.data(), kHeaderBytes), 4);
            out.length = expected_len_;
            std::copy_n(buf_.begin() + static_cast<std::ptrdiff_t>(kHeaderBytes), expected_len_, out.payload.begin());

            ++decoded_count_;
            reset();
            return out;
        }
    }
    reset();
    return std::nullopt;
}

}  // namespace flightlink::link
