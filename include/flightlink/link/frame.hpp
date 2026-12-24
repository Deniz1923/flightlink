#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace flightlink::link {

inline constexpr std::byte kMagic0{0x46};  // 'F'
inline constexpr std::byte kMagic1{0x4C};  // 'L'
inline constexpr std::uint8_t kProtocolVersion = 1;
inline constexpr std::size_t kHeaderBytes = 8;
inline constexpr std::size_t kTrailerBytes = 2;
inline constexpr std::size_t kMaxPayloadBytes = 256;
inline constexpr std::size_t kMaxFrameBytes = kHeaderBytes + kMaxPayloadBytes + kTrailerBytes;

enum class MsgId : std::uint8_t {
    Heartbeat = 0x01,
    TelemetryNav = 0x02,
    SensorRaw = 0x03,
    Command = 0x04,
    FaultInject = 0x05,
    Ack = 0x06,
};

struct Frame {
    MsgId msg_id = MsgId::Heartbeat;
    std::uint16_t seq = 0;
    std::uint16_t length = 0;
    std::array<std::byte, kMaxPayloadBytes> payload{};

    [[nodiscard]] std::span<const std::byte> payload_view() const noexcept {
        return std::span<const std::byte>(payload.data(), length);
    }
};

/// Encodes a Frame into `out_buffer`. Returns encoded byte count or std::nullopt on error.
[[nodiscard]] std::optional<std::size_t> encode_frame(
    const Frame& frame,
    std::span<std::byte> out_buffer) noexcept;

/// Streaming byte-by-byte frame parser resilient to fragmentation and corruption.
class FrameDecoder {
public:
    /// Feeds bytes into the FSM; invokes `on_frame(const Frame&)` for each valid frame.
    template <typename Callback>
    void feed(std::span<const std::byte> chunk, Callback&& on_frame) {
        for (std::byte b : chunk) {
            if (auto decoded = push_byte(b); decoded.has_value()) {
                on_frame(*decoded);
            }
        }
    }

    [[nodiscard]] std::optional<Frame> push_byte(std::byte b) noexcept;
    void reset() noexcept;

    [[nodiscard]] std::uint64_t decoded_count() const noexcept { return decoded_count_; }
    [[nodiscard]] std::uint64_t bad_crc_count() const noexcept { return bad_crc_count_; }
    [[nodiscard]] std::uint64_t malformed_count() const noexcept { return malformed_count_; }
    [[nodiscard]] std::size_t buffered_bytes() const noexcept {
        switch (state_) {
            case State::Sync0:
                return 0;
            case State::Sync1:
                return 1;
            case State::Crc1:
                return pos_ + 1;
            default:
                return pos_;
        }
    }

private:
    void reset_to_sync(std::byte current_byte) noexcept;

    enum class State : std::uint8_t {
        Sync0,
        Sync1,
        Header,
        Payload,
        Crc0,
        Crc1,
    };

    State state_ = State::Sync0;
    std::array<std::byte, kMaxFrameBytes> buf_{};
    std::size_t pos_ = 0;
    std::uint16_t expected_len_ = 0;
    std::uint8_t rx_crc_lo_ = 0;

    std::uint64_t decoded_count_ = 0;
    std::uint64_t bad_crc_count_ = 0;
    std::uint64_t malformed_count_ = 0;
};

}  // namespace flightlink::link
