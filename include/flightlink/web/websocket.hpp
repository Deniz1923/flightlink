#pragma once

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace flightlink::web {

[[nodiscard]] std::string base64_encode(std::span<const std::uint8_t> data);
[[nodiscard]] std::array<std::uint8_t, 20> sha1(std::span<const std::uint8_t> data);
[[nodiscard]] std::string websocket_accept_key(std::string_view client_key);

enum class WsOpcode : std::uint8_t {
    Continuation = 0x0,
    Text = 0x1,
    Binary = 0x2,
    Close = 0x8,
    Ping = 0x9,
    Pong = 0xA,
};

struct WsMessage {
    WsOpcode opcode = WsOpcode::Text;
    std::string payload;
};

[[nodiscard]] std::string encode_websocket_frame(WsOpcode opcode, std::string_view payload);

/// Incremental RFC 6455 frame parser for client->server frames (masked).
class WebSocketParser {
public:
    explicit WebSocketParser(bool expect_masked = true);

    void reset();
    [[nodiscard]] bool failed() const noexcept { return failed_; }
    [[nodiscard]] std::vector<WsMessage> feed(std::string_view bytes);

private:
    static constexpr std::size_t kMaxMessageBytes = 1024 * 1024;

    bool expect_masked_ = true;
    bool failed_ = false;
    std::string buffer_;
    std::string fragmented_payload_;
    WsOpcode fragmented_opcode_ = WsOpcode::Continuation;
    bool in_fragment_ = false;
};

}  // namespace flightlink::web
