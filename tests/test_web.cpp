#include <arpa/inet.h>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <netinet/in.h>
#include <poll.h>
#include <string>
#include <string_view>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

#include "check.hpp"
#include "flightlink/web/websocket.hpp"
#include "flightlink/web/websocket_server.hpp"

namespace {

using namespace flightlink::web;

std::string hex(const std::array<std::uint8_t, 20>& digest) {
    constexpr char kHex[] = "0123456789abcdef";
    std::string out;
    for (std::uint8_t b : digest) {
        out.push_back(kHex[(b >> 4U) & 0x0FU]);
        out.push_back(kHex[b & 0x0FU]);
    }
    return out;
}

std::string masked_client_frame(
    WsOpcode opcode,
    std::string_view payload,
    bool fin = true,
    std::array<std::uint8_t, 4> mask = {0x12, 0x34, 0x56, 0x78}) {
    std::string frame;
    frame.push_back(static_cast<char>((fin ? 0x80U : 0x00U) | static_cast<std::uint8_t>(opcode)));
    const std::size_t size = payload.size();
    if (size <= 125U) {
        frame.push_back(static_cast<char>(0x80U | size));
    } else if (size <= 65535U) {
        frame.push_back(static_cast<char>(0x80U | 126U));
        frame.push_back(static_cast<char>((size >> 8U) & 0xFFU));
        frame.push_back(static_cast<char>(size & 0xFFU));
    } else {
        frame.push_back(static_cast<char>(0x80U | 127U));
        for (int shift = 56; shift >= 0; shift -= 8) {
            frame.push_back(static_cast<char>((static_cast<std::uint64_t>(size) >> static_cast<unsigned>(shift)) &
                                              0xFFU));
        }
    }
    frame.append(reinterpret_cast<const char*>(mask.data()), mask.size());
    for (std::size_t i = 0; i < size; ++i) {
        frame.push_back(static_cast<char>(static_cast<std::uint8_t>(payload[i]) ^ mask[i % 4U]));
    }
    return frame;
}

void test_base64_sha1_accept() {
    const std::string man = "Man";
    const std::string man_b64 = base64_encode(std::span<const std::uint8_t>(
        reinterpret_cast<const std::uint8_t*>(man.data()), man.size()));
    CHECK(man_b64 == "TWFu");
    CHECK(base64_encode({}).empty());

    const std::string abc = "abc";
    const auto digest = sha1(std::span<const std::uint8_t>(
        reinterpret_cast<const std::uint8_t*>(abc.data()), abc.size()));
    CHECK(hex(digest) == "a9993e364706816aba3e25717850c26c9cd0d89d");
    CHECK(websocket_accept_key("dGhlIHNhbXBsZSBub25jZQ==") == "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=");
}

void test_frame_codec_and_parser() {
    const std::string encoded = encode_websocket_frame(WsOpcode::Text, "hello");
    CHECK(encoded.size() == 7);
    CHECK(static_cast<std::uint8_t>(encoded[0]) == 0x81U);
    CHECK(static_cast<std::uint8_t>(encoded[1]) == 5U);
    CHECK(encoded.substr(2) == "hello");

    const std::string long_payload(200, 'x');
    const std::string encoded_long = encode_websocket_frame(WsOpcode::Text, long_payload);
    CHECK(static_cast<std::uint8_t>(encoded_long[0]) == 0x81U);
    CHECK(static_cast<std::uint8_t>(encoded_long[1]) == 126U);
    CHECK(static_cast<std::uint8_t>(encoded_long[2]) == 0U);
    CHECK(static_cast<std::uint8_t>(encoded_long[3]) == 200U);

    const std::string frame1 = masked_client_frame(WsOpcode::Text, "first");
    const std::string frame2 = masked_client_frame(WsOpcode::Ping, "p");
    const std::string frame3 = masked_client_frame(WsOpcode::Close, "bye");
    const std::string all = frame1 + frame2 + frame3;

    WebSocketParser parser;
    std::vector<WsMessage> messages;
    // Byte-by-byte feed exercises fragmented TCP reads.
    for (char c : all) {
        const std::string one(1, c);
        auto batch = parser.feed(one);
        messages.insert(messages.end(), batch.begin(), batch.end());
    }
    CHECK(!parser.failed());
    CHECK(messages.size() == 3);
    CHECK(messages[0].opcode == WsOpcode::Text && messages[0].payload == "first");
    CHECK(messages[1].opcode == WsOpcode::Ping && messages[1].payload == "p");
    CHECK(messages[2].opcode == WsOpcode::Close && messages[2].payload == "bye");

    // Fragmented text message (fin=0 + continuation fin=1).
    WebSocketParser fragmented;
    const std::string part1 = masked_client_frame(WsOpcode::Text, "hel", false);
    const std::string part2 = masked_client_frame(WsOpcode::Continuation, "lo", true);
    auto m1 = fragmented.feed(part1);
    CHECK(m1.empty());
    auto m2 = fragmented.feed(part2);
    CHECK(m2.size() == 1);
    CHECK(m2[0].opcode == WsOpcode::Text && m2[0].payload == "hello");

    // Unmasked client frames must be rejected.
    WebSocketParser strict_parser;
    (void)strict_parser.feed(encoded);
    CHECK(strict_parser.failed());

    // Server-to-client frames are unmasked and parse with expect_masked=false.
    WebSocketParser server_parser(false);
    auto server_msgs = server_parser.feed(encoded);
    CHECK(server_msgs.size() == 1 && server_msgs[0].payload == "hello");
    CHECK(!server_parser.failed());

    // Reserved RSV bits must be rejected.
    std::string reserved = masked_client_frame(WsOpcode::Text, "x");
    reserved[0] = static_cast<char>(static_cast<std::uint8_t>(reserved[0]) | 0x40U);
    WebSocketParser reserved_parser;
    (void)reserved_parser.feed(reserved);
    CHECK(reserved_parser.failed());

    // Non-minimal 16-bit length encoding (126 with actual length < 126) must fail.
    std::string nonminimal;
    nonminimal.push_back(static_cast<char>(0x81U));
    nonminimal.push_back(static_cast<char>(0x80U | 126U));
    nonminimal.push_back(static_cast<char>(0x00U));
    nonminimal.push_back(static_cast<char>(0x01U));
    nonminimal.append(4, '\x00');
    nonminimal.push_back('x');
    WebSocketParser nonminimal_parser;
    (void)nonminimal_parser.feed(nonminimal);
    CHECK(nonminimal_parser.failed());

    // Unknown control opcode (0xB) must be rejected.
    std::string bad_control = masked_client_frame(static_cast<WsOpcode>(0xB), "");
    WebSocketParser control_parser;
    (void)control_parser.feed(bad_control);
    CHECK(control_parser.failed());
}

int connect_local(std::uint16_t port) {
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    CHECK(fd >= 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    CHECK(::inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr) == 1);
    CHECK(::connect(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) == 0);
    return fd;
}

void send_all(int fd, std::string_view bytes) {
    std::size_t sent = 0;
    while (sent < bytes.size()) {
        const ssize_t n = ::send(fd, bytes.data() + sent, bytes.size() - sent, MSG_NOSIGNAL);
        CHECK(n > 0);
        sent += static_cast<std::size_t>(n);
    }
}

void pump_server_until_readable(
    WebSocketServer& server,
    int client_fd,
    std::string& received,
    std::string_view marker,
    int timeout_ms = 2000) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        server.poll(5);
        if (received.find(marker) != std::string::npos) {
            return;
        }
        pollfd pfd{};
        pfd.fd = client_fd;
        pfd.events = POLLIN;
        const int ready = ::poll(&pfd, 1, 5);
        if (ready > 0 && (pfd.revents & POLLIN) != 0) {
            char buffer[4096];
            const ssize_t n = ::recv(client_fd, buffer, sizeof(buffer), 0);
            if (n > 0) {
                received.append(buffer, static_cast<std::size_t>(n));
            } else if (n == 0) {
                return;
            }
        }
    }
}

std::string read_until_closed(WebSocketServer& server, int client_fd, int timeout_ms = 2000) {
    std::string received;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        server.poll(5);
        pollfd pfd{};
        pfd.fd = client_fd;
        pfd.events = POLLIN;
        const int ready = ::poll(&pfd, 1, 5);
        if (ready > 0 && (pfd.revents & POLLIN) != 0) {
            char buffer[4096];
            const ssize_t n = ::recv(client_fd, buffer, sizeof(buffer), 0);
            if (n > 0) {
                received.append(buffer, static_cast<std::size_t>(n));
            } else if (n == 0) {
                return received;
            }
        }
    }
    return received;
}

void test_server_http_and_websocket() {
    WebSocketServer server(0, std::string(FLIGHTLINK_SOURCE_DIR) + "/web");
    std::string error;
    CHECK(server.start(error));
    CHECK(server.port() != 0);

    // HTTP GET / serves index.html and closes the connection.
    const int http_fd = connect_local(server.port());
    send_all(http_fd, "GET / HTTP/1.1\r\nHost: localhost\r\n\r\n");
    const std::string page = read_until_closed(server, http_fd);
    CHECK(page.find("HTTP/1.1 200 OK") != std::string::npos);
    CHECK(page.find("flightlink") != std::string::npos);
    CHECK(page.find("Tactical Web GCS") != std::string::npos);
    ::close(http_fd);

    // Cross-origin browser pages must not be able to drive the UAV WebSocket.
    const int evil_fd = connect_local(server.port());
    send_all(evil_fd,
             "GET /ws HTTP/1.1\r\n"
             "Host: localhost\r\n"
             "Origin: http://evil.example\r\n"
             "Upgrade: websocket\r\n"
             "Connection: Upgrade\r\n"
             "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
             "Sec-WebSocket-Version: 13\r\n\r\n");
    const std::string evil_response = read_until_closed(server, evil_fd);
    CHECK(evil_response.find("HTTP/1.1 403 Forbidden") != std::string::npos);
    ::close(evil_fd);

    // Upgrade requests on paths other than /ws are rejected.
    const int bad_path_fd = connect_local(server.port());
    send_all(bad_path_fd,
             "GET /other HTTP/1.1\r\n"
             "Host: localhost\r\n"
             "Origin: http://localhost\r\n"
             "Upgrade: websocket\r\n"
             "Connection: Upgrade\r\n"
             "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
             "Sec-WebSocket-Version: 13\r\n\r\n");
    const std::string bad_path_response = read_until_closed(server, bad_path_fd);
    CHECK(bad_path_response.find("HTTP/1.1 400 Bad Request") != std::string::npos);
    ::close(bad_path_fd);

    // WebSocket upgrade + client message callback + broadcast.
    std::string callback_payload;
    int callback_count = 0;
    server.set_message_callback([&](int, std::string_view message) {
        callback_payload = std::string(message);
        ++callback_count;
    });

    const int ws_fd = connect_local(server.port());
    send_all(ws_fd,
             "GET /ws HTTP/1.1\r\n"
             "Host: localhost\r\n"
             "Origin: http://localhost\r\n"
             "Upgrade: websocket\r\n"
             "Connection: Upgrade\r\n"
             "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
             "Sec-WebSocket-Version: 13\r\n\r\n");
    std::string handshake;
    pump_server_until_readable(server, ws_fd, handshake, "\r\n\r\n");
    CHECK(handshake.find("HTTP/1.1 101 Switching Protocols") != std::string::npos);
    CHECK(handshake.find("s3pPLMBiTxaQ9kYGzzhZRbK+xOo=") != std::string::npos);
    CHECK(server.client_count() == 1);

    const std::string cmd_frame = masked_client_frame(
        WsOpcode::Text, R"({"type":"command","cmd":"ARM"})");
    send_all(ws_fd, cmd_frame);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (callback_count == 0 && std::chrono::steady_clock::now() < deadline) {
        server.poll(5);
    }
    CHECK(callback_count == 1);
    CHECK(callback_payload == R"({"type":"command","cmd":"ARM"})");

    server.broadcast_text(R"({"type":"link","rx_frames":5})");
    std::string broadcast_bytes;
    pump_server_until_readable(server, ws_fd, broadcast_bytes, "rx_frames");
    WebSocketParser server_parser(false);
    const auto messages = server_parser.feed(broadcast_bytes);
    CHECK(messages.size() == 1);
    CHECK(messages[0].opcode == WsOpcode::Text);
    CHECK(messages[0].payload == R"({"type":"link","rx_frames":5})");

    ::close(ws_fd);
    const auto close_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (server.client_count() > 0 && std::chrono::steady_clock::now() < close_deadline) {
        server.poll(5);
    }
    CHECK(server.client_count() == 0);
    server.stop();
}

}  // namespace

int main() {
    test_base64_sha1_accept();
    test_frame_codec_and_parser();
    test_server_http_and_websocket();
    std::cout << "[PASS] web.protocol (RFC6455 handshake/parser + HTTP/WS server)\n";
    return 0;
}
