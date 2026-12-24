#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <string_view>
#include <vector>

#include "flightlink/web/websocket.hpp"

namespace flightlink::web {

/// Minimal single-threaded HTTP + RFC 6455 WebSocket server.
/// Serves web_root/index.html on "/" and upgrades "/ws" (or any GET with
/// Upgrade: websocket) for JSON control/telemetry messages.
class WebSocketServer {
public:
    using MessageCallback = std::function<void(int client_id, std::string_view message)>;

    explicit WebSocketServer(std::uint16_t port,
                             std::string web_root = "web",
                             std::string bind_host = "127.0.0.1",
                             bool allow_any_origin = false);
    ~WebSocketServer();

    WebSocketServer(const WebSocketServer&) = delete;
    WebSocketServer& operator=(const WebSocketServer&) = delete;

    void set_message_callback(MessageCallback callback);
    bool start(std::string& error);
    void stop();
    void poll(int timeout_ms);
    void broadcast_text(std::string_view message);

    [[nodiscard]] std::uint16_t port() const noexcept { return local_port_; }
    [[nodiscard]] std::size_t client_count() const noexcept;

private:
    struct Client {
        int fd = -1;
        int id = 0;
        std::string input;
        std::string output;
        std::size_t output_offset = 0;
        bool handshake_done = false;
        bool close_after_write = false;
        bool closing = false;
        WebSocketParser parser;
    };

    void accept_clients();
    void read_client(Client& client);
    void process_client_input(Client& client);
    void flush_client_output(Client& client);
    [[nodiscard]] bool append_output(Client& client, std::string_view data);
    void queue_http_response(Client& client, std::string_view status, std::string_view content_type,
                             std::string_view body, bool close_connection);
    void close_client_fd(Client& client);
    [[nodiscard]] std::string load_index_file() const;

    std::uint16_t request_port_ = 0;
    std::uint16_t local_port_ = 0;
    int listen_fd_ = -1;
    std::string bind_host_;
    std::string web_root_;
    bool allow_any_origin_ = false;
    std::vector<Client> clients_;
    MessageCallback on_message_;
    int next_client_id_ = 1;
};

}  // namespace flightlink::web
