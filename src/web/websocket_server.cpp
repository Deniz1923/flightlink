#ifndef _DEFAULT_SOURCE
#define _DEFAULT_SOURCE 1
#endif

#include "flightlink/web/websocket_server.hpp"

#include <algorithm>
#include <array>
#include <arpa/inet.h>
#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <sstream>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <utility>

namespace flightlink::web {

namespace {

constexpr std::size_t kMaxPendingOutputBytes = 512 * 1024;
constexpr std::size_t kMaxHttpHeaderBytes = 16 * 1024;
constexpr std::size_t kMaxClients = 16;

std::string to_lower(std::string_view value);

bool origin_is_local(std::string_view origin) {
    if (origin.empty()) {
        return true;  // non-browser clients (CLI/tests) omit Origin
    }
    const std::size_t scheme_end = origin.find("://");
    if (scheme_end == std::string_view::npos) {
        return false;
    }
    const std::string_view scheme = origin.substr(0, scheme_end);
    if (scheme != "http" && scheme != "https") {
        return false;
    }
    const std::string_view rest = origin.substr(scheme_end + 3);
    const std::size_t slash = rest.find('/');
    const std::string_view authority = (slash == std::string_view::npos) ? rest : rest.substr(0, slash);
    if (authority.empty()) {
        return false;
    }
    std::string host;
    if (authority.front() == '[') {
        const std::size_t close = authority.find(']');
        if (close == std::string_view::npos) {
            return false;
        }
        host = to_lower(authority.substr(0, close + 1));
        return host == "[::1]";
    }
    const std::size_t colon = authority.find(':');
    host = to_lower(colon == std::string_view::npos ? authority : authority.substr(0, colon));
    return host == "localhost" || host == "127.0.0.1" || host == "::1";
}

bool set_nonblocking(int fd) {
    const int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags < 0) {
        return false;
    }
    return ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}

void set_cloexec(int fd) {
    const int flags = ::fcntl(fd, F_GETFD, 0);
    if (flags >= 0) {
        (void)::fcntl(fd, F_SETFD, flags | FD_CLOEXEC);
    }
}

std::string to_lower(std::string_view value) {
    std::string out;
    out.reserve(value.size());
    for (char c : value) {
        out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
    }
    return out;
}

std::string trim(std::string_view value) {
    const auto first = value.find_first_not_of(" \t\r\n");
    if (first == std::string_view::npos) {
        return {};
    }
    const auto last = value.find_last_not_of(" \t\r\n");
    return std::string(value.substr(first, last - first + 1));
}

}  // namespace

WebSocketServer::WebSocketServer(
    std::uint16_t port,
    std::string web_root,
    std::string bind_host,
    bool allow_any_origin)
    : request_port_(port),
      bind_host_(std::move(bind_host)),
      web_root_(std::move(web_root)),
      allow_any_origin_(allow_any_origin) {}

WebSocketServer::~WebSocketServer() {
    stop();
}

void WebSocketServer::set_message_callback(MessageCallback callback) {
    on_message_ = std::move(callback);
}

bool WebSocketServer::start(std::string& error) {
    stop();
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        error = std::string("socket: ") + std::strerror(errno);
        return false;
    }
    if (!set_nonblocking(fd)) {
        error = std::string("fcntl: ") + std::strerror(errno);
        ::close(fd);
        return false;
    }
    set_cloexec(fd);

    int reuse = 1;
    (void)::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    const std::string bind_host = bind_host_.empty() ? std::string("127.0.0.1") : bind_host_;
    if (::inet_pton(AF_INET, bind_host.c_str(), &addr.sin_addr) != 1) {
        addrinfo hints{};
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_STREAM;
        hints.ai_flags = AI_PASSIVE;
        addrinfo* result = nullptr;
        const std::string port = std::to_string(request_port_);
        if (::getaddrinfo(bind_host.c_str(), port.c_str(), &hints, &result) != 0 || result == nullptr) {
            error = "cannot resolve bind host: " + bind_host;
            ::close(fd);
            return false;
        }
        std::memcpy(&addr, result->ai_addr, sizeof(addr));
        ::freeaddrinfo(result);
    } else {
        addr.sin_port = htons(request_port_);
    }
    if (::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) {
        error = std::string("bind: ") + std::strerror(errno);
        ::close(fd);
        return false;
    }
    if (::listen(fd, 16) != 0) {
        error = std::string("listen: ") + std::strerror(errno);
        ::close(fd);
        return false;
    }

    sockaddr_in bound{};
    socklen_t bound_len = sizeof(bound);
    if (::getsockname(fd, reinterpret_cast<sockaddr*>(&bound), &bound_len) != 0) {
        error = std::string("getsockname: ") + std::strerror(errno);
        ::close(fd);
        return false;
    }
    local_port_ = ntohs(bound.sin_port);
    listen_fd_ = fd;
    return true;
}

void WebSocketServer::stop() {
    for (auto& client : clients_) {
        close_client_fd(client);
    }
    clients_.clear();
    if (listen_fd_ >= 0) {
        ::close(listen_fd_);
        listen_fd_ = -1;
    }
    local_port_ = 0;
}

std::size_t WebSocketServer::client_count() const noexcept {
    std::size_t count = 0;
    for (const auto& client : clients_) {
        if (client.handshake_done && !client.close_after_write && !client.closing) {
            ++count;
        }
    }
    return count;
}

void WebSocketServer::close_client_fd(Client& client) {
    if (client.fd >= 0) {
        ::close(client.fd);
        client.fd = -1;
    }
    client.closing = true;
}

void WebSocketServer::accept_clients() {
    for (;;) {
        sockaddr_in peer{};
        socklen_t peer_len = sizeof(peer);
        const int fd = ::accept(listen_fd_, reinterpret_cast<sockaddr*>(&peer), &peer_len);
        if (fd < 0) {
            if (errno == EINTR) {
                continue;
            }
            break;
        }
        if (clients_.size() >= kMaxClients) {
            ::close(fd);
            continue;
        }
        if (!set_nonblocking(fd)) {
            ::close(fd);
            continue;
        }
        set_cloexec(fd);
        Client client;
        client.fd = fd;
        client.id = next_client_id_++;
        clients_.push_back(std::move(client));
    }
}

std::string WebSocketServer::load_index_file() const {
    std::string path = web_root_;
    if (!path.empty() && path.back() != '/') {
        path.push_back('/');
    }
    path += "index.html";
    std::ifstream in(path, std::ios::binary);
    if (!in.is_open()) {
        return {};
    }
    std::ostringstream buffer;
    buffer << in.rdbuf();
    return buffer.str();
}

bool WebSocketServer::append_output(Client& client, std::string_view data) {
    if (client.closing || client.close_after_write) {
        return false;
    }
    const std::size_t pending = client.output.size() - client.output_offset;
    if (data.size() > kMaxPendingOutputBytes || pending > kMaxPendingOutputBytes - data.size()) {
        client.closing = true;
        return false;
    }
    client.output.append(data.data(), data.size());
    return true;
}

void WebSocketServer::queue_http_response(
    Client& client,
    std::string_view status,
    std::string_view content_type,
    std::string_view body,
    bool close_connection) {
    std::ostringstream oss;
    oss << "HTTP/1.1 " << status << "\r\n";
    if (!content_type.empty()) {
        oss << "Content-Type: " << content_type << "\r\n";
    }
    oss << "Content-Length: " << body.size() << "\r\n";
    oss << "Cache-Control: no-store\r\n";
    oss << "Connection: " << (close_connection ? "close" : "keep-alive") << "\r\n\r\n";
    oss << body;
    if (append_output(client, oss.str())) {
        client.close_after_write = close_connection;
    }
}

void WebSocketServer::process_client_input(Client& client) {
    if (client.closing) {
        return;
    }
    if (!client.handshake_done) {
        if (client.input.size() > kMaxHttpHeaderBytes) {
            queue_http_response(client, "413 Payload Too Large", "text/plain", "request too large", true);
            client.input.clear();
            return;
        }
        const std::size_t header_end = client.input.find("\r\n\r\n");
        if (header_end == std::string::npos) {
            return;
        }
        const std::string header_block = client.input.substr(0, header_end);
        const std::string leftover = client.input.substr(header_end + 4);
        client.input.clear();

        std::istringstream lines(header_block);
        std::string request_line;
        std::getline(lines, request_line);
        if (!request_line.empty() && request_line.back() == '\r') {
            request_line.pop_back();
        }
        std::istringstream rl(request_line);
        std::string method;
        std::string target;
        std::string version;
        rl >> method >> target >> version;
        if (method.empty() || target.empty()) {
            queue_http_response(client, "400 Bad Request", "text/plain", "bad request", true);
            return;
        }

        std::vector<std::pair<std::string, std::string>> headers;
        std::string line;
        while (std::getline(lines, line)) {
            if (!line.empty() && line.back() == '\r') {
                line.pop_back();
            }
            const std::size_t colon = line.find(':');
            if (colon == std::string::npos) {
                continue;
            }
            headers.emplace_back(to_lower(trim(std::string_view(line).substr(0, colon))),
                                 trim(std::string_view(line).substr(colon + 1)));
        }
        const auto header_value = [&](std::string_view name) -> std::string {
            for (const auto& [key, value] : headers) {
                if (key == name) {
                    return value;
                }
            }
            return {};
        };

        if (method != "GET") {
            queue_http_response(client, "405 Method Not Allowed", "text/plain", "GET only", true);
            return;
        }

        std::string path = target;
        const std::size_t query = path.find('?');
        if (query != std::string::npos) {
            path.erase(query);
        }

        const std::string upgrade = to_lower(header_value("upgrade"));
        const std::string ws_key = header_value("sec-websocket-key");
        if (upgrade == "websocket" || path == "/ws") {
            if (path != "/ws" || ws_key.empty()) {
                queue_http_response(client, "400 Bad Request", "text/plain", "invalid websocket endpoint", true);
                return;
            }
            if (!allow_any_origin_ && !origin_is_local(header_value("origin"))) {
                queue_http_response(client, "403 Forbidden", "text/plain", "origin not allowed", true);
                return;
            }
            const std::string accept = websocket_accept_key(ws_key);
            std::ostringstream oss;
            oss << "HTTP/1.1 101 Switching Protocols\r\n"
                << "Upgrade: websocket\r\n"
                << "Connection: Upgrade\r\n"
                << "Sec-WebSocket-Accept: " << accept << "\r\n\r\n";
            if (!append_output(client, oss.str())) {
                return;
            }
            client.handshake_done = true;
            client.parser.reset();
            client.input = leftover;
        } else {
            if (path == "/" || path == "/index.html") {
                const std::string body = load_index_file();
                if (body.empty()) {
                    queue_http_response(
                        client, "404 Not Found", "text/plain",
                        "web/index.html not found (run flightlink-web from repo or pass --web-root)", true);
                } else {
                    queue_http_response(client, "200 OK", "text/html; charset=utf-8", body, true);
                }
            } else if (path == "/favicon.ico") {
                queue_http_response(client, "204 No Content", "", "", true);
            } else {
                queue_http_response(client, "404 Not Found", "text/plain", "not found", true);
            }
            return;
        }
    }

    if (!client.input.empty()) {
        const std::string bytes = std::move(client.input);
        client.input.clear();
        const auto messages = client.parser.feed(bytes);
        for (const auto& message : messages) {
            if (message.opcode == WsOpcode::Text) {
                if (on_message_) {
                    on_message_(client.id, message.payload);
                }
            } else if (message.opcode == WsOpcode::Ping) {
                if (!append_output(client, encode_websocket_frame(WsOpcode::Pong, message.payload))) {
                    break;
                }
            } else if (message.opcode == WsOpcode::Close) {
                (void)append_output(client, encode_websocket_frame(WsOpcode::Close, message.payload));
                client.close_after_write = true;
                break;
            }
            if (client.closing) {
                break;
            }
        }
        if (client.parser.failed() && !client.closing) {
            (void)append_output(client, encode_websocket_frame(WsOpcode::Close, {}));
            client.close_after_write = true;
        }
    }
}

void WebSocketServer::read_client(Client& client) {
    std::array<char, 4096> buffer{};
    for (;;) {
        const ssize_t n = ::recv(client.fd, buffer.data(), buffer.size(), 0);
        if (n > 0) {
            client.input.append(buffer.data(), static_cast<std::size_t>(n));
            process_client_input(client);
            if (client.closing || client.close_after_write) {
                break;
            }
            continue;
        }
        if (n == 0) {
            client.closing = true;
            return;
        }
        if (errno == EINTR) {
            continue;
        }
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            return;
        }
        client.closing = true;
        return;
    }
}

void WebSocketServer::flush_client_output(Client& client) {
    while (client.output_offset < client.output.size()) {
        const ssize_t n = ::send(
            client.fd,
            client.output.data() + client.output_offset,
            client.output.size() - client.output_offset,
            MSG_NOSIGNAL);
        if (n > 0) {
            client.output_offset += static_cast<std::size_t>(n);
        } else if (n < 0 && errno == EINTR) {
            continue;
        } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            break;
        } else {
            client.closing = true;
            return;
        }
    }
    if (client.output_offset >= client.output.size()) {
        client.output.clear();
        client.output_offset = 0;
        if (client.close_after_write) {
            client.closing = true;
        }
    } else if (client.output_offset > 65536U) {
        client.output.erase(0, client.output_offset);
        client.output_offset = 0;
    }
}

void WebSocketServer::broadcast_text(std::string_view message) {
    const std::string frame = encode_websocket_frame(WsOpcode::Text, message);
    for (auto& client : clients_) {
        if (!client.handshake_done || client.close_after_write || client.closing) {
            continue;
        }
        (void)append_output(client, frame);
    }
}

void WebSocketServer::poll(int timeout_ms) {
    if (listen_fd_ < 0) {
        return;
    }

    const std::size_t existing_clients = clients_.size();
    std::vector<pollfd> fds;
    fds.reserve(existing_clients + 1);
    fds.push_back(pollfd{listen_fd_, POLLIN, 0});
    for (std::size_t i = 0; i < existing_clients; ++i) {
        const auto& client = clients_[i];
        short events = POLLIN;
        if (client.output_offset < client.output.size()) {
            events = static_cast<short>(events | POLLOUT);
        }
        fds.push_back(pollfd{client.fd, events, 0});
    }

    const int ready = ::poll(fds.data(), fds.size(), timeout_ms);
    if (ready < 0) {
        if (errno != EINTR) {
            stop();
        }
        return;
    }
    if (ready == 0) {
        return;
    }

    if ((fds[0].revents & POLLIN) != 0) {
        accept_clients();
    }

    for (std::size_t i = 0; i < existing_clients; ++i) {
        Client& client = clients_[i];
        const short revents = fds[i + 1].revents;
        if ((revents & (POLLERR | POLLNVAL)) != 0) {
            client.closing = true;
            continue;
        }
        if ((revents & (POLLIN | POLLHUP)) != 0) {
            read_client(client);
        }
        if (!client.closing) {
            if ((revents & POLLOUT) != 0 || !client.output.empty()) {
                flush_client_output(client);
            }
        }
    }

    for (auto& client : clients_) {
        if (!client.closing && client.close_after_write && client.output_offset >= client.output.size()) {
            client.closing = true;
        }
    }

    clients_.erase(
        std::remove_if(clients_.begin(), clients_.end(), [this](Client& client) {
            if (client.closing) {
                close_client_fd(client);
                return true;
            }
            return false;
        }),
        clients_.end());
}

}  // namespace flightlink::web
