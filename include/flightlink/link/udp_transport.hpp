#pragma once

#include <cstddef>
#include <cstdint>
#include <netinet/in.h>
#include <span>
#include <string_view>

#include "flightlink/link/transport.hpp"

namespace flightlink::link {

/// Non-blocking POSIX IPv4 UDP endpoint. Can be used receive-only (remote omitted)
/// or bidirectional with a configured remote endpoint.
class UdpTransport final : public ITransport {
public:
    UdpTransport() = default;
    ~UdpTransport() override;

    UdpTransport(const UdpTransport&) = delete;
    UdpTransport& operator=(const UdpTransport&) = delete;

    bool open(std::uint16_t local_port = 0,
              std::string_view remote_host = {},
              std::uint16_t remote_port = 0,
              std::string_view bind_host = "127.0.0.1");
    void close();

    [[nodiscard]] bool is_open() const noexcept { return fd_ >= 0; }
    [[nodiscard]] int fd() const noexcept { return fd_; }
    [[nodiscard]] std::uint16_t local_port() const noexcept { return local_port_; }
    [[nodiscard]] bool has_remote() const noexcept { return has_remote_; }

    bool send(std::span<const std::byte> data) override;
    std::size_t receive(std::span<std::byte> out_buffer) override;

private:
    int fd_ = -1;
    std::uint16_t local_port_ = 0;
    sockaddr_in remote_{};
    bool has_remote_ = false;
};

}  // namespace flightlink::link
