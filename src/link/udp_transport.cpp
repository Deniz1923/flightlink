#ifndef _DEFAULT_SOURCE
#define _DEFAULT_SOURCE 1
#endif

#include "flightlink/link/udp_transport.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <netdb.h>
#include <string>
#include <sys/socket.h>
#include <unistd.h>

namespace flightlink::link {

namespace {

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

}  // namespace

UdpTransport::~UdpTransport() {
    close();
}

bool UdpTransport::open(
    std::uint16_t local_port,
    std::string_view remote_host,
    std::uint16_t remote_port) {
    close();
    has_remote_ = false;
    local_port_ = 0;

    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        return false;
    }
    if (!set_nonblocking(fd)) {
        ::close(fd);
        return false;
    }
    set_cloexec(fd);

    int reuse = 1;
    (void)::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_addr.s_addr = htonl(INADDR_ANY);
    local.sin_port = htons(local_port);
    if (::bind(fd, reinterpret_cast<const sockaddr*>(&local), sizeof(local)) != 0) {
        ::close(fd);
        return false;
    }

    sockaddr_in bound{};
    socklen_t bound_len = sizeof(bound);
    if (::getsockname(fd, reinterpret_cast<sockaddr*>(&bound), &bound_len) != 0) {
        ::close(fd);
        return false;
    }
    local_port_ = ntohs(bound.sin_port);

    if (!remote_host.empty() && remote_port != 0) {
        addrinfo hints{};
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_DGRAM;
        addrinfo* result = nullptr;
        const std::string host(remote_host);
        const std::string port = std::to_string(remote_port);
        if (::getaddrinfo(host.c_str(), port.c_str(), &hints, &result) != 0 || result == nullptr) {
            ::close(fd);
            return false;
        }
        std::memcpy(&remote_, result->ai_addr, sizeof(remote_));
        has_remote_ = true;
        ::freeaddrinfo(result);
    }

    fd_ = fd;
    return true;
}

void UdpTransport::close() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    has_remote_ = false;
    local_port_ = 0;
}

bool UdpTransport::send(std::span<const std::byte> data) {
    if (fd_ < 0 || !has_remote_ || data.empty()) {
        return false;
    }
    const ssize_t sent = ::sendto(
        fd_,
        data.data(),
        data.size(),
        MSG_NOSIGNAL,
        reinterpret_cast<const sockaddr*>(&remote_),
        sizeof(remote_));
    return sent == static_cast<ssize_t>(data.size());
}

std::size_t UdpTransport::receive(std::span<std::byte> out_buffer) {
    if (fd_ < 0 || out_buffer.empty()) {
        return 0;
    }
    const ssize_t received = ::recvfrom(
        fd_,
        out_buffer.data(),
        out_buffer.size(),
        0,
        nullptr,
        nullptr);
    if (received <= 0) {
        return 0;
    }
    return static_cast<std::size_t>(received);
}

}  // namespace flightlink::link
