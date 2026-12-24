#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <poll.h>
#include <string>

#include "check.hpp"
#include "flightlink/link/loopback_transport.hpp"
#include "flightlink/link/pty_transport.hpp"
#include "flightlink/link/udp_transport.hpp"

#if defined(__linux__)
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>
#endif

namespace {

using namespace flightlink::link;

std::span<const std::byte> as_bytes(std::string_view s) {
    return {reinterpret_cast<const std::byte*>(s.data()), s.size()};
}

void test_loopback() {
    LoopbackTransport transport;
    const std::string message = "flightlink-loopback";
    CHECK(transport.send(as_bytes(message)));
    CHECK(transport.pending() == message.size());

    std::array<std::byte, 8> head{};
    const std::size_t first = transport.receive(head);
    CHECK(first == head.size());
    CHECK(std::memcmp(head.data(), message.data(), first) == 0);
    CHECK(transport.pending() == message.size() - first);

    std::array<std::byte, 64> rest{};
    const std::size_t second = transport.receive(rest);
    CHECK(second == message.size() - first);
    CHECK(std::memcmp(rest.data(), message.data() + first, second) == 0);
    CHECK(transport.receive(rest) == 0);
}

void test_udp_loopback() {
    UdpTransport receiver;
    CHECK(receiver.open(0));
    CHECK(receiver.is_open());
    const auto port = receiver.local_port();
    CHECK(port != 0);

    UdpTransport sender;
    CHECK(sender.open(0, "127.0.0.1", port));
    CHECK(sender.local_port() != 0);

    const std::string message = "udp-flightlink-packet";
    CHECK(sender.send(as_bytes(message)));

    std::array<std::byte, 128> buffer{};
    std::size_t received = 0;
    for (int attempt = 0; attempt < 50 && received == 0; ++attempt) {
        received = receiver.receive(buffer);
        if (received == 0) {
            poll(nullptr, 0, 1);
        }
    }
    CHECK(received == message.size());
    CHECK(std::memcmp(buffer.data(), message.data(), received) == 0);

    // Receiver has no configured remote endpoint.
    CHECK(!receiver.send(as_bytes("nope")));
    // Nonblocking empty read returns 0.
    CHECK(receiver.receive(buffer) == 0);
    CHECK(!sender.send({}));
}

#if defined(__linux__)
void test_pty_loopback() {
    PtyTransport pty;
    CHECK(pty.open());
    CHECK(pty.is_open());
    CHECK(!pty.slave_path().empty());

    const int slave_fd = ::open(pty.slave_path().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    CHECK(slave_fd >= 0);

    const std::string tx = "pty-to-slave";
    CHECK(pty.send(as_bytes(tx)));
    std::array<char, 128> buffer{};
    const auto readable = [&](int fd) {
        pollfd pfd{};
        pfd.fd = fd;
        pfd.events = POLLIN;
        return ::poll(&pfd, 1, 500) > 0;
    };
    CHECK(readable(slave_fd));
    const ssize_t n = ::read(slave_fd, buffer.data(), buffer.size());
    CHECK(n == static_cast<ssize_t>(tx.size()));
    CHECK(std::string(buffer.data(), static_cast<std::size_t>(n)) == tx);

    const std::string rx = "slave-to-pty";
    const ssize_t written = ::write(slave_fd, rx.data(), rx.size());
    CHECK(written == static_cast<ssize_t>(rx.size()));
    CHECK(readable(pty.fd()));
    std::array<std::byte, 128> in{};
    const std::size_t got = pty.receive(in);
    CHECK(got == rx.size());
    CHECK(std::memcmp(in.data(), rx.data(), got) == 0);

    ::close(slave_fd);
    pty.close();
    CHECK(!pty.is_open());
}
#endif

}  // namespace

int main() {
    test_loopback();
    test_udp_loopback();
#if defined(__linux__)
    test_pty_loopback();
    std::cout << "[PASS] link.transport (loopback, UDP, PTY loopback)\n";
#else
    std::cout << "[PASS] link.transport (loopback, UDP; PTY skipped on non-Linux)\n";
#endif
    return 0;
}
