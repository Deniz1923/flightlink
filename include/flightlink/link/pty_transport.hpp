#pragma once

#include <cstddef>
#include <span>
#include <string>

#include "flightlink/link/transport.hpp"

namespace flightlink::link {

/// Linux pseudo-terminal transport: the transport owns the PTY master side and
/// exposes the slave path for a simulated serial peer.
class PtyTransport final : public ITransport {
public:
    PtyTransport() = default;
    ~PtyTransport() override;

    PtyTransport(const PtyTransport&) = delete;
    PtyTransport& operator=(const PtyTransport&) = delete;

    bool open();
    void close();

    [[nodiscard]] bool is_open() const noexcept { return master_fd_ >= 0; }
    [[nodiscard]] int fd() const noexcept { return master_fd_; }
    [[nodiscard]] const std::string& slave_path() const noexcept { return slave_path_; }

    bool send(std::span<const std::byte> data) override;
    std::size_t receive(std::span<std::byte> out_buffer) override;

private:
    int master_fd_ = -1;
    std::string slave_path_{};
};

}  // namespace flightlink::link
