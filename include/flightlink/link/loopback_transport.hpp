#pragma once

#include <algorithm>
#include <cstddef>
#include <deque>
#include <span>

#include "flightlink/link/transport.hpp"

namespace flightlink::link {

/// Deterministic in-memory byte-stream transport useful for tests and sims.
class LoopbackTransport final : public ITransport {
public:
    bool send(std::span<const std::byte> data) override {
        queue_.insert(queue_.end(), data.begin(), data.end());
        return true;
    }

    std::size_t receive(std::span<std::byte> out_buffer) override {
        const std::size_t count = std::min(out_buffer.size(), queue_.size());
        for (std::size_t i = 0; i < count; ++i) {
            out_buffer[i] = queue_.front();
            queue_.pop_front();
        }
        return count;
    }

    [[nodiscard]] std::size_t pending() const noexcept { return queue_.size(); }
    void clear() noexcept { queue_.clear(); }

private:
    std::deque<std::byte> queue_;
};

}  // namespace flightlink::link
