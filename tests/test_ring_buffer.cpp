#include <cassert>
#include <cstdint>
#include <iostream>
#include <thread>

#include "flightlink/core/ring_buffer.hpp"

int main() {
    flightlink::core::RingBuffer<std::uint64_t, 64> rb;
    assert(rb.empty());

    // Bounded capacity check (63 usable slots in 64-entry ring)
    for (std::uint64_t i = 0; i < 63; ++i) {
        assert(rb.push(i));
    }
    assert(!rb.push(999));

    for (std::uint64_t i = 0; i < 63; ++i) {
        auto v = rb.pop();
        assert(v.has_value() && *v == i);
    }
    assert(!rb.pop().has_value());

    // Real SPSC concurrent stress test (verifies acquire/release under TSan)
    constexpr std::uint64_t kCount = 50'000;
    std::jthread producer([&]() {
        for (std::uint64_t i = 1; i <= kCount; ++i) {
            while (!rb.push(i)) {
                std::this_thread::yield();
            }
        }
    });

    std::uint64_t expected = 1;
    while (expected <= kCount) {
        if (auto v = rb.pop(); v.has_value()) {
            assert(*v == expected);
            ++expected;
        } else {
            std::this_thread::yield();
        }
    }

    std::cout << "[PASS] core.ring_buffer (" << kCount << " concurrent SPSC items)\n";
    return 0;
}
