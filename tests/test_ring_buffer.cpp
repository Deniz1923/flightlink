#include <cstdint>
#include <iostream>
#include <thread>

#include "check.hpp"
#include "flightlink/core/ring_buffer.hpp"

int main() {
    flightlink::core::RingBuffer<std::uint64_t, 64> rb;
    CHECK(rb.empty());
    CHECK(rb.max_items() == 63);

    // Bounded capacity check (63 usable slots in 64-entry ring).
    for (std::uint64_t i = 0; i < 63; ++i) {
        CHECK(rb.push(i));
    }
    CHECK(!rb.push(999));
    CHECK(rb.approx_size() == 63);

    for (std::uint64_t i = 0; i < 63; ++i) {
        auto v = rb.pop();
        CHECK(v.has_value() && *v == i);
    }
    CHECK(!rb.pop().has_value());
    CHECK(rb.empty());

    // Wrap-around FIFO behavior.
    for (std::uint64_t i = 0; i < 40; ++i) {
        CHECK(rb.push(i));
    }
    for (std::uint64_t i = 0; i < 30; ++i) {
        CHECK(rb.pop().has_value());
    }
    for (std::uint64_t i = 40; i < 70; ++i) {
        CHECK(rb.push(i));
    }
    for (std::uint64_t i = 30; i < 70; ++i) {
        auto v = rb.pop();
        CHECK(v.has_value() && *v == i);
    }
    CHECK(rb.empty());

    // Real SPSC concurrent stress test (verifies acquire/release under TSan).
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
            CHECK(*v == expected);
            ++expected;
        } else {
            std::this_thread::yield();
        }
    }

    std::cout << "[PASS] core.ring_buffer (capacity, wrap-around, " << kCount
              << " concurrent SPSC items)\n";
    return 0;
}
