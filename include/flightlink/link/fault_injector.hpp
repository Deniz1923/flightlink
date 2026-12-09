#pragma once

#include <cstddef>
#include <cstdint>
#include <random>
#include <vector>

namespace flightlink::link {

struct FaultConfig {
    std::uint64_t seed = 42;
    double drop_rate = 0.0;
    double bitflip_rate = 0.0;
};

/// Deterministic fault injector for HIL testing (packet drops and bit-flips).
class FaultInjector {
public:
    explicit FaultInjector(FaultConfig config);

    /// Returns false if packet is dropped; otherwise mutates `packet` in place according to bitflip_rate.
    bool process(std::vector<std::byte>& packet);

    [[nodiscard]] std::uint64_t dropped_packets() const noexcept { return dropped_packets_; }
    [[nodiscard]] std::uint64_t flipped_bits() const noexcept { return flipped_bits_; }

private:
    FaultConfig config_;
    std::mt19937_64 rng_;
    std::uint64_t dropped_packets_ = 0;
    std::uint64_t flipped_bits_ = 0;
};

}  // namespace flightlink::link
