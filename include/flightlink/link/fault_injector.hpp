#pragma once

#include <cstddef>
#include <cstdint>
#include <random>
#include <span>
#include <vector>

namespace flightlink::link {

struct FaultConfig {
    std::uint64_t seed = 42;
    double drop_rate = 0.0;
    double bitflip_rate = 0.0;
    double duplicate_rate = 0.0;
    double reorder_rate = 0.0;
    double base_latency_ms = 0.0;
    double jitter_ms = 0.0;
};

struct InjectionOutcome {
    bool delivered = true;
    bool duplicate = false;
    bool reordered = false;
    std::uint64_t delay_us = 0;
    std::uint64_t bits_flipped = 0;
};

/// Deterministic fault injector for HIL testing: packet drops, bit-flips,
/// duplication, reordering (modelled as extra delay) and latency jitter.
class FaultInjector {
public:
    explicit FaultInjector(FaultConfig config);

    /// Returns false if packet is dropped; otherwise mutates `packet` in place according to bitflip_rate.
    bool process(std::vector<std::byte>& packet);

    /// Byte-buffer overload without heap ownership requirements.
    bool process(std::span<std::byte> packet);

    /// Update drop/bit-flip rates without resetting the PRNG stream or counters.
    void set_rates(double drop_rate, double bitflip_rate) noexcept;

    /// Detailed injection result used by the HIL runner and tests.
    /// Mutates `packet` in place on bit-flips; caller decides how to apply delay/duplicate/reorder.
    InjectionOutcome inject(std::span<std::byte> packet);

    [[nodiscard]] std::uint64_t dropped_packets() const noexcept { return dropped_packets_; }
    [[nodiscard]] std::uint64_t flipped_bits() const noexcept { return flipped_bits_; }
    [[nodiscard]] std::uint64_t duplicated_packets() const noexcept { return duplicated_packets_; }
    [[nodiscard]] std::uint64_t reordered_packets() const noexcept { return reordered_packets_; }

private:
    FaultConfig config_;
    std::mt19937_64 rng_;
    std::uniform_real_distribution<double> unit_{0.0, 1.0};
    std::uint64_t dropped_packets_ = 0;
    std::uint64_t flipped_bits_ = 0;
    std::uint64_t duplicated_packets_ = 0;
    std::uint64_t reordered_packets_ = 0;
};

}  // namespace flightlink::link
