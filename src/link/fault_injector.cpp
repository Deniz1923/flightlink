#include "flightlink/link/fault_injector.hpp"

#include <algorithm>
#include <cmath>

namespace flightlink::link {

namespace {

constexpr double clamp_unit(double value) noexcept {
    return std::clamp(value, 0.0, 1.0);
}

}  // namespace

FaultInjector::FaultInjector(FaultConfig config)
    : config_(config), rng_(config.seed) {}

bool FaultInjector::process(std::vector<std::byte>& packet) {
    return process(std::span<std::byte>(packet));
}

bool FaultInjector::process(std::span<std::byte> packet) {
    return inject(packet).delivered;
}

void FaultInjector::set_rates(double drop_rate, double bitflip_rate) noexcept {
    config_.drop_rate = clamp_unit(drop_rate);
    config_.bitflip_rate = clamp_unit(bitflip_rate);
}

InjectionOutcome FaultInjector::inject(std::span<std::byte> packet) {
    InjectionOutcome outcome{};

    if (clamp_unit(config_.drop_rate) > 0.0 && unit_(rng_) < clamp_unit(config_.drop_rate)) {
        ++dropped_packets_;
        outcome.delivered = false;
        return outcome;
    }

    if (clamp_unit(config_.duplicate_rate) > 0.0 && unit_(rng_) < clamp_unit(config_.duplicate_rate)) {
        ++duplicated_packets_;
        outcome.duplicate = true;
    }

    if (clamp_unit(config_.reorder_rate) > 0.0 && unit_(rng_) < clamp_unit(config_.reorder_rate)) {
        ++reordered_packets_;
        outcome.reordered = true;
    }

    double delay_ms = std::max(0.0, config_.base_latency_ms);
    if (config_.jitter_ms > 0.0) {
        delay_ms += config_.jitter_ms * unit_(rng_);
    }
    if (outcome.reordered) {
        delay_ms += 50.0;
    }
    outcome.delay_us = static_cast<std::uint64_t>(std::llround(delay_ms * 1000.0));

    if (config_.bitflip_rate > 0.0) {
        const double rate = clamp_unit(config_.bitflip_rate);
        for (std::byte& b : packet) {
            auto val = std::to_integer<std::uint8_t>(b);
            for (unsigned bit = 0; bit < 8U; ++bit) {
                if (unit_(rng_) < rate) {
                    val ^= static_cast<std::uint8_t>(1U << bit);
                    ++flipped_bits_;
                    ++outcome.bits_flipped;
                }
            }
            b = static_cast<std::byte>(val);
        }
    }

    return outcome;
}

}  // namespace flightlink::link
