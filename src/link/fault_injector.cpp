#include "flightlink/link/fault_injector.hpp"

namespace flightlink::link {

FaultInjector::FaultInjector(FaultConfig config)
    : config_(config), rng_(config.seed) {}

bool FaultInjector::process(std::vector<std::byte>& packet) {
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    if (config_.drop_rate > 0.0 && unit(rng_) < config_.drop_rate) {
        ++dropped_packets_;
        return false;
    }

    if (config_.bitflip_rate > 0.0) {
        for (std::byte& b : packet) {
            auto val = std::to_integer<std::uint8_t>(b);
            for (unsigned bit = 0; bit < 8U; ++bit) {
                if (unit(rng_) < config_.bitflip_rate) {
                    val ^= static_cast<std::uint8_t>(1U << bit);
                    ++flipped_bits_;
                }
            }
            b = static_cast<std::byte>(val);
        }
    }
    return true;
}

}  // namespace flightlink::link
