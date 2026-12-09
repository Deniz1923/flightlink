#include "flightlink/core/jitter_stats.hpp"

#include <algorithm>

namespace flightlink::core {

void JitterStats::reserve(std::size_t expected_samples) {
    samples_us_.reserve(expected_samples);
}

void JitterStats::record_us(std::uint64_t sample_us) {
    samples_us_.push_back(sample_us);
}

LatencySummary JitterStats::summarize() const {
    if (samples_us_.empty()) {
        return {};
    }
    std::vector<std::uint64_t> sorted = samples_us_;
    std::sort(sorted.begin(), sorted.end());

    auto percentile = [&](double p) -> std::uint64_t {
        const double idx = p * static_cast<double>(sorted.size() - 1);
        return sorted[static_cast<std::size_t>(idx)];
    };

    return LatencySummary{
        .count = static_cast<std::uint64_t>(sorted.size()),
        .min_us = sorted.front(),
        .p50_us = percentile(0.50),
        .p95_us = percentile(0.95),
        .p99_us = percentile(0.99),
        .max_us = sorted.back(),
    };
}

}  // namespace flightlink::core
