#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace flightlink::core {

struct LatencySummary {
    std::uint64_t count = 0;
    std::uint64_t min_us = 0;
    std::uint64_t p50_us = 0;
    std::uint64_t p95_us = 0;
    std::uint64_t p99_us = 0;
    std::uint64_t max_us = 0;
};

class JitterStats {
public:
    void reserve(std::size_t expected_samples);
    void record_us(std::uint64_t sample_us);
    [[nodiscard]] LatencySummary summarize() const;

private:
    std::vector<std::uint64_t> samples_us_;
};

}  // namespace flightlink::core
