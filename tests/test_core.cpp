#include <cstdint>
#include <iostream>

#include "check.hpp"
#include "flightlink/core/jitter_stats.hpp"

int main() {
    using namespace flightlink::core;

    JitterStats stats;
    const auto empty = stats.summarize();
    CHECK(empty.count == 0);
    CHECK(empty.p50_us == 0 && empty.p99_us == 0 && empty.max_us == 0);

    stats.reserve(5);
    for (std::uint64_t v : {50ULL, 10ULL, 40ULL, 20ULL, 30ULL}) {
        stats.record_us(v);
    }
    const auto summary = stats.summarize();
    CHECK(summary.count == 5);
    CHECK(summary.min_us == 10);
    CHECK(summary.p50_us == 30);
    CHECK(summary.p95_us == 48);
    CHECK(summary.p99_us == 50);
    CHECK(summary.max_us == 50);

    JitterStats single;
    single.record_us(7);
    const auto one = single.summarize();
    CHECK(one.count == 1 && one.min_us == 7 && one.p50_us == 7 && one.p95_us == 7 && one.p99_us == 7 &&
          one.max_us == 7);

    std::cout << "[PASS] core.jitter (empty/single/interpolated percentiles)\n";
    return 0;
}
