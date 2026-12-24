#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

#include "flightlink/core/jitter_stats.hpp"
#include "flightlink/hil/scenario.hpp"

namespace flightlink::hil {

struct HilAssertionResult {
    std::string name;
    bool passed = false;
    std::string detail;
};

struct HilReport {
    bool passed = false;
    std::string scenario_name;
    std::uint64_t seed = 0;
    double duration_s = 0.0;
    std::uint64_t ticks = 0;

    double rmse_gps_on_m = 0.0;
    std::uint64_t gps_on_samples = 0;
    double max_drift_gps_off_m = 0.0;
    std::uint64_t gps_off_samples = 0;

    std::uint64_t frames_sent = 0;
    std::uint64_t packets_dropped = 0;
    std::uint64_t bits_flipped = 0;
    std::uint64_t frames_decoded = 0;
    std::uint64_t bad_crc_frames = 0;
    std::uint64_t malformed_frames = 0;

    bool blackbox_requested = false;
    bool blackbox_written = false;
    std::string blackbox_path;
    std::uint64_t blackbox_frames = 0;

    core::LatencySummary loop_latency{};
    std::vector<std::string> states_visited;
    std::vector<std::string> transition_log;
    std::vector<HilAssertionResult> assertions;
};

[[nodiscard]] HilReport run_scenario(
    const Scenario& scenario,
    const std::filesystem::path& blackbox_path = {});
[[nodiscard]] std::string format_hil_report(const HilReport& report);

}  // namespace flightlink::hil
