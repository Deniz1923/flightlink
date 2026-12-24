#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace flightlink::hil {

struct ScenarioFaults {
    std::optional<double> gps_deny_start_s;
    double gps_deny_duration_s = 0.0;
    double packet_loss_rate = 0.0;
    double bitflip_rate = 0.0;
    std::optional<double> link_blackout_start_s;
    double link_blackout_duration_s = 0.0;
    std::optional<double> wind_gust_start_s;
    double wind_gust_duration_s = 0.0;
    double wind_gust_mps = 0.0;
};

struct ScenarioAssertions {
    std::optional<double> max_ekf_rmse_gps_on_m;
    std::optional<double> max_ekf_drift_gps_off_m;
    std::vector<std::string> must_enter_states;
    std::optional<double> max_loop_p99_us;
};

struct Scenario {
    std::string name = "unnamed";
    std::uint64_t seed = 42;
    double duration_s = 30.0;
    int tick_hz = 100;
    double geofence_radius_m = 250.0;
    ScenarioFaults faults{};
    ScenarioAssertions assertions{};
};

struct ScenarioParseResult {
    std::optional<Scenario> scenario;
    std::vector<std::string> errors;

    [[nodiscard]] bool ok() const noexcept { return scenario.has_value() && errors.empty(); }
};

[[nodiscard]] ScenarioParseResult parse_scenario_text(std::string_view text);
[[nodiscard]] ScenarioParseResult load_scenario(const std::filesystem::path& path);

}  // namespace flightlink::hil
