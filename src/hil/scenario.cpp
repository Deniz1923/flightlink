#include "flightlink/hil/scenario.hpp"

#include <charconv>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <unordered_set>

#include "flightlink/fcs/failsafe_fsm.hpp"

namespace flightlink::hil {

namespace {

std::string_view trim(std::string_view value) noexcept {
    const auto first = value.find_first_not_of(" \t\r\n");
    if (first == std::string_view::npos) {
        return {};
    }
    const auto last = value.find_last_not_of(" \t\r\n");
    return value.substr(first, last - first + 1);
}

void append_error(std::vector<std::string>& errors, std::size_t line, std::string_view message) {
    std::ostringstream oss;
    if (line > 0) {
        oss << "line " << line << ": ";
    }
    oss << message;
    errors.push_back(oss.str());
}

bool parse_double_value(std::string_view text, double& out) {
    double value = 0.0;
    const char* begin = text.data();
    const char* end = begin + text.size();
    const auto [ptr, ec] = std::from_chars(begin, end, value);
    if (ec != std::errc{} || ptr != end || !std::isfinite(value)) {
        return false;
    }
    out = value;
    return true;
}

bool parse_uint64_value(std::string_view text, std::uint64_t& out) {
    std::uint64_t value = 0;
    const char* begin = text.data();
    const char* end = begin + text.size();
    const auto [ptr, ec] = std::from_chars(begin, end, value);
    if (ec != std::errc{} || ptr != end) {
        return false;
    }
    out = value;
    return true;
}

bool parse_int_value(std::string_view text, int& out) {
    long long value = 0;
    const char* begin = text.data();
    const char* end = begin + text.size();
    const auto [ptr, ec] = std::from_chars(begin, end, value);
    if (ec != std::errc{} || ptr != end || value < 0 || value > 1'000'000) {
        return false;
    }
    out = static_cast<int>(value);
    return true;
}

class ScenarioParser {
public:
    ScenarioParseResult parse(std::string_view text) {
        ScenarioParseResult result{};
        Scenario scenario{};
        std::size_t line_number = 0;

        std::size_t pos = 0;
        while (pos <= text.size()) {
            const std::size_t newline = text.find('\n', pos);
            std::string_view line = (newline == std::string_view::npos)
                                        ? text.substr(pos)
                                        : text.substr(pos, newline - pos);
            ++line_number;
            const std::size_t hash = line.find('#');
            if (hash != std::string_view::npos) {
                line = line.substr(0, hash);
            }
            line = trim(line);
            if (!line.empty()) {
                handle_line(line, line_number, scenario, result.errors);
            }
            if (newline == std::string_view::npos) {
                break;
            }
            pos = newline + 1;
        }

        if (result.errors.empty()) {
            if (scenario.duration_s * static_cast<double>(scenario.tick_hz) > 10'000'000.0) {
                append_error(result.errors, 0,
                             "scenario too large: duration_s * tick_hz must be <= 10000000 ticks");
            }
        }
        if (result.errors.empty()) {
            result.scenario = std::move(scenario);
        }
        return result;
    }

private:
    std::unordered_set<std::string> seen_;

    void handle_line(
        std::string_view line,
        std::size_t line_number,
        Scenario& scenario,
        std::vector<std::string>& errors) {
        const std::size_t eq = line.find('=');
        if (eq == std::string_view::npos) {
            append_error(errors, line_number, "expected key=value");
            return;
        }
        const std::string key(trim(line.substr(0, eq)));
        const std::string value(trim(line.substr(eq + 1)));
        if (key.empty()) {
            append_error(errors, line_number, "empty key");
            return;
        }
        if (value.empty()) {
            append_error(errors, line_number, "empty value for '" + key + "'");
            return;
        }

        if (key != "assert.must_enter_state") {
            if (!seen_.insert(key).second) {
                append_error(errors, line_number, "duplicate key '" + key + "'");
                return;
            }
        }

        double d = 0.0;
        std::uint64_t u = 0;
        int i = 0;
        auto require_double = [&](double& out) {
            if (!parse_double_value(value, out)) {
                append_error(errors, line_number, "invalid number '" + value + "' for '" + key + "'");
                return false;
            }
            return true;
        };

        if (key == "name") {
            scenario.name = value;
        } else if (key == "seed") {
            if (!parse_uint64_value(value, u)) {
                append_error(errors, line_number, "invalid uint64 for 'seed'");
                return;
            }
            scenario.seed = u;
        } else if (key == "duration_s") {
            if (!require_double(d)) return;
            if (d <= 0.0 || d > 3600.0) {
                append_error(errors, line_number, "duration_s must be in (0, 3600]");
                return;
            }
            scenario.duration_s = d;
        } else if (key == "tick_hz") {
            if (!parse_int_value(value, i) || i <= 0 || i > 10000) {
                append_error(errors, line_number, "tick_hz must be an integer in [1, 10000]");
                return;
            }
            scenario.tick_hz = i;
        } else if (key == "geofence_radius_m") {
            if (!require_double(d)) return;
            if (d <= 0.0 || d > 1'000'000.0) {
                append_error(errors, line_number, "geofence_radius_m must be in (0, 1000000]");
                return;
            }
            scenario.geofence_radius_m = d;
        } else if (key == "fault.gps_deny.start_s") {
            if (!require_double(d)) return;
            if (d < 0.0 || d > 3600.0) {
                append_error(errors, line_number, "fault start time must be in [0, 3600]");
                return;
            }
            scenario.faults.gps_deny_start_s = d;
        } else if (key == "fault.gps_deny.duration_s") {
            if (!require_double(d)) return;
            if (d < 0.0 || d > 3600.0) {
                append_error(errors, line_number, "fault duration must be in [0, 3600]");
                return;
            }
            scenario.faults.gps_deny_duration_s = d;
        } else if (key == "fault.packet_loss_rate") {
            if (!require_double(d)) return;
            if (d < 0.0 || d > 1.0) {
                append_error(errors, line_number, "packet_loss_rate must be in [0, 1]");
                return;
            }
            scenario.faults.packet_loss_rate = d;
        } else if (key == "fault.bitflip_rate") {
            if (!require_double(d)) return;
            if (d < 0.0 || d > 1.0) {
                append_error(errors, line_number, "bitflip_rate must be in [0, 1]");
                return;
            }
            scenario.faults.bitflip_rate = d;
        } else if (key == "fault.link_blackout.start_s") {
            if (!require_double(d)) return;
            if (d < 0.0 || d > 3600.0) {
                append_error(errors, line_number, "fault start time must be in [0, 3600]");
                return;
            }
            scenario.faults.link_blackout_start_s = d;
        } else if (key == "fault.link_blackout.duration_s") {
            if (!require_double(d)) return;
            if (d < 0.0 || d > 3600.0) {
                append_error(errors, line_number, "fault duration must be in [0, 3600]");
                return;
            }
            scenario.faults.link_blackout_duration_s = d;
        } else if (key == "fault.wind_gust.start_s") {
            if (!require_double(d)) return;
            if (d < 0.0 || d > 3600.0) {
                append_error(errors, line_number, "fault start time must be in [0, 3600]");
                return;
            }
            scenario.faults.wind_gust_start_s = d;
        } else if (key == "fault.wind_gust.duration_s") {
            if (!require_double(d)) return;
            if (d < 0.0 || d > 3600.0) {
                append_error(errors, line_number, "fault duration must be in [0, 3600]");
                return;
            }
            scenario.faults.wind_gust_duration_s = d;
        } else if (key == "fault.wind_gust.mps") {
            if (!require_double(d)) return;
            if (d < 0.0 || d > 1000.0) {
                append_error(errors, line_number, "wind_gust.mps must be in [0, 1000]");
                return;
            }
            scenario.faults.wind_gust_mps = d;
        } else if (key == "assert.max_ekf_rmse_gps_on_m") {
            if (!require_double(d)) return;
            if (d < 0.0 || d > 1'000'000.0) {
                append_error(errors, line_number, "assertion threshold must be in [0, 1000000]");
                return;
            }
            scenario.assertions.max_ekf_rmse_gps_on_m = d;
        } else if (key == "assert.max_ekf_drift_gps_off_m") {
            if (!require_double(d)) return;
            if (d < 0.0 || d > 1'000'000.0) {
                append_error(errors, line_number, "assertion threshold must be in [0, 1000000]");
                return;
            }
            scenario.assertions.max_ekf_drift_gps_off_m = d;
        } else if (key == "assert.max_loop_p99_us") {
            if (!require_double(d)) return;
            if (d < 0.0 || d > 1'000'000'000.0) {
                append_error(errors, line_number, "assertion threshold must be in [0, 1000000000]");
                return;
            }
            scenario.assertions.max_loop_p99_us = d;
        } else if (key == "assert.must_enter_state") {
            fcs::FlightState parsed_state{};
            if (!fcs::flight_state_from_string(value, parsed_state)) {
                append_error(errors, line_number, "unknown flight state '" + value + "'");
                return;
            }
            scenario.assertions.must_enter_states.push_back(value);
        } else {
            append_error(errors, line_number, "unknown key '" + key + "'");
        }
    }
};

}  // namespace

ScenarioParseResult parse_scenario_text(std::string_view text) {
    ScenarioParser parser;
    return parser.parse(text);
}

ScenarioParseResult load_scenario(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in.is_open()) {
        ScenarioParseResult result{};
        result.errors.push_back("cannot open scenario file: " + path.string());
        return result;
    }
    std::ostringstream buffer;
    buffer << in.rdbuf();
    auto result = parse_scenario_text(buffer.str());
    if (!result.ok()) {
        std::vector<std::string> prefixed;
        prefixed.reserve(result.errors.size());
        for (const auto& error : result.errors) {
            prefixed.push_back(path.string() + ": " + error);
        }
        result.errors = std::move(prefixed);
    }
    return result;
}

}  // namespace flightlink::hil
