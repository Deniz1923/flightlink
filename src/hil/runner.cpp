#include "flightlink/hil/runner.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <locale>
#include <sstream>

#include "flightlink/fcs/failsafe_fsm.hpp"
#include "flightlink/link/fault_injector.hpp"
#include "flightlink/link/frame.hpp"
#include "flightlink/link/messages.hpp"
#include "flightlink/recorder/blackbox.hpp"
#include "flightlink/sim/flight_simulator.hpp"

namespace flightlink::hil {

namespace {

std::string format_detail_double(double actual, double limit, const char* unit) {
    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss << std::fixed << std::setprecision(3) << "actual=" << actual << " " << unit << ", limit=" << limit
        << " " << unit;
    return oss.str();
}

}  // namespace

HilReport run_scenario(const Scenario& scenario, const std::filesystem::path& blackbox_path) {
    using namespace flightlink;

    HilReport report{};
    report.scenario_name = scenario.name;
    report.seed = scenario.seed;
    report.duration_s = scenario.duration_s;

    if (!std::isfinite(scenario.duration_s) || scenario.duration_s <= 0.0 || scenario.tick_hz <= 0 ||
        scenario.duration_s * static_cast<double>(scenario.tick_hz) > 10'000'000.0) {
        report.assertions.push_back(
            HilAssertionResult{"valid_scenario", false, "duration_s/tick_hz outside supported bounds"});
        report.passed = false;
        return report;
    }

    sim::FlightSimulatorConfig sim_config{};
    sim_config.seed = scenario.seed;
    sim_config.geofence_radius_m = scenario.geofence_radius_m;
    sim::FlightSimulator simulator(sim_config);

    link::FaultConfig fault_config{};
    fault_config.seed = scenario.seed;
    fault_config.drop_rate = scenario.faults.packet_loss_rate;
    fault_config.bitflip_rate = scenario.faults.bitflip_rate;
    link::FaultInjector fault_injector(fault_config);

    recorder::BlackboxRecorder recorder;
    const bool record_blackbox = !blackbox_path.empty();
    bool blackbox_opened = false;
    if (record_blackbox) {
        report.blackbox_requested = true;
        report.blackbox_path = blackbox_path.string();
        blackbox_opened = recorder.open_write(blackbox_path, 0);
    }

    const double dt_s = 1.0 / static_cast<double>(scenario.tick_hz);
    const std::uint64_t ticks =
        static_cast<std::uint64_t>(std::llround(scenario.duration_s * static_cast<double>(scenario.tick_hz)));
    report.ticks = ticks;
    report.frames_sent = ticks;

    core::JitterStats jitter;
    jitter.reserve(static_cast<std::size_t>(ticks));
    link::FrameDecoder decoder;
    std::array<std::byte, link::kMaxFrameBytes> wire{};

    const auto state_name = [](fcs::FlightState state) { return std::string(fcs::to_string(state)); };
    auto previous_state = simulator.fsm_state();
    report.states_visited.push_back(state_name(previous_state));
    {
        std::ostringstream oss;
        oss.imbue(std::locale::classic());
        oss << "t=0.000s " << fcs::to_string(previous_state);
        report.transition_log.push_back(oss.str());
    }

    bool arm_sent = false;
    bool mission_sent = false;
    bool gps_deny_triggered = false;
    bool wind_gust_triggered = false;
    bool finite_ok = true;

    double squared_error_gps_on = 0.0;
    std::uint64_t gps_on_samples = 0;
    double max_drift_gps_off = 0.0;
    std::uint64_t gps_off_samples = 0;
    std::uint16_t sequence = 0;

    for (std::uint64_t tick = 0; tick < ticks; ++tick) {
        const TimestampNs now_ns = static_cast<TimestampNs>(
            std::llround(static_cast<double>(tick) * dt_s * 1.0e9));
        const double now_s = static_cast<double>(now_ns) * 1.0e-9;

        const bool link_blackout =
            scenario.faults.link_blackout_start_s.has_value() &&
            now_s >= *scenario.faults.link_blackout_start_s &&
            now_s < *scenario.faults.link_blackout_start_s + scenario.faults.link_blackout_duration_s &&
            scenario.faults.link_blackout_duration_s > 0.0;
        if (!link_blackout) {
            simulator.note_gcs_heartbeat(now_ns);
        }

        if (scenario.faults.gps_deny_start_s.has_value() && !gps_deny_triggered &&
            now_s >= *scenario.faults.gps_deny_start_s) {
            simulator.request_gps_deny(now_ns, scenario.faults.gps_deny_duration_s);
            gps_deny_triggered = true;
        }
        if (scenario.faults.wind_gust_start_s.has_value() && !wind_gust_triggered &&
            now_s >= *scenario.faults.wind_gust_start_s) {
            simulator.request_wind_gust(
                now_ns,
                Vec3{scenario.faults.wind_gust_mps, 0.0, 0.0},
                scenario.faults.wind_gust_duration_s);
            wind_gust_triggered = true;
        }

        if (!arm_sent && now_s >= 0.1) {
            simulator.request_arm();
            arm_sent = true;
        }
        if (!mission_sent && now_s >= 0.2) {
            simulator.request_start_mission();
            mission_sent = true;
        }

        const auto tick_start = std::chrono::steady_clock::now();

        simulator.step(now_ns, dt_s);

        const link::Frame telemetry_frame = link::encode_nav_telemetry(simulator.nav_telemetry(), sequence);
        ++sequence;

        if (record_blackbox && blackbox_opened && recorder.is_open()) {
            (void)recorder.append(telemetry_frame);
        }

        const auto encoded = link::encode_frame(telemetry_frame, wire);
        if (encoded.has_value()) {
            const std::span<std::byte> wire_span(wire.data(), *encoded);
            const link::InjectionOutcome outcome = fault_injector.inject(wire_span);
            if (outcome.delivered) {
                decoder.feed(
                    std::span<const std::byte>(wire_span.data(), wire_span.size()),
                    [](const link::Frame&) {});
            }
        }

        const auto tick_end = std::chrono::steady_clock::now();
        const auto elapsed_us =
            std::chrono::duration_cast<std::chrono::microseconds>(tick_end - tick_start).count();
        jitter.record_us(elapsed_us > 0 ? static_cast<std::uint64_t>(elapsed_us) : 0ULL);

        const fcs::FlightState current_state = simulator.fsm_state();
        if (current_state != previous_state) {
            const std::string current_name = state_name(current_state);
            if (std::find(report.states_visited.begin(), report.states_visited.end(), current_name) ==
                report.states_visited.end()) {
                report.states_visited.push_back(current_name);
            }
            std::ostringstream oss;
            oss.imbue(std::locale::classic());
            oss << std::fixed << std::setprecision(3) << "t=" << now_s << "s "
                << fcs::to_string(previous_state) << " -> " << fcs::to_string(current_state);
            report.transition_log.push_back(oss.str());
            previous_state = current_state;
        }

        const Vec3 truth_pos = simulator.truth().position_m;
        const Vec3 ekf_pos = simulator.nav_telemetry().ekf_pos;
        const double error = norm(ekf_pos - truth_pos);
        if (!std::isfinite(error) || !std::isfinite(truth_pos.x) || !std::isfinite(truth_pos.y) ||
            !std::isfinite(truth_pos.z) || !std::isfinite(ekf_pos.x) || !std::isfinite(ekf_pos.y) ||
            !std::isfinite(ekf_pos.z)) {
            finite_ok = false;
        } else if (simulator.last_sensor().has_gps_fix) {
            squared_error_gps_on += error * error;
            ++gps_on_samples;
        } else {
            max_drift_gps_off = std::max(max_drift_gps_off, error);
            ++gps_off_samples;
        }
    }

    if (record_blackbox) {
        if (blackbox_opened) {
            recorder.close();
            report.blackbox_written = true;
            report.blackbox_frames = recorder.frames_written();
        }
    }

    report.gps_on_samples = gps_on_samples;
    report.gps_off_samples = gps_off_samples;
    report.rmse_gps_on_m = gps_on_samples > 0
                               ? std::sqrt(squared_error_gps_on / static_cast<double>(gps_on_samples))
                               : 0.0;
    report.max_drift_gps_off_m = max_drift_gps_off;
    report.packets_dropped = fault_injector.dropped_packets();
    report.bits_flipped = fault_injector.flipped_bits();
    report.frames_decoded = decoder.decoded_count();
    report.bad_crc_frames = decoder.bad_crc_count();
    report.malformed_frames = decoder.malformed_count();
    report.loop_latency = jitter.summarize();

    const auto add_assertion = [&](std::string name, bool passed, std::string detail) {
        report.assertions.push_back(HilAssertionResult{std::move(name), passed, std::move(detail)});
    };

    add_assertion("simulation_finite", finite_ok,
                  finite_ok ? "all simulated states finite" : "non-finite state detected");
    if (report.blackbox_requested) {
        add_assertion("blackbox_output", report.blackbox_written,
                      report.blackbox_written
                          ? "wrote " + std::to_string(report.blackbox_frames) + " frames to " +
                                report.blackbox_path
                          : "failed to open " + report.blackbox_path);
    }

    if (scenario.assertions.max_ekf_rmse_gps_on_m.has_value()) {
        const double limit = *scenario.assertions.max_ekf_rmse_gps_on_m;
        const bool passed = gps_on_samples > 0 && report.rmse_gps_on_m <= limit;
        add_assertion("max_ekf_rmse_gps_on_m", passed,
                      gps_on_samples > 0
                          ? format_detail_double(report.rmse_gps_on_m, limit, "m")
                          : "no GPS-on samples collected");
    }
    if (scenario.assertions.max_ekf_drift_gps_off_m.has_value()) {
        const double limit = *scenario.assertions.max_ekf_drift_gps_off_m;
        const bool passed = gps_off_samples > 0 && report.max_drift_gps_off_m <= limit;
        add_assertion("max_ekf_drift_gps_off_m", passed,
                      gps_off_samples > 0
                          ? format_detail_double(report.max_drift_gps_off_m, limit, "m")
                          : "no GPS-denied samples collected");
    }
    for (const auto& required_state : scenario.assertions.must_enter_states) {
        const bool visited = std::find(report.states_visited.begin(), report.states_visited.end(), required_state) !=
                             report.states_visited.end();
        add_assertion("must_enter_state:" + required_state, visited,
                      visited ? "state entered" : "state not entered during scenario");
    }
    if (scenario.assertions.max_loop_p99_us.has_value()) {
        const double limit = *scenario.assertions.max_loop_p99_us;
        const double actual = static_cast<double>(report.loop_latency.p99_us);
        add_assertion("max_loop_p99_us", actual <= limit,
                      format_detail_double(actual, limit, "us"));
    }

    report.passed = finite_ok;
    for (const auto& assertion : report.assertions) {
        if (!assertion.passed) {
            report.passed = false;
        }
    }
    return report;
}

std::string format_hil_report(const HilReport& report) {
    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss << std::fixed << std::setprecision(3);
    oss << "=== flightlink HIL report ===\n";
    oss << "scenario: " << report.scenario_name << "\n";
    oss << "seed: " << report.seed << " | duration: " << report.duration_s << " s | ticks: " << report.ticks
        << "\n";
    oss << "EKF RMSE (GPS on): " << report.rmse_gps_on_m << " m (" << report.gps_on_samples << " samples)\n";
    oss << "EKF max drift (GPS off): " << report.max_drift_gps_off_m << " m (" << report.gps_off_samples
        << " samples)\n";
    oss << "Link: sent=" << report.frames_sent << " dropped=" << report.packets_dropped
        << " bit_flips=" << report.bits_flipped << " decoded=" << report.frames_decoded
        << " bad_crc=" << report.bad_crc_frames << " malformed=" << report.malformed_frames << "\n";
    if (report.blackbox_requested) {
        oss << "Blackbox: " << (report.blackbox_written ? "written " : "FAILED ") << report.blackbox_path
            << " (" << report.blackbox_frames << " frames)\n";
    }
    oss << "Loop latency: p50=" << report.loop_latency.p50_us << " us, p95=" << report.loop_latency.p95_us
        << " us, p99=" << report.loop_latency.p99_us << " us, max=" << report.loop_latency.max_us << " us\n";
    oss << "FSM states visited:";
    for (const auto& state : report.states_visited) {
        oss << " " << state;
    }
    oss << "\nFSM transition log:\n";
    for (const auto& transition : report.transition_log) {
        oss << "  " << transition << "\n";
    }
    oss << "Assertions:\n";
    for (const auto& assertion : report.assertions) {
        oss << "  [" << (assertion.passed ? "PASS" : "FAIL") << "] " << assertion.name << " - "
            << assertion.detail << "\n";
    }
    oss << "Result: " << (report.passed ? "PASS" : "FAIL") << "\n";
    return oss.str();
}

}  // namespace flightlink::hil
