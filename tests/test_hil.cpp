#include <filesystem>
#include <iostream>
#include <string>
#include <unistd.h>

#include "check.hpp"
#include "flightlink/hil/runner.hpp"
#include "flightlink/hil/scenario.hpp"
#include "flightlink/recorder/blackbox.hpp"

namespace {

using namespace flightlink::hil;

void test_parse_text() {
    const std::string text = R"(
# comment line
name = unit_scenario
seed = 123
duration_s = 12.5
tick_hz = 100
geofence_radius_m = 200.0
fault.gps_deny.start_s = 3.0
fault.gps_deny.duration_s = 4.5
fault.packet_loss_rate = 0.10
fault.bitflip_rate = 0.0002
fault.link_blackout.start_s = 8.0
fault.link_blackout.duration_s = 2.5
fault.wind_gust.start_s = 1.0
fault.wind_gust.duration_s = 3.0
fault.wind_gust.mps = 7.5
assert.max_ekf_rmse_gps_on_m = 2.5
assert.max_ekf_drift_gps_off_m = 15.0
assert.must_enter_state = GPS_DEGRADED
assert.must_enter_state = LINK_LOSS_RTL
assert.max_loop_p99_us = 9000
)";
    const auto result = parse_scenario_text(text);
    CHECK(result.ok());
    const auto& s = *result.scenario;
    CHECK(s.name == "unit_scenario");
    CHECK(s.seed == 123);
    CHECK_NEAR(s.duration_s, 12.5, 1e-12);
    CHECK(s.tick_hz == 100);
    CHECK_NEAR(s.geofence_radius_m, 200.0, 1e-12);
    CHECK(s.faults.gps_deny_start_s.has_value());
    CHECK_NEAR(*s.faults.gps_deny_start_s, 3.0, 1e-12);
    CHECK_NEAR(s.faults.gps_deny_duration_s, 4.5, 1e-12);
    CHECK_NEAR(s.faults.packet_loss_rate, 0.10, 1e-12);
    CHECK_NEAR(s.faults.bitflip_rate, 0.0002, 1e-12);
    CHECK(s.faults.link_blackout_start_s.has_value());
    CHECK_NEAR(*s.faults.link_blackout_start_s, 8.0, 1e-12);
    CHECK_NEAR(s.faults.link_blackout_duration_s, 2.5, 1e-12);
    CHECK(s.faults.wind_gust_start_s.has_value());
    CHECK_NEAR(s.faults.wind_gust_mps, 7.5, 1e-12);
    CHECK(s.assertions.max_ekf_rmse_gps_on_m.has_value());
    CHECK_NEAR(*s.assertions.max_ekf_rmse_gps_on_m, 2.5, 1e-12);
    CHECK(s.assertions.must_enter_states.size() == 2);
    CHECK(s.assertions.must_enter_states[0] == "GPS_DEGRADED");
    CHECK(s.assertions.must_enter_states[1] == "LINK_LOSS_RTL");
    CHECK(s.assertions.max_loop_p99_us.has_value());
}

void test_parse_errors() {
    CHECK(!parse_scenario_text("unknown.key = 1\n").ok());
    CHECK(!parse_scenario_text("name = x\nname = y\n").ok());
    CHECK(!parse_scenario_text("duration_s = -1\n").ok());
    CHECK(!parse_scenario_text("tick_hz = 0\n").ok());
    CHECK(!parse_scenario_text("fault.packet_loss_rate = 1.2\n").ok());
    CHECK(!parse_scenario_text("assert.must_enter_state = NOT_A_STATE\n").ok());
    CHECK(!parse_scenario_text("this line has no equals\n").ok());
    CHECK(!parse_scenario_text("seed = 12abc\n").ok());
    CHECK(!parse_scenario_text("duration_s = nan\n").ok());
    CHECK(!parse_scenario_text("duration_s = 3601\n").ok());
    CHECK(!parse_scenario_text("duration_s = 3600\ntick_hz = 10000\n").ok());
    CHECK(!parse_scenario_text("tick_hz = 10001\n").ok());
    CHECK(!parse_scenario_text("fault.wind_gust.mps = 1001\n").ok());
    CHECK(!parse_scenario_text("assert.max_loop_p99_us = 1e12\n").ok());

    const auto defaults = parse_scenario_text("");
    CHECK(defaults.ok());
    CHECK(defaults.scenario->name == "unnamed");
    CHECK(defaults.scenario->tick_hz == 100);
}

void test_repo_scenario() {
    const auto result = load_scenario(std::filesystem::path(FLIGHTLINK_SOURCE_DIR) / "scenarios" / "gps_denied_rtl.cfg");
    CHECK(result.ok());
    const auto& s = *result.scenario;
    CHECK(s.name == "gps_denied_rtl");
    CHECK(s.seed == 42);
    CHECK_NEAR(s.duration_s, 30.0, 1e-12);
    CHECK(s.assertions.must_enter_states.size() == 1);
    CHECK(s.assertions.must_enter_states[0] == "GPS_DEGRADED");
}

void test_runner() {
    const std::string text = R"(
name=unit_run
seed=7
duration_s=6.0
tick_hz=100
geofence_radius_m=250.0
fault.gps_deny.start_s=2.0
fault.gps_deny.duration_s=2.5
fault.packet_loss_rate=0.10
fault.bitflip_rate=0.00005
assert.max_ekf_rmse_gps_on_m=2.0
assert.max_ekf_drift_gps_off_m=10.0
assert.must_enter_state=GPS_DEGRADED
assert.max_loop_p99_us=1000000
)";
    const auto parsed = parse_scenario_text(text);
    CHECK(parsed.ok());

    const auto report = run_scenario(*parsed.scenario);
    CHECK(report.passed);
    CHECK(report.scenario_name == "unit_run");
    CHECK(report.frames_sent == 600);
    CHECK(report.packets_dropped > 0);
    CHECK(report.bits_flipped > 0);
    CHECK(report.frames_decoded > 0);
    CHECK(report.gps_on_samples > 100);
    CHECK(report.gps_off_samples > 100);
    CHECK(report.rmse_gps_on_m < 2.0);
    CHECK(report.max_drift_gps_off_m < 10.0);
    CHECK(!report.assertions.empty());
    for (const auto& assertion : report.assertions) {
        CHECK(assertion.passed);
    }

    // Determinism of simulated metrics and packet decoding.
    const auto again = run_scenario(*parsed.scenario);
    CHECK(again.passed == report.passed);
    CHECK(again.rmse_gps_on_m == report.rmse_gps_on_m);
    CHECK(again.max_drift_gps_off_m == report.max_drift_gps_off_m);
    CHECK(again.packets_dropped == report.packets_dropped);
    CHECK(again.bits_flipped == report.bits_flipped);
    CHECK(again.frames_decoded == report.frames_decoded);
    CHECK(again.bad_crc_frames == report.bad_crc_frames);

    // Failing assertion must fail the scenario.
    auto failing = *parsed.scenario;
    failing.assertions.max_ekf_rmse_gps_on_m = 0.000001;
    const auto fail_report = run_scenario(failing);
    CHECK(!fail_report.passed);
    bool saw_failed = false;
    for (const auto& assertion : fail_report.assertions) {
        if (!assertion.passed) {
            saw_failed = true;
        }
    }
    CHECK(saw_failed);

    const std::string output = format_hil_report(report);
    CHECK(output.find("unit_run") != std::string::npos);
    CHECK(output.find("PASS") != std::string::npos);
    CHECK(output.find("GPS_DEGRADED") != std::string::npos);

    // Optional blackbox output replays all simulated telemetry frames.
    const auto blackbox_path = std::filesystem::temp_directory_path() /
                               ("flightlink_hil_unit_" + std::to_string(static_cast<long>(::getpid())) + ".flbb");
    std::error_code ec;
    std::filesystem::remove(blackbox_path, ec);
    const auto recorded = run_scenario(*parsed.scenario, blackbox_path);
    CHECK(recorded.passed);
    CHECK(recorded.blackbox_requested);
    CHECK(recorded.blackbox_written);
    CHECK(recorded.blackbox_frames == recorded.ticks);
    const auto replayed = flightlink::recorder::BlackboxRecorder::read(blackbox_path);
    CHECK(replayed.valid_header);
    CHECK(replayed.frames.size() == recorded.ticks);
    CHECK(replayed.bad_crc_frames == 0);
    std::filesystem::remove(blackbox_path, ec);

    // An unwritable blackbox path must fail the run instead of silently passing.
    const auto bad_dir = std::filesystem::temp_directory_path() /
                         ("flightlink_missing_dir_" + std::to_string(static_cast<long>(::getpid())));
    const auto failed_blackbox = run_scenario(*parsed.scenario, bad_dir / "out.flbb");
    CHECK(!failed_blackbox.passed);
    CHECK(failed_blackbox.blackbox_requested);
    CHECK(!failed_blackbox.blackbox_written);
    bool saw_blackbox_failure = false;
    for (const auto& assertion : failed_blackbox.assertions) {
        if (assertion.name == "blackbox_output" && !assertion.passed) {
            saw_blackbox_failure = true;
        }
    }
    CHECK(saw_blackbox_failure);
    CHECK(format_hil_report(failed_blackbox).find("Blackbox: FAILED") != std::string::npos);
}

}  // namespace

int main() {
    test_parse_text();
    test_parse_errors();
    test_repo_scenario();
    test_runner();
    std::cout << "[PASS] hil.scenario (parser, deterministic runner, assertions, report)\n";
    return 0;
}
