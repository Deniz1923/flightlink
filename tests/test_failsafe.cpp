#include <iostream>

#include "check.hpp"
#include "flightlink/fcs/failsafe_fsm.hpp"

namespace {

using namespace flightlink;
using namespace flightlink::fcs;

FailsafeConfig test_config() {
    FailsafeConfig cfg{};
    cfg.geofence_radius_m = 100.0;
    cfg.link_timeout_ns = 1'000'000'000ULL;
    cfg.gps_timeout_ns = 2'000'000'000ULL;
    return cfg;
}

void test_basic_transitions() {
    FailsafeFsm fsm(test_config());
    CHECK(fsm.state() == FlightState::Idle);
    CHECK(fsm.is_inside_geofence({0.0, 0.0, 0.0}));
    CHECK(!fsm.is_inside_geofence({80.0, 80.0, 0.0}));

    CHECK(fsm.step({.arm_command = true}) == FlightState::Armed);
    CHECK(fsm.step({.disarm_command = true}) == FlightState::Idle);
    CHECK(fsm.step({.arm_command = true}) == FlightState::Armed);
    CHECK(fsm.step({.start_mission_command = true}) == FlightState::Mission);
}

void test_failsafes() {
    FailsafeFsm fsm(test_config());
    CHECK(fsm.step({.arm_command = true}) == FlightState::Armed);
    CHECK(fsm.step({.start_mission_command = true}) == FlightState::Mission);

    // Link heartbeat fresh, GPS fix stale -> GPS_DEGRADED after 2 s.
    CHECK(fsm.step({
              .now_ns = 5'000'000'000ULL,
              .last_gcs_heartbeat_ns = 4'800'000'000ULL,
              .last_gps_fix_ns = 2'000'000'000ULL,
              .estimated_pos_m = {10.0, 20.0, 30.0},
          }) == FlightState::GpsDegraded);

    // GPS recovery returns to Mission.
    CHECK(fsm.step({
              .now_ns = 5'500'000'000ULL,
              .last_gcs_heartbeat_ns = 5'400'000'000ULL,
              .last_gps_fix_ns = 5'400'000'000ULL,
              .estimated_pos_m = {10.0, 20.0, 30.0},
          }) == FlightState::Mission);

    // Geofence breach triggers RTL.
    CHECK(fsm.step({
              .now_ns = 6'000'000'000ULL,
              .last_gcs_heartbeat_ns = 5'900'000'000ULL,
              .last_gps_fix_ns = 5'900'000'000ULL,
              .estimated_pos_m = {150.0, 0.0, 30.0},
          }) == FlightState::LinkLossRtl);

    // RTL is latched until reset or emergency.
    CHECK(fsm.step({
              .now_ns = 6'100'000'000ULL,
              .last_gcs_heartbeat_ns = 6'100'000'000ULL,
              .last_gps_fix_ns = 6'100'000'000ULL,
              .estimated_pos_m = {10.0, 20.0, 30.0},
          }) == FlightState::LinkLossRtl);

    // Emergency overrides everything.
    CHECK(fsm.step({.emergency_land_command = true}) == FlightState::EmergencyLand);
    CHECK(fsm.step({.now_ns = 7'000'000'000ULL}) == FlightState::EmergencyLand);
}

void test_link_loss_and_trigger_rtl() {
    FailsafeFsm fsm(test_config());
    CHECK(fsm.step({.arm_command = true}) == FlightState::Armed);
    CHECK(fsm.step({.start_mission_command = true}) == FlightState::Mission);

    // Packet loss / link timeout.
    CHECK(fsm.step({
              .now_ns = 3'000'000'000ULL,
              .last_gcs_heartbeat_ns = 1'000'000'000ULL,
              .last_gps_fix_ns = 2'900'000'000ULL,
              .estimated_pos_m = {0.0, 0.0, 10.0},
          }) == FlightState::LinkLossRtl);

    fsm.reset();
    CHECK(fsm.state() == FlightState::Idle);
    CHECK(fsm.step({.arm_command = true}) == FlightState::Armed);
    CHECK(fsm.step({.start_mission_command = true}) == FlightState::Mission);
    CHECK(fsm.step({
              .now_ns = 3'000'000'000ULL,
              .last_gcs_heartbeat_ns = 2'900'000'000ULL,
              .last_gps_fix_ns = 2'900'000'000ULL,
              .estimated_pos_m = {0.0, 0.0, 10.0},
              .trigger_rtl_command = true,
          }) == FlightState::LinkLossRtl);
}

}  // namespace

int main() {
    test_basic_transitions();
    test_failsafes();
    test_link_loss_and_trigger_rtl();
    std::cout << "[PASS] fcs.failsafe (transitions, GPS degrade/recover, geofence/link/command RTL)\n";
    return 0;
}
