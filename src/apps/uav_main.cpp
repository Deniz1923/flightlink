#include <iostream>

#include "flightlink/fcs/failsafe_fsm.hpp"
#include "flightlink/sim/uav_model.hpp"

int main() {
    flightlink::sim::UavModel uav;
    flightlink::fcs::FailsafeFsm fsm;

    uav.reset({.position_m = {0.0, 0.0, 10.0}});
    std::cout << "[flightlink-uav] scaffold ready | initial state="
              << flightlink::fcs::to_string(fsm.state()) << "\n";
    return 0;
}
