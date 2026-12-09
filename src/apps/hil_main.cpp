#include <iostream>

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cout << "Usage: flightlink-hil <scenario.cfg>\n";
        return 0;
    }
    std::cout << "[flightlink-hil] scaffold ready | scenario=" << argv[1]
              << " (Phase 3 will parse and execute assertions)\n";
    return 0;
}
