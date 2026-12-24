#include <filesystem>
#include <iostream>
#include <string>
#include <string_view>

#include "flightlink/hil/runner.hpp"
#include "flightlink/hil/scenario.hpp"

namespace {

void print_usage(std::ostream& out) {
    out << "Usage: flightlink-hil <scenario.cfg> [--blackbox <output.flbb>]\n";
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        print_usage(std::cerr);
        return 2;
    }

    const std::filesystem::path scenario_path = argv[1];
    std::filesystem::path blackbox_path;
    for (int i = 2; i < argc; ++i) {
        const std::string_view arg = argv[i];
        if (arg == "--blackbox" && i + 1 < argc) {
            blackbox_path = argv[++i];
        } else if (arg == "--help" || arg == "-h") {
            print_usage(std::cout);
            return 0;
        } else {
            std::cerr << "Unknown or incomplete argument: " << arg << "\n";
            print_usage(std::cerr);
            return 2;
        }
    }

    const auto parsed = flightlink::hil::load_scenario(scenario_path);
    if (!parsed.ok()) {
        std::cerr << "Failed to parse scenario:\n";
        for (const auto& error : parsed.errors) {
            std::cerr << "  " << error << "\n";
        }
        return 2;
    }

    const auto report = flightlink::hil::run_scenario(*parsed.scenario, blackbox_path);
    std::cout << flightlink::hil::format_hil_report(report);
    if (!blackbox_path.empty()) {
        if (report.blackbox_written) {
            std::cout << "Blackbox written to: " << blackbox_path.string() << "\n";
        } else {
            std::cerr << "Blackbox write failed: " << blackbox_path.string() << "\n";
        }
    }
    return report.passed ? 0 : 1;
}
