#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <GL/gl.h>
#include <GLFW/glfw3.h>

#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "implot.h"

#include "flightlink/core/types.hpp"
#include "flightlink/fcs/failsafe_fsm.hpp"
#include "flightlink/link/frame.hpp"
#include "flightlink/link/messages.hpp"
#include "flightlink/link/udp_transport.hpp"

namespace {

using Clock = std::chrono::steady_clock;

struct Options {
    std::uint16_t listen_port = 9001;
    std::uint16_t uav_port = 9000;
    std::string uav_host = "127.0.0.1";
    std::string bind_host = "127.0.0.1";
    int width = 1360;
    int height = 860;
};

void print_usage(std::ostream& out) {
    out << "Usage: flightlink-gcs [options]\n"
        << "  --listen-port <port>   UDP port to receive telemetry (default 9001)\n"
        << "  --bind-host <host>     Local telemetry bind address (default 127.0.0.1)\n"
        << "  --uav-host <host>      UAV command destination host (default 127.0.0.1)\n"
        << "  --uav-port <port>      UAV command destination port (default 9000)\n"
        << "  --width <px> --height <px>\n";
}

bool parse_u64(std::string_view text, std::uint64_t& out) {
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

bool parse_options(int argc, char** argv, Options& options) {
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg = argv[i];
        const auto need = [&](std::string_view& value) -> bool {
            if (i + 1 >= argc) {
                return false;
            }
            value = argv[++i];
            return true;
        };
        std::string_view value;
        std::uint64_t parsed = 0;
        if (arg == "--help" || arg == "-h") {
            print_usage(std::cout);
            std::exit(0);
        } else if (arg == "--listen-port") {
            if (!need(value) || !parse_u64(value, parsed) || parsed == 0 || parsed > 65535) {
                std::cerr << "Invalid --listen-port\n";
                return false;
            }
            options.listen_port = static_cast<std::uint16_t>(parsed);
        } else if (arg == "--uav-port") {
            if (!need(value) || !parse_u64(value, parsed) || parsed == 0 || parsed > 65535) {
                std::cerr << "Invalid --uav-port\n";
                return false;
            }
            options.uav_port = static_cast<std::uint16_t>(parsed);
        } else if (arg == "--uav-host") {
            if (!need(value)) {
                std::cerr << "Missing --uav-host value\n";
                return false;
            }
            options.uav_host = std::string(value);
        } else if (arg == "--bind-host") {
            if (!need(value)) {
                std::cerr << "Missing --bind-host value\n";
                return false;
            }
            options.bind_host = std::string(value);
        } else if (arg == "--width") {
            if (!need(value) || !parse_u64(value, parsed) || parsed < 640 || parsed > 7680) {
                std::cerr << "Invalid --width\n";
                return false;
            }
            options.width = static_cast<int>(parsed);
        } else if (arg == "--height") {
            if (!need(value) || !parse_u64(value, parsed) || parsed < 480 || parsed > 4320) {
                std::cerr << "Invalid --height\n";
                return false;
            }
            options.height = static_cast<int>(parsed);
        } else {
            std::cerr << "Unknown argument: " << arg << "\n";
            return false;
        }
    }
    return true;
}

constexpr std::size_t kMaxHistory = 1500;

void push_history(std::vector<double>& values, double value) {
    values.push_back(value);
    if (values.size() > kMaxHistory) {
        values.erase(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(values.size() - kMaxHistory));
    }
}

struct GcsState {
    bool have_telemetry = false;
    flightlink::NavTelemetry nav{};
    bool have_heartbeat = false;
    flightlink::link::HeartbeatMessage heartbeat{};
    bool have_sensor = false;
    flightlink::link::SensorRawMessage sensor{};
    bool have_ack = false;
    flightlink::link::AckMessage ack{};

    std::uint64_t rx_frames = 0;
    std::uint64_t bad_crc = 0;
    std::uint64_t malformed = 0;
    std::uint64_t dropped_commands = 0;
    Clock::time_point last_rx{};
    std::string last_send_status = "ready";

    std::vector<double> time_hist;
    std::vector<double> truth_x;
    std::vector<double> truth_y;
    std::vector<double> ekf_x;
    std::vector<double> ekf_y;
    std::vector<double> error_hist;
    std::vector<double> rx_interval_ms;
    bool has_last_nav_rx = false;
    Clock::time_point last_nav_rx{};
    std::vector<double> alt_truth;
    std::vector<double> alt_ekf;
};

void handle_frame(const flightlink::link::Frame& frame, GcsState& state) {
    using namespace flightlink;
    ++state.rx_frames;
    state.last_rx = Clock::now();

    if (const auto hb = link::decode_heartbeat(frame); hb.has_value()) {
        state.have_heartbeat = true;
        state.heartbeat = *hb;
    } else if (const auto nav = link::decode_nav_telemetry(frame); nav.has_value()) {
        state.have_telemetry = true;
        state.nav = *nav;
        const double t = static_cast<double>(nav->timestamp_ns) * 1.0e-9;
        push_history(state.time_hist, t);
        push_history(state.truth_x, nav->truth_pos.x);
        push_history(state.truth_y, nav->truth_pos.y);
        push_history(state.ekf_x, nav->ekf_pos.x);
        push_history(state.ekf_y, nav->ekf_pos.y);
        push_history(state.error_hist, norm(nav->ekf_pos - nav->truth_pos));
        const auto now = Clock::now();
        if (state.has_last_nav_rx) {
            const double interval_ms =
                std::chrono::duration<double, std::milli>(now - state.last_nav_rx).count();
            push_history(state.rx_interval_ms, interval_ms);
        } else {
            push_history(state.rx_interval_ms, 0.0);
            state.has_last_nav_rx = true;
        }
        state.last_nav_rx = now;
        push_history(state.alt_truth, nav->truth_pos.z);
        push_history(state.alt_ekf, nav->ekf_pos.z);
    } else if (const auto raw = link::decode_sensor_raw(frame); raw.has_value()) {
        state.have_sensor = true;
        state.sensor = *raw;
    } else if (const auto ack = link::decode_ack(frame); ack.has_value()) {
        state.have_ack = true;
        state.ack = *ack;
    }
}

}  // namespace

int main(int argc, char** argv) {
    using namespace flightlink;

    Options options{};
    if (!parse_options(argc, argv, options)) {
        print_usage(std::cerr);
        return 2;
    }

    link::UdpTransport udp;
    if (!udp.open(options.listen_port, options.uav_host, options.uav_port, options.bind_host)) {
        std::cerr << "[flightlink-gcs] failed to open UDP bind=" << options.bind_host
                  << ":" << options.listen_port << " remote=" << options.uav_host << ":"
                  << options.uav_port << "\n";
        return 1;
    }

    glfwSetErrorCallback([](int code, const char* description) {
        std::cerr << "[flightlink-gcs] GLFW error " << code << ": " << description << "\n";
    });
    if (glfwInit() == GLFW_FALSE) {
        std::cerr << "[flightlink-gcs] failed to initialize GLFW\n";
        return 1;
    }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

    GLFWwindow* window = glfwCreateWindow(
        options.width, options.height, "flightlink GCS - Telemetry & EKF", nullptr, nullptr);
    if (window == nullptr) {
        std::cerr << "[flightlink-gcs] failed to create OpenGL window\n";
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    ImGui::StyleColorsDark();
    ImGui::GetStyle().WindowRounding = 0.0F;
    ImGui::GetStyle().FrameRounding = 2.0F;
    ImGui::GetStyle().Colors[ImGuiCol_WindowBg] = ImVec4(0.043F, 0.059F, 0.078F, 1.0F);
    ImGui::GetStyle().Colors[ImGuiCol_ChildBg] = ImVec4(0.055F, 0.075F, 0.098F, 1.0F);
    ImGui::GetStyle().Colors[ImGuiCol_FrameBg] = ImVec4(0.09F, 0.12F, 0.16F, 1.0F);
    ImGui::GetStyle().Colors[ImGuiCol_Button] = ImVec4(0.10F, 0.15F, 0.21F, 1.0F);
    ImGui::GetStyle().Colors[ImGuiCol_ButtonHovered] = ImVec4(0.16F, 0.25F, 0.35F, 1.0F);
    ImGui::GetStyle().Colors[ImGuiCol_ButtonActive] = ImVec4(0.20F, 0.32F, 0.45F, 1.0F);

    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 330");

    GcsState state{};
    link::FrameDecoder decoder;
    std::array<std::byte, 4096> receive_buffer{};
    std::array<std::byte, link::kMaxFrameBytes> encoded_wire{};
    std::uint16_t seq = 0;
    auto last_heartbeat_send = Clock::now() - std::chrono::seconds(1);
    std::array<double, 73> fence_x{};
    std::array<double, 73> fence_y{};
    for (std::size_t i = 0; i < fence_x.size(); ++i) {
        const double angle = 2.0 * 3.14159265358979323846 * static_cast<double>(i) /
                             static_cast<double>(fence_x.size() - 1);
        fence_x[i] = 250.0 * std::cos(angle);
        fence_y[i] = 250.0 * std::sin(angle);
    }

    const auto send_frame = [&](const link::Frame& frame) -> bool {
        const auto encoded = link::encode_frame(frame, encoded_wire);
        if (!encoded.has_value() || !udp.send(std::span<const std::byte>(encoded_wire.data(), *encoded))) {
            ++state.dropped_commands;
            state.last_send_status = "send failed";
            return false;
        }
        return true;
    };
    const auto send_command = [&](link::CommandId cmd, float p0 = 0.0F, float p1 = 0.0F) {
        if (send_frame(link::encode_command({cmd, p0, p1}, seq++))) {
            state.last_send_status = std::string(link::to_string(cmd)) + " sent";
        }
    };
    const auto send_fault = [&](link::FaultType type, float magnitude, std::uint32_t duration_ms) {
        if (send_frame(link::encode_fault_inject({type, magnitude, duration_ms}, seq++))) {
            state.last_send_status = std::string(link::to_string(type)) + " injected";
        }
    };

    while (glfwWindowShouldClose(window) == GLFW_FALSE) {
        glfwPollEvents();

        for (;;) {
            const std::size_t received = udp.receive(receive_buffer);
            if (received == 0) {
                break;
            }
            decoder.feed(
                std::span<const std::byte>(receive_buffer.data(), received),
                [&](const link::Frame& frame) { handle_frame(frame, state); });
        }
        state.bad_crc = decoder.bad_crc_count();
        state.malformed = decoder.malformed_count();

        const auto now = Clock::now();
        if (now - last_heartbeat_send >= std::chrono::milliseconds(200)) {
            const auto stamp_ns = static_cast<std::uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count());
            const auto hb = link::HeartbeatMessage{stamp_ns, 0, 0};
            send_frame(link::encode_heartbeat(hb, seq++));
            last_heartbeat_send = now;
        }

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        const ImGuiViewport* viewport = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(viewport->WorkPos);
        ImGui::SetNextWindowSize(viewport->WorkSize);
        const ImGuiWindowFlags root_flags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
                                            ImGuiWindowFlags_NoSavedSettings |
                                            ImGuiWindowFlags_NoBringToFrontOnFocus;
        ImGui::Begin("flightlink_root", nullptr, root_flags);
        const ImVec2 avail = ImGui::GetContentRegionAvail();
        const float spacing = ImGui::GetStyle().ItemSpacing.x;
        const float right_width = 380.0F;
        const float left_width = std::max(320.0F, avail.x - right_width - spacing);

        ImGui::BeginChild("tactical_map", ImVec2(left_width, 0.0F));
        if (ImPlot::BeginPlot("Tactical Map", ImVec2(-1.0F, -1.0F))) {
            ImPlot::SetupAxes("X (m)", "Y (m)", ImPlotAxisFlags_None, ImPlotAxisFlags_None);
            ImPlot::SetupAxisLimits(ImAxis_X1, -260.0, 260.0, ImPlotCond_Once);
            ImPlot::SetupAxisLimits(ImAxis_Y1, -260.0, 260.0, ImPlotCond_Once);
            ImPlot::PlotLine("Geofence 250m", fence_x.data(), fence_y.data(),
                             static_cast<int>(fence_x.size()));
            if (!state.truth_x.empty()) {
                const int count = static_cast<int>(state.truth_x.size());
                ImPlot::PlotLine("Truth", state.truth_x.data(), state.truth_y.data(), count);
                ImPlot::PlotLine("EKF", state.ekf_x.data(), state.ekf_y.data(), count);
                ImPlot::PlotScatter("UAV", &state.truth_x.back(), &state.truth_y.back(), 1);
            }
            ImPlot::EndPlot();
        }
        ImGui::EndChild();

        ImGui::SameLine();
        ImGui::BeginChild("telemetry_side", ImVec2(0.0F, 0.0F));
        const float full_width = ImGui::GetContentRegionAvail().x;
        ImGui::TextColored(ImVec4(0.35F, 0.66F, 1.0F, 1.0F), "FLIGHTLINK // NATIVE GCS");
        ImGui::Separator();

        const bool link_fresh =
            state.have_telemetry && (Clock::now() - state.last_rx) < std::chrono::seconds(2);
        ImGui::Text("UDP LINK: %s", link_fresh ? "ONLINE" : "NO TELEMETRY");
        if (state.have_telemetry) {
            const auto fsm = static_cast<fcs::FlightState>(state.nav.fsm_state);
            ImGui::Text("FSM STATE: %s", fcs::to_string(fsm).data());
            ImGui::Text("GPS: %s", state.nav.gps_valid != 0U ? "FIX" : "DENIED");
            ImGui::Text("TRUTH: (%.2f, %.2f, %.2f)", state.nav.truth_pos.x, state.nav.truth_pos.y,
                        state.nav.truth_pos.z);
            ImGui::Text("EKF:   (%.2f, %.2f, %.2f)", state.nav.ekf_pos.x, state.nav.ekf_pos.y,
                        state.nav.ekf_pos.z);
            ImGui::Text("EKF ERROR: %.3f m", norm(state.nav.ekf_pos - state.nav.truth_pos));
            ImGui::Text("SPEED: %.2f m/s", norm(state.nav.ekf_vel));
            ImGui::Text("YAW: %.1f deg", state.nav.yaw_rad * 57.29577951308232);
        } else {
            ImGui::TextUnformatted("Waiting for telemetry on UDP...");
        }
        if (state.have_sensor) {
            ImGui::Text("BARO: %.2f m | GPS: %s", state.sensor.baro_alt_m,
                        state.sensor.has_gps_fix ? "fix" : "none");
        }
        ImGui::Text("RX frames: %llu | bad CRC: %llu | malformed: %llu",
                    static_cast<unsigned long long>(state.rx_frames),
                    static_cast<unsigned long long>(state.bad_crc),
                    static_cast<unsigned long long>(state.malformed));
        if (state.have_ack) {
            ImGui::Text("Last ACK: seq=%u result=%u", static_cast<unsigned>(state.ack.ack_seq),
                        static_cast<unsigned>(state.ack.result_code));
        }
        ImGui::Text("TX: %s (dropped=%llu)", state.last_send_status.c_str(),
                    static_cast<unsigned long long>(state.dropped_commands));

        ImGui::Spacing();
        ImGui::Separator();
        ImGui::TextUnformatted("COMMANDS");
        if (ImGui::Button("ARM", ImVec2(full_width * 0.5F - 2.0F, 0.0F))) {
            send_command(link::CommandId::Arm);
        }
        ImGui::SameLine();
        if (ImGui::Button("DISARM", ImVec2(full_width * 0.5F - 2.0F, 0.0F))) {
            send_command(link::CommandId::Disarm);
        }
        if (ImGui::Button("START MISSION", ImVec2(full_width, 0.0F))) {
            send_command(link::CommandId::StartMission);
        }
        if (ImGui::Button("TRIGGER RTL", ImVec2(full_width * 0.5F - 2.0F, 0.0F))) {
            send_command(link::CommandId::TriggerRtl);
        }
        ImGui::SameLine();
        if (ImGui::Button("EMERGENCY LAND", ImVec2(full_width * 0.5F - 2.0F, 0.0F))) {
            send_command(link::CommandId::EmergencyLand);
        }

        ImGui::Spacing();
        ImGui::Separator();
        ImGui::TextUnformatted("FAULT INJECTION");
        if (ImGui::Button("GPS DENY 8s", ImVec2(full_width * 0.5F - 2.0F, 0.0F))) {
            send_fault(link::FaultType::GpsDeny, 1.0F, 8000);
        }
        ImGui::SameLine();
        if (ImGui::Button("WIND GUST 8 m/s 5s", ImVec2(full_width * 0.5F - 2.0F, 0.0F))) {
            send_fault(link::FaultType::WindGust, 8.0F, 5000);
        }
        if (ImGui::Button("PACKET LOSS 15% 10s", ImVec2(full_width * 0.5F - 2.0F, 0.0F))) {
            send_fault(link::FaultType::PacketLoss, 0.15F, 10000);
        }
        ImGui::SameLine();
        if (ImGui::Button("BIT FLIP 0.1% 10s", ImVec2(full_width * 0.5F - 2.0F, 0.0F))) {
            send_fault(link::FaultType::BitFlip, 0.001F, 10000);
        }

        ImGui::Spacing();
        ImGui::Separator();
        if (!state.time_hist.empty() && state.time_hist.size() >= 2) {
            const int count = static_cast<int>(state.error_hist.size());
            if (ImPlot::BeginPlot("EKF Position Error", ImVec2(-1.0F, 130.0F))) {
                ImPlot::SetupAxes("t (s)", "error (m)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                ImPlot::PlotLine("error", state.time_hist.data(), state.error_hist.data(), count);
                ImPlot::EndPlot();
            }
            if (ImPlot::BeginPlot("Altitude", ImVec2(-1.0F, 130.0F))) {
                ImPlot::SetupAxes("t (s)", "z (m)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                ImPlot::PlotLine("truth", state.time_hist.data(), state.alt_truth.data(), count);
                ImPlot::PlotLine("ekf", state.time_hist.data(), state.alt_ekf.data(), count);
                ImPlot::EndPlot();
            }
            if (ImPlot::BeginPlot("Telemetry Interval", ImVec2(-1.0F, 110.0F))) {
                ImPlot::SetupAxes("t (s)", "dt (ms)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                ImPlot::PlotLine("dt", state.time_hist.data(), state.rx_interval_ms.data(), count);
                ImPlot::EndPlot();
            }
        }
        ImGui::EndChild();
        ImGui::End();

        ImGui::Render();
        int display_w = 0;
        int display_h = 0;
        glfwGetFramebufferSize(window, &display_w, &display_h);
        glViewport(0, 0, display_w, display_h);
        glClearColor(0.043F, 0.059F, 0.078F, 1.0F);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window);
    }

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    udp.close();
    return 0;
}
