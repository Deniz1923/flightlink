#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <span>
#include <string>
#include <string_view>

#include "flightlink/fcs/failsafe_fsm.hpp"
#include "flightlink/link/frame.hpp"
#include "flightlink/link/messages.hpp"
#include "flightlink/link/udp_transport.hpp"
#include "flightlink/web/websocket_server.hpp"

namespace {

using Clock = std::chrono::steady_clock;

volatile std::sig_atomic_t g_stop = 0;

void handle_signal(int) {
    g_stop = 1;
}

struct Options {
    std::uint16_t udp_listen_port = 9001;
    std::uint16_t uav_port = 9000;
    std::string uav_host = "127.0.0.1";
    std::string udp_bind_host = "127.0.0.1";
    std::uint16_t http_port = 8081;
    std::string http_host = "127.0.0.1";
    std::string web_root = FLIGHTLINK_WEB_ROOT;
    bool allow_any_origin = false;
};

void print_usage(std::ostream& out) {
    out << "Usage: flightlink-web [options]\n"
        << "  --listen-port <port>   UDP telemetry listen port (default 9001)\n"
        << "  --udp-bind-host <host> UDP telemetry bind address (default 127.0.0.1)\n"
        << "  --uav-host <host>      UAV command destination host (default 127.0.0.1)\n"
        << "  --uav-port <port>      UAV command destination port (default 9000)\n"
        << "  --http-port <port>     HTTP + WebSocket server port (default 8081)\n"
        << "  --http-host <host>     HTTP + WebSocket bind address (default 127.0.0.1)\n"
        << "  --allow-any-origin     Allow non-local browser Origins on /ws (for LAN use)\n"
        << "  --web-root <dir>       Directory containing index.html (default compiled web/)\n";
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
            options.udp_listen_port = static_cast<std::uint16_t>(parsed);
        } else if (arg == "--uav-port") {
            if (!need(value) || !parse_u64(value, parsed) || parsed == 0 || parsed > 65535) {
                std::cerr << "Invalid --uav-port\n";
                return false;
            }
            options.uav_port = static_cast<std::uint16_t>(parsed);
        } else if (arg == "--uav-host") {
            if (!need(value)) {
                return false;
            }
            options.uav_host = std::string(value);
        } else if (arg == "--udp-bind-host") {
            if (!need(value)) {
                return false;
            }
            options.udp_bind_host = std::string(value);
        } else if (arg == "--http-port") {
            if (!need(value) || !parse_u64(value, parsed) || parsed == 0 || parsed > 65535) {
                std::cerr << "Invalid --http-port\n";
                return false;
            }
            options.http_port = static_cast<std::uint16_t>(parsed);
        } else if (arg == "--http-host") {
            if (!need(value)) {
                return false;
            }
            options.http_host = std::string(value);
        } else if (arg == "--allow-any-origin") {
            options.allow_any_origin = true;
        } else if (arg == "--web-root") {
            if (!need(value)) {
                return false;
            }
            options.web_root = std::string(value);
        } else {
            std::cerr << "Unknown argument: " << arg << "\n";
            return false;
        }
    }
    return true;
}

std::optional<std::string> extract_json_string(std::string_view json, std::string_view key) {
    const std::string needle = "\"" + std::string(key) + "\"";
    std::size_t pos = json.find(needle);
    if (pos == std::string_view::npos) {
        return std::nullopt;
    }
    pos = json.find(':', pos + needle.size());
    if (pos == std::string_view::npos) {
        return std::nullopt;
    }
    ++pos;
    while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t' || json[pos] == '\r' ||
                                 json[pos] == '\n')) {
        ++pos;
    }
    if (pos >= json.size() || json[pos] != '"') {
        return std::nullopt;
    }
    ++pos;
    std::string value;
    while (pos < json.size()) {
        const char c = json[pos++];
        if (c == '"') {
            return value;
        }
        if (c == '\\' && pos < json.size()) {
            const char escaped = json[pos++];
            switch (escaped) {
                case 'n': value.push_back('\n'); break;
                case 'r': value.push_back('\r'); break;
                case 't': value.push_back('\t'); break;
                case '"': value.push_back('"'); break;
                case '\\': value.push_back('\\'); break;
                default: value.push_back(escaped); break;
            }
            continue;
        }
        value.push_back(c);
    }
    return std::nullopt;
}

std::optional<double> extract_json_number(std::string_view json, std::string_view key) {
    const std::string needle = "\"" + std::string(key) + "\"";
    std::size_t pos = json.find(needle);
    if (pos == std::string_view::npos) {
        return std::nullopt;
    }
    pos = json.find(':', pos + needle.size());
    if (pos == std::string_view::npos) {
        return std::nullopt;
    }
    ++pos;
    while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t' || json[pos] == '\r' ||
                                 json[pos] == '\n')) {
        ++pos;
    }
    double value = 0.0;
    const char* begin = json.data() + pos;
    const char* end = json.data() + json.size();
    const auto [ptr, ec] = std::from_chars(begin, end, value);
    if (ec != std::errc{} || ptr == begin || !std::isfinite(value)) {
        return std::nullopt;
    }
    return value;
}

void handle_browser_message(
    std::string_view message,
    flightlink::link::UdpTransport& udp,
    std::uint16_t& seq,
    std::array<std::byte, flightlink::link::kMaxFrameBytes>& wire) {
    using namespace flightlink;

    const auto type = extract_json_string(message, "type");
    if (!type.has_value()) {
        return;
    }
    const auto send = [&](const link::Frame& frame) {
        const auto encoded = link::encode_frame(frame, wire);
        if (encoded.has_value()) {
            (void)udp.send(std::span<const std::byte>(wire.data(), *encoded));
        }
    };

    if (*type == "command") {
        const auto cmd_name = extract_json_string(message, "cmd");
        if (!cmd_name.has_value()) {
            return;
        }
        const auto cmd = link::command_id_from_string(*cmd_name);
        if (!cmd.has_value()) {
            return;
        }
        const double p0 = extract_json_number(message, "param0").value_or(0.0);
        const double p1 = extract_json_number(message, "param1").value_or(0.0);
        send(link::encode_command(
            link::CommandMessage{*cmd,
                                 static_cast<float>(std::clamp(p0, -1.0e6, 1.0e6)),
                                 static_cast<float>(std::clamp(p1, -1.0e6, 1.0e6))},
            seq++));
    } else if (*type == "fault") {
        const auto fault_name = extract_json_string(message, "fault");
        if (!fault_name.has_value()) {
            return;
        }
        const auto fault = link::fault_type_from_string(*fault_name);
        if (!fault.has_value()) {
            return;
        }
        const double magnitude = extract_json_number(message, "magnitude").value_or(0.0);
        const double duration = extract_json_number(message, "duration_ms").value_or(0.0);
        const auto clamped_duration = static_cast<std::uint32_t>(
            std::clamp(duration, 0.0, 4'294'967'295.0));
        send(link::encode_fault_inject(
            link::FaultInjectMessage{*fault,
                                     static_cast<float>(std::clamp(magnitude, -1.0e6, 1.0e6)),
                                     clamped_duration},
            seq++));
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

    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    link::UdpTransport udp;
    if (!udp.open(options.udp_listen_port, options.uav_host, options.uav_port, options.udp_bind_host)) {
        std::cerr << "[flightlink-web] failed to open UDP bind=" << options.udp_bind_host << ":"
                  << options.udp_listen_port << " remote=" << options.uav_host << ":"
                  << options.uav_port << "\n";
        return 1;
    }

    web::WebSocketServer server(options.http_port, options.web_root, options.http_host,
                                options.allow_any_origin);
    std::string error;
    if (!server.start(error)) {
        std::cerr << "[flightlink-web] failed to start HTTP/WebSocket server: " << error << "\n";
        return 1;
    }

    link::FrameDecoder decoder;
    std::array<std::byte, 4096> receive_buffer{};
    std::array<std::byte, link::kMaxFrameBytes> wire{};
    std::uint16_t seq = 0;

    server.set_message_callback([&](int, std::string_view message) {
        handle_browser_message(message, udp, seq, wire);
    });

    std::cout << "[flightlink-web] HTTP/WS http://" << options.http_host << ":" << server.port()
              << " -> telemetry UDP " << options.udp_bind_host << ":" << options.udp_listen_port
              << ", commands -> " << options.uav_host << ":" << options.uav_port << "\n";

    auto last_heartbeat = Clock::now() - std::chrono::seconds(1);
    auto last_link_stats = Clock::now() - std::chrono::seconds(1);
    std::array<char, 768> json{};

    const auto feed_telemetry = [&](std::span<const std::byte> bytes) {
        decoder.feed(bytes, [&](const link::Frame& frame) {
            if (const auto nav = link::decode_nav_telemetry(frame); nav.has_value()) {
                const int written = std::snprintf(
                    json.data(),
                    json.size(),
                    "{\"type\":\"nav\",\"ts\":%llu,\"truth\":[%.3f,%.3f,%.3f],"
                    "\"ekf\":[%.3f,%.3f,%.3f],\"vel\":[%.3f,%.3f,%.3f],\"yaw\":%.4f,"
                    "\"fsm\":\"%s\",\"gps\":%s}",
                    static_cast<unsigned long long>(nav->timestamp_ns),
                    nav->truth_pos.x,
                    nav->truth_pos.y,
                    nav->truth_pos.z,
                    nav->ekf_pos.x,
                    nav->ekf_pos.y,
                    nav->ekf_pos.z,
                    nav->ekf_vel.x,
                    nav->ekf_vel.y,
                    nav->ekf_vel.z,
                    nav->yaw_rad,
                    fcs::to_string(static_cast<fcs::FlightState>(nav->fsm_state)).data(),
                    nav->gps_valid != 0U ? "true" : "false");
                if (written > 0) {
                    server.broadcast_text(std::string_view(json.data(),
                                                           std::min(static_cast<std::size_t>(written),
                                                                    json.size() - 1)));
                }
            } else if (const auto raw = link::decode_sensor_raw(frame); raw.has_value()) {
                const int written = std::snprintf(
                    json.data(),
                    json.size(),
                    "{\"type\":\"sensor\",\"ts\":%llu,\"baro\":%.3f,\"gps_fix\":%s,"
                    "\"accel\":[%.3f,%.3f,%.3f],\"gps\":[%.3f,%.3f,%.3f]}",
                    static_cast<unsigned long long>(raw->timestamp_ns),
                    raw->baro_alt_m,
                    raw->has_gps_fix ? "true" : "false",
                    raw->accel_mps2.x,
                    raw->accel_mps2.y,
                    raw->accel_mps2.z,
                    raw->gps_pos_m.x,
                    raw->gps_pos_m.y,
                    raw->gps_pos_m.z);
                if (written > 0) {
                    server.broadcast_text(std::string_view(json.data(),
                                                           std::min(static_cast<std::size_t>(written),
                                                                    json.size() - 1)));
                }
            } else if (const auto ack = link::decode_ack(frame); ack.has_value()) {
                const int written = std::snprintf(
                    json.data(),
                    json.size(),
                    "{\"type\":\"ack\",\"ack_seq\":%u,\"result\":%u}",
                    static_cast<unsigned>(ack->ack_seq),
                    static_cast<unsigned>(ack->result_code));
                if (written > 0) {
                    server.broadcast_text(std::string_view(json.data(),
                                                           std::min(static_cast<std::size_t>(written),
                                                                    json.size() - 1)));
                }
            }
        });
    };

    while (g_stop == 0) {
        for (;;) {
            const std::size_t received = udp.receive(receive_buffer);
            if (received == 0) {
                break;
            }
            feed_telemetry(std::span<const std::byte>(receive_buffer.data(), received));
        }

        server.poll(5);

        const auto now = Clock::now();
        if (server.client_count() > 0U && now - last_heartbeat >= std::chrono::milliseconds(200)) {
            const auto stamp_ns = static_cast<std::uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count());
            link::HeartbeatMessage hb{};
            hb.timestamp_ns = stamp_ns;
            hb.flags = 0;
            const auto frame = link::encode_heartbeat(hb, seq++);
            const auto encoded = link::encode_frame(frame, wire);
            if (encoded.has_value()) {
                (void)udp.send(std::span<const std::byte>(wire.data(), *encoded));
            }
            last_heartbeat = now;
        }

        if (now - last_link_stats >= std::chrono::milliseconds(500)) {
            if (server.client_count() > 0U) {
                const int written = std::snprintf(
                    json.data(),
                    json.size(),
                    "{\"type\":\"link\",\"rx_frames\":%llu,\"bad_crc\":%llu,\"malformed\":%llu,"
                    "\"clients\":%zu}",
                    static_cast<unsigned long long>(decoder.decoded_count()),
                    static_cast<unsigned long long>(decoder.bad_crc_count()),
                    static_cast<unsigned long long>(decoder.malformed_count()),
                    server.client_count());
                if (written > 0) {
                    server.broadcast_text(std::string_view(json.data(),
                                                           std::min(static_cast<std::size_t>(written),
                                                                    json.size() - 1)));
                }
            }
            last_link_stats = now;
        }
    }

    server.stop();
    udp.close();
    std::cout << "[flightlink-web] stopped\n";
    return 0;
}
