#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <memory>
#include <poll.h>
#include <random>
#include <span>
#include <string>
#include <string_view>
#include <thread>

#include "flightlink/core/jitter_stats.hpp"
#include "flightlink/core/ring_buffer.hpp"
#include "flightlink/fcs/failsafe_fsm.hpp"
#include "flightlink/link/fault_injector.hpp"
#include "flightlink/link/frame.hpp"
#include "flightlink/link/messages.hpp"
#include "flightlink/link/udp_transport.hpp"
#include "flightlink/recorder/blackbox.hpp"
#include "flightlink/sim/flight_simulator.hpp"

namespace {

using Clock = std::chrono::steady_clock;

volatile std::sig_atomic_t g_stop = 0;

void handle_signal(int) {
    g_stop = 1;
}

struct Options {
    std::uint16_t listen_port = 9000;
    std::uint16_t remote_port = 9001;
    std::string remote_host = "127.0.0.1";
    std::string bind_host = "127.0.0.1";
    int rate_hz = 100;
    double duration_s = 0.0;
    std::uint64_t seed = 42;
    bool auto_mission = false;
    bool no_net = false;
    std::string blackbox_path{};
};

void print_usage(std::ostream& out) {
    out << "Usage: flightlink-uav [options]\n"
        << "  --listen-port <port>   UDP port for GCS commands/heartbeats (default 9000)\n"
        << "  --bind-host <host>     Local UDP bind address (default 127.0.0.1; 0.0.0.0 for LAN)\n"
        << "  --remote-host <host>   Telemetry destination host (default 127.0.0.1)\n"
        << "  --remote-port <port>   Telemetry destination port (default 9001)\n"
        << "  --rate <hz>            Fixed control loop rate (default 100)\n"
        << "  --duration-s <sec>     Run duration, 0 = until SIGINT (default 0)\n"
        << "  --seed <n>             Deterministic sensor/fault seed (default 42)\n"
        << "  --blackbox <path>      Record clean telemetry to a CRC-protected .flbb file\n"
        << "  --auto-mission         Auto arm/start mission without GCS (demo)\n"
        << "  --no-net               Run the flight loop without network I/O\n";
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

bool parse_double(std::string_view text, double& out) {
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

bool parse_options(int argc, char** argv, Options& options) {
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg = argv[i];
        const auto need_value = [&](std::string_view& value) -> bool {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for " << arg << "\n";
                return false;
            }
            value = argv[++i];
            return true;
        };

        std::string_view value;
        if (arg == "--help" || arg == "-h") {
            print_usage(std::cout);
            std::exit(0);
        } else if (arg == "--auto-mission") {
            options.auto_mission = true;
        } else if (arg == "--no-net") {
            options.no_net = true;
        } else if (arg == "--listen-port") {
            if (!need_value(value)) return false;
            std::uint64_t parsed = 0;
            if (!parse_u64(value, parsed) || parsed == 0 || parsed > 65535) {
                std::cerr << "Invalid --listen-port: " << value << "\n";
                return false;
            }
            options.listen_port = static_cast<std::uint16_t>(parsed);
        } else if (arg == "--remote-port") {
            if (!need_value(value)) return false;
            std::uint64_t parsed = 0;
            if (!parse_u64(value, parsed) || parsed == 0 || parsed > 65535) {
                std::cerr << "Invalid --remote-port: " << value << "\n";
                return false;
            }
            options.remote_port = static_cast<std::uint16_t>(parsed);
        } else if (arg == "--remote-host") {
            if (!need_value(value)) return false;
            options.remote_host = std::string(value);
        } else if (arg == "--bind-host") {
            if (!need_value(value)) return false;
            options.bind_host = std::string(value);
        } else if (arg == "--rate") {
            if (!need_value(value)) return false;
            std::uint64_t parsed = 0;
            if (!parse_u64(value, parsed) || parsed == 0 || parsed > 1000) {
                std::cerr << "Invalid --rate: " << value << "\n";
                return false;
            }
            options.rate_hz = static_cast<int>(parsed);
        } else if (arg == "--duration-s") {
            if (!need_value(value)) return false;
            if (!parse_double(value, options.duration_s) || options.duration_s < 0.0) {
                std::cerr << "Invalid --duration-s: " << value << "\n";
                return false;
            }
        } else if (arg == "--seed") {
            if (!need_value(value)) return false;
            if (!parse_u64(value, options.seed)) {
                std::cerr << "Invalid --seed: " << value << "\n";
                return false;
            }
        } else if (arg == "--blackbox") {
            if (!need_value(value)) return false;
            options.blackbox_path = std::string(value);
        } else {
            std::cerr << "Unknown argument: " << arg << "\n";
            return false;
        }
    }
    return true;
}

using FrameRing = flightlink::core::RingBuffer<flightlink::link::Frame, 256>;

struct OutboundPacket {
    std::array<std::byte, flightlink::link::kMaxFrameBytes> bytes{};
    std::size_t size = 0;
};
using PacketRing = flightlink::core::RingBuffer<OutboundPacket, 256>;

bool encode_packet(const flightlink::link::Frame& frame, OutboundPacket& packet) noexcept {
    const auto encoded = flightlink::link::encode_frame(frame, packet.bytes);
    if (!encoded.has_value()) {
        return false;
    }
    packet.size = *encoded;
    return true;
}

struct IoStats {
    std::uint64_t tx_frames_sent = 0;
    std::uint64_t tx_frames_dropped = 0;
    std::uint64_t rx_frames_received = 0;
    std::uint64_t rx_frames_dropped = 0;
    std::uint64_t bad_crc_frames = 0;
    std::uint64_t malformed_frames = 0;
};

void io_loop(
    std::stop_token stop_token,
    flightlink::link::UdpTransport& udp,
    PacketRing& tx_ring,
    FrameRing& rx_ring,
    IoStats& stats) {
    using namespace flightlink;
    link::FrameDecoder decoder;
    std::array<std::byte, 4096> receive_buffer{};

    while (!stop_token.stop_requested()) {
        while (auto packet = tx_ring.pop()) {
            if (packet->size != 0 && udp.send(std::span<const std::byte>(packet->bytes.data(), packet->size))) {
                ++stats.tx_frames_sent;
            } else {
                ++stats.tx_frames_dropped;
            }
        }

        pollfd pfd{};
        pfd.fd = udp.fd();
        pfd.events = POLLIN;
        const int ready = ::poll(&pfd, 1, 5);
        if (ready <= 0) {
            continue;
        }

        for (;;) {
            const std::size_t received = udp.receive(receive_buffer);
            if (received == 0) {
                break;
            }
            decoder.feed(
                std::span<const std::byte>(receive_buffer.data(), received),
                [&](const link::Frame& frame) {
                    if (rx_ring.push(frame)) {
                        ++stats.rx_frames_received;
                    } else {
                        ++stats.rx_frames_dropped;
                    }
                });
        }
    }

    // Best-effort drain of queued outbound wire packets on shutdown.
    while (auto packet = tx_ring.pop()) {
        if (packet->size != 0 && udp.send(std::span<const std::byte>(packet->bytes.data(), packet->size))) {
            ++stats.tx_frames_sent;
        } else {
            ++stats.tx_frames_dropped;
        }
    }
    stats.bad_crc_frames = decoder.bad_crc_count();
    stats.malformed_frames = decoder.malformed_count();
}

struct DownlinkFaultState {
    flightlink::link::FaultInjector injector;
    flightlink::TimestampNs until_ns = 0;

    explicit DownlinkFaultState(std::uint64_t seed)
        : injector(make_config(seed)) {}

    static flightlink::link::FaultConfig make_config(std::uint64_t seed) {
        flightlink::link::FaultConfig config{};
        config.seed = seed;
        return config;
    }

    void set(double drop_rate, double bitflip_rate, flightlink::TimestampNs now_ns, double duration_s) {
        injector.set_rates(drop_rate, bitflip_rate);
        if (!std::isfinite(duration_s) || !(duration_s > 0.0)) {
            injector.set_rates(0.0, 0.0);
            until_ns = 0;
            return;
        }
        const double clamped = std::min(duration_s, 1.0e6);
        const auto ns = static_cast<flightlink::TimestampNs>(std::llround(clamped * 1.0e9));
        const auto max = std::numeric_limits<flightlink::TimestampNs>::max();
        const auto end = (ns > max - now_ns) ? max : now_ns + ns;
        until_ns = std::max(until_ns, end);
    }

    void expire(flightlink::TimestampNs now_ns) noexcept {
        if (now_ns >= until_ns) {
            injector.set_rates(0.0, 0.0);
        }
    }
};

bool enqueue_encoded_frame(
    PacketRing& ring,
    const flightlink::link::Frame& frame,
    std::uint64_t& dropped) {
    OutboundPacket packet;
    if (!encode_packet(frame, packet) || !ring.push(packet)) {
        ++dropped;
        return false;
    }
    return true;
}

void handle_incoming_frame(
    const flightlink::link::Frame& frame,
    flightlink::TimestampNs now_ns,
    flightlink::sim::FlightSimulator& simulator,
    DownlinkFaultState& downlink_fault,
    PacketRing& tx_ring,
    std::uint16_t& tx_seq,
    std::uint64_t& tx_dropped) {
    using namespace flightlink;

    if (const auto heartbeat = link::decode_heartbeat(frame); heartbeat.has_value()) {
        simulator.note_gcs_heartbeat(now_ns);
        return;
    }

    if (const auto cmd = link::decode_command(frame); cmd.has_value()) {
        link::AckResult ack = link::AckResult::Ok;
        switch (cmd->cmd) {
            case link::CommandId::Arm:
                simulator.request_arm();
                break;
            case link::CommandId::Disarm:
                simulator.request_disarm();
                break;
            case link::CommandId::StartMission:
                simulator.request_start_mission();
                break;
            case link::CommandId::TriggerRtl:
                simulator.request_trigger_rtl();
                break;
            case link::CommandId::EmergencyLand:
                simulator.request_emergency_land();
                break;
            default:
                ack = link::AckResult::UnknownCommand;
                break;
        }
        const auto ack_frame = link::encode_ack(
            link::AckMessage{frame.seq, static_cast<std::uint8_t>(ack)}, tx_seq++);
        (void)enqueue_encoded_frame(tx_ring, ack_frame, tx_dropped);
        return;
    }

    if (const auto fault = link::decode_fault_inject(frame); fault.has_value()) {
        link::AckResult ack = link::AckResult::Ok;
        const double duration_s = static_cast<double>(fault->duration_ms) / 1000.0;
        switch (fault->fault_type) {
            case link::FaultType::GpsDeny:
                simulator.request_gps_deny(now_ns, duration_s);
                break;
            case link::FaultType::WindGust:
                simulator.request_wind_gust(
                    now_ns, Vec3{static_cast<double>(fault->magnitude), 0.0, 0.0}, duration_s);
                break;
            case link::FaultType::PacketLoss:
                downlink_fault.set(static_cast<double>(fault->magnitude), 0.0, now_ns, duration_s);
                break;
            case link::FaultType::BitFlip:
                downlink_fault.set(0.0, static_cast<double>(fault->magnitude), now_ns, duration_s);
                break;
            default:
                ack = link::AckResult::Rejected;
                break;
        }
        const auto ack_frame = link::encode_ack(
            link::AckMessage{frame.seq, static_cast<std::uint8_t>(ack)}, tx_seq++);
        (void)enqueue_encoded_frame(tx_ring, ack_frame, tx_dropped);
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

    sim::FlightSimulatorConfig sim_config{};
    sim_config.seed = options.seed;
    sim::FlightSimulator simulator(sim_config);

    link::UdpTransport udp;
    PacketRing tx_ring;
    FrameRing rx_ring;
    FrameRing recorder_ring;
    IoStats io_stats{};
    std::unique_ptr<std::jthread> io_thread;
    const bool record_enabled = !options.blackbox_path.empty();
    recorder::BlackboxRecorder recorder;
    std::unique_ptr<std::jthread> recorder_thread;
    if (record_enabled) {
        if (!recorder.open_write(options.blackbox_path, 0)) {
            std::cerr << "[flightlink-uav] failed to open blackbox output: " << options.blackbox_path
                      << "\n";
            return 1;
        }
        recorder_thread = std::make_unique<std::jthread>([&](std::stop_token stop_token) {
            std::uint64_t written = 0;
            while (!stop_token.stop_requested()) {
                bool did_work = false;
                while (auto frame = recorder_ring.pop()) {
                    if (recorder.append(*frame)) {
                        ++written;
                    }
                    did_work = true;
                    if ((written % 64U) == 0U) {
                        recorder.flush();
                    }
                }
                if (!did_work) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
            }
            while (auto frame = recorder_ring.pop()) {
                if (recorder.append(*frame)) {
                    ++written;
                }
            }
            recorder.flush();
            recorder.close();
            std::printf("[flightlink-uav] recorder wrote %llu frames to %s\n",
                        static_cast<unsigned long long>(written), options.blackbox_path.c_str());
        });
    }

    if (!options.no_net) {
        if (!udp.open(options.listen_port, options.remote_host, options.remote_port, options.bind_host)) {
            std::cerr << "[flightlink-uav] failed to open UDP endpoint (bind=" << options.bind_host
                      << ":" << options.listen_port << ", remote=" << options.remote_host << ":"
                      << options.remote_port << ")\n";
            return 1;
        }
        io_thread = std::make_unique<std::jthread>([&](std::stop_token stop_token) {
            io_loop(stop_token, udp, tx_ring, rx_ring, io_stats);
        });
        std::cout << "[flightlink-uav] listening on UDP " << options.listen_port << ", telemetry -> "
                  << options.remote_host << ":" << options.remote_port << " @ " << options.rate_hz
                  << " Hz\n";
    } else {
        std::cout << "[flightlink-uav] --no-net mode @ " << options.rate_hz << " Hz\n";
    }

    const double dt_s = 1.0 / static_cast<double>(options.rate_hz);
    const auto period = std::chrono::nanoseconds(
        static_cast<std::int64_t>(std::llround(1.0e9 / static_cast<double>(options.rate_hz))));
    const auto start = Clock::now();
    auto next_tick = start;

    core::JitterStats jitter;
    jitter.reserve(options.duration_s > 0.0
                       ? static_cast<std::size_t>(options.duration_s * static_cast<double>(options.rate_hz)) + 1U
                       : 4096U);

    DownlinkFaultState downlink_fault(options.seed ^ std::uint64_t{0x9E3779B97F4A7C15ULL});
    std::uint16_t tx_seq = 0;
    std::uint64_t telemetry_frames_pushed = 0;
    std::uint64_t tx_ring_dropped = 0;
    std::uint64_t recorder_ring_dropped = 0;
    const auto transmit_frame = [&](const link::Frame& frame) {
        OutboundPacket packet;
        if (!encode_packet(frame, packet)) {
            ++tx_ring_dropped;
            return;
        }
        const auto outcome = downlink_fault.injector.inject(
            std::span<std::byte>(packet.bytes.data(), packet.size));
        if (!outcome.delivered) {
            return;
        }
        if (tx_ring.push(packet)) {
            ++telemetry_frames_pushed;
        } else {
            ++tx_ring_dropped;
        }
    };
    std::uint64_t overrun_ticks = 0;
    std::uint64_t ticks = 0;
    bool auto_armed = false;
    bool auto_mission_started = false;
    fcs::FlightState last_state = simulator.fsm_state();
    const std::uint64_t sensor_period = static_cast<std::uint64_t>(std::max(1, options.rate_hz / 20));

    while (!g_stop) {
        const auto wall = Clock::now();
        if (options.duration_s > 0.0) {
            const double elapsed_s = std::chrono::duration<double>(wall - start).count();
            if (elapsed_s >= options.duration_s) {
                break;
            }
        }
        if (next_tick > wall) {
            std::this_thread::sleep_until(next_tick);
        }
        const auto wake = Clock::now();
        if (wake > next_tick + period) {
            ++overrun_ticks;
        }
        const auto loop_start = wake;
        const TimestampNs now_ns = static_cast<TimestampNs>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(wake - start).count());

        if (!options.no_net) {
            while (auto incoming = rx_ring.pop()) {
                handle_incoming_frame(
                    *incoming, now_ns, simulator, downlink_fault, tx_ring, tx_seq, tx_ring_dropped);
            }
        }

        if (options.auto_mission) {
            simulator.note_gcs_heartbeat(now_ns);
            if (!auto_armed && now_ns >= 100'000'000ULL) {
                simulator.request_arm();
                auto_armed = true;
            }
            if (!auto_mission_started && now_ns >= 200'000'000ULL) {
                simulator.request_start_mission();
                auto_mission_started = true;
            }
        }

        downlink_fault.expire(now_ns);
        simulator.step(now_ns, dt_s);

        if (simulator.fsm_state() != last_state) {
            std::printf(
                "[flightlink-uav] t=%.3f s FSM %s -> %s\n",
                static_cast<double>(now_ns) * 1.0e-9,
                fcs::to_string(last_state).data(),
                fcs::to_string(simulator.fsm_state()).data());
            last_state = simulator.fsm_state();
        }

        if (!options.no_net || record_enabled) {
            // Nav telemetry at control rate.
            link::Frame nav_frame = link::encode_nav_telemetry(simulator.nav_telemetry(), tx_seq++);
            if (record_enabled) {
                if (!recorder_ring.push(nav_frame)) {
                    ++recorder_ring_dropped;
                }
            }
            if (!options.no_net) {
                transmit_frame(nav_frame);
            }

            // Raw sensors at 20 Hz.
            if (ticks % sensor_period == 0) {
                const auto& s = simulator.last_sensor();
                link::SensorRawMessage raw{};
                raw.timestamp_ns = s.timestamp_ns;
                raw.accel_mps2 = s.accel_mps2;
                raw.gyro_rps = s.gyro_rps;
                raw.gps_pos_m = s.gps_pos_m;
                raw.baro_alt_m = s.baro_alt_m;
                raw.has_gps_fix = s.has_gps_fix;
                link::Frame raw_frame = link::encode_sensor_raw(raw, tx_seq++);
                if (record_enabled) {
                    if (!recorder_ring.push(raw_frame)) {
                        ++recorder_ring_dropped;
                    }
                }
                if (!options.no_net) {
                    transmit_frame(raw_frame);
                }
            }

            // Heartbeat at 1 Hz.
            if (ticks % static_cast<std::uint64_t>(options.rate_hz) == 0) {
                link::HeartbeatMessage hb{};
                hb.timestamp_ns = now_ns;
                hb.state = static_cast<std::uint8_t>(simulator.fsm_state());
                hb.flags = simulator.last_sensor().has_gps_fix ? 0x01U : 0x00U;
                const link::Frame hb_frame = link::encode_heartbeat(hb, tx_seq++);
                if (record_enabled) {
                    if (!recorder_ring.push(hb_frame)) {
                        ++recorder_ring_dropped;
                    }
                }
                if (!options.no_net) {
                    transmit_frame(hb_frame);
                }
            }
        }

        const auto loop_end = Clock::now();
        const auto elapsed_us =
            std::chrono::duration_cast<std::chrono::microseconds>(loop_end - loop_start).count();
        jitter.record_us(elapsed_us > 0 ? static_cast<std::uint64_t>(elapsed_us) : 0ULL);

        ++ticks;
        next_tick += period;
    }

    if (io_thread) {
        io_thread->request_stop();
        io_thread->join();
    }
    if (recorder_thread) {
        recorder_thread->request_stop();
        recorder_thread->join();
    }
    udp.close();

    const auto summary = jitter.summarize();
    const auto& truth = simulator.truth().position_m;
    const auto& ekf_pos = simulator.nav_telemetry().ekf_pos;
    const double err = norm(ekf_pos - truth);
    std::printf(
        "[flightlink-uav] done | ticks=%llu state=%s pos=(%.2f, %.2f, %.2f) ekf_err=%.3f m "
        "loop_us[p50=%llu p95=%llu p99=%llu max=%llu] overruns=%llu\n",
        static_cast<unsigned long long>(ticks),
        fcs::to_string(simulator.fsm_state()).data(),
        truth.x,
        truth.y,
        truth.z,
        err,
        static_cast<unsigned long long>(summary.p50_us),
        static_cast<unsigned long long>(summary.p95_us),
        static_cast<unsigned long long>(summary.p99_us),
        static_cast<unsigned long long>(summary.max_us),
        static_cast<unsigned long long>(overrun_ticks));
    if (!options.no_net) {
        std::printf(
            "[flightlink-uav] link | sent_frames=%llu dropped_by_fault=%llu flipped_bits=%llu "
            "tx_dropped=%llu rx_dropped=%llu bad_crc=%llu malformed=%llu\n",
            static_cast<unsigned long long>(telemetry_frames_pushed),
            static_cast<unsigned long long>(downlink_fault.injector.dropped_packets()),
            static_cast<unsigned long long>(downlink_fault.injector.flipped_bits()),
            static_cast<unsigned long long>(tx_ring_dropped),
            static_cast<unsigned long long>(io_stats.rx_frames_dropped),
            static_cast<unsigned long long>(io_stats.bad_crc_frames),
            static_cast<unsigned long long>(io_stats.malformed_frames));
    }
    if (record_enabled) {
        std::printf("[flightlink-uav] recorder ring dropped=%llu\n",
                    static_cast<unsigned long long>(recorder_ring_dropped));
    }
    return 0;
}
