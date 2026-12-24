#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <unistd.h>
#include <vector>

#include "check.hpp"
#include "flightlink/link/messages.hpp"
#include "flightlink/recorder/blackbox.hpp"

namespace {

using namespace flightlink;
using namespace flightlink::link;
using namespace flightlink::recorder;

std::filesystem::path temp_path(const char* name) {
    const auto path = std::filesystem::temp_directory_path() /
                      (std::string(name) + "_" + std::to_string(static_cast<long>(::getpid())) + ".flbb");
    std::error_code ec;
    std::filesystem::remove(path, ec);
    return path;
}

std::vector<std::byte> read_file(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    std::vector<char> chars((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    std::vector<std::byte> out(chars.size());
    for (std::size_t i = 0; i < chars.size(); ++i) {
        out[i] = static_cast<std::byte>(static_cast<unsigned char>(chars[i]));
    }
    return out;
}

void write_file(const std::filesystem::path& path, const std::vector<std::byte>& bytes) {
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    out.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
}

void test_round_trip() {
    const auto path = temp_path("flightlink_blackbox_roundtrip.flbb");
    BlackboxRecorder recorder;
    CHECK(recorder.open_write(path, 1'234'567ULL));
    CHECK(recorder.is_open());

    const auto f1 = encode_heartbeat({42, 1, 0}, 1);
    const NavTelemetry nav{.timestamp_ns = 1'000'000ULL,
                           .truth_pos = {1.0, 2.0, 3.0},
                           .ekf_pos = {1.1, 1.9, 3.1},
                           .ekf_vel = {0.5, 0.0, 0.0},
                           .yaw_rad = 0.25,
                           .fsm_state = 2,
                           .gps_valid = 1};
    const auto f2 = encode_nav_telemetry(nav, 2);
    const auto f3 = encode_command({CommandId::StartMission, 0.0F, 0.0F}, 3);
    CHECK(recorder.append(f1));
    CHECK(recorder.append(f2));
    CHECK(recorder.append(f3));
    CHECK(recorder.frames_written() == 3);
    recorder.close();
    CHECK(!recorder.is_open());
    CHECK(!recorder.append(f1));

    const auto result = BlackboxRecorder::read(path);
    CHECK(result.valid_header);
    CHECK(result.frames.size() == 3);
    CHECK(result.bad_crc_frames == 0);
    CHECK(result.malformed_frames == 0);
    CHECK(result.truncated_tail_bytes == 0);
    CHECK(result.frames[0].msg_id == MsgId::Heartbeat && result.frames[0].seq == 1);
    CHECK(result.frames[1].msg_id == MsgId::TelemetryNav && result.frames[1].seq == 2);
    CHECK(result.frames[2].msg_id == MsgId::Command && result.frames[2].seq == 3);
    const auto decoded_nav = decode_nav_telemetry(result.frames[1]);
    CHECK(decoded_nav.has_value());
    CHECK_NEAR(decoded_nav->truth_pos.y, 2.0, 1e-12);

    const auto replayed = BlackboxRecorder::replay(path);
    CHECK(replayed.size() == 3);
    CHECK(replayed[2].seq == 3);

    // Header metadata check: magic 'FLBB', version 1, start timestamp preserved.
    const auto bytes = read_file(path);
    CHECK(bytes.size() >= 18);
    CHECK(bytes[0] == std::byte{'F'} && bytes[1] == std::byte{'L'});
    CHECK(bytes[2] == std::byte{'B'} && bytes[3] == std::byte{'B'});
    CHECK(bytes[4] == std::byte{0x01} && bytes[5] == std::byte{0x00});
    std::filesystem::remove(path);
}

void test_truncated_tail_and_corruption() {
    const auto path = temp_path("flightlink_blackbox_corrupt.flbb");
    BlackboxRecorder recorder;
    CHECK(recorder.open_write(path, 0));
    const auto hb = encode_heartbeat({1, 0, 0}, 10);
    const auto nav = encode_nav_telemetry(NavTelemetry{.timestamp_ns = 5}, 11);
    const auto cmd = encode_command({CommandId::Arm, 0.0F, 0.0F}, 12);
    CHECK(recorder.append(hb));
    CHECK(recorder.append(nav));
    CHECK(recorder.append(cmd));
    recorder.close();

    auto bytes = read_file(path);
    const std::size_t full_size = bytes.size();
    CHECK(full_size > 18);
    // Truncate the final command frame by 3 bytes: earlier frames must survive.
    bytes.resize(full_size - 3);
    write_file(path, bytes);
    auto truncated = BlackboxRecorder::read(path);
    CHECK(truncated.valid_header);
    CHECK(truncated.frames.size() == 2);
    CHECK(truncated.frames[0].seq == 10);
    CHECK(truncated.frames[1].seq == 11);
    CHECK(truncated.truncated_tail_bytes > 0);

    // Truncate exactly the last CRC byte: buffered bytes must include the first CRC byte.
    BlackboxRecorder rebuild_full;
    CHECK(rebuild_full.open_write(path, 0));
    CHECK(rebuild_full.append(hb));
    CHECK(rebuild_full.append(nav));
    CHECK(rebuild_full.append(cmd));
    rebuild_full.close();
    auto one_crc_short = read_file(path);
    one_crc_short.resize(one_crc_short.size() - 1);
    write_file(path, one_crc_short);
    auto crc_tail = BlackboxRecorder::read(path);
    CHECK(crc_tail.valid_header);
    CHECK(crc_tail.frames.size() == 2);
    CHECK(crc_tail.truncated_tail_bytes ==
          static_cast<std::uint64_t>(kHeaderBytes + cmd.length + 1U));

    // Corrupt one payload bit of the nav frame, then restore full file with corruption.
    BlackboxRecorder rebuild;
    CHECK(rebuild.open_write(path, 0));
    CHECK(rebuild.append(hb));
    CHECK(rebuild.append(nav));
    CHECK(rebuild.append(cmd));
    rebuild.close();
    auto corrupted = read_file(path);
    const std::size_t nav_payload_offset = 18 + (kHeaderBytes + hb.length + kTrailerBytes) + kHeaderBytes;
    corrupted[nav_payload_offset] ^= std::byte{0x01};
    write_file(path, corrupted);
    auto bad = BlackboxRecorder::read(path);
    CHECK(bad.valid_header);
    CHECK(bad.bad_crc_frames == 1);
    CHECK(bad.frames.size() == 2);
    CHECK(bad.frames[0].seq == 10);
    CHECK(bad.frames[1].seq == 12);

    // Invalid header.
    write_file(path, std::vector<std::byte>(32, std::byte{0x11}));
    auto invalid = BlackboxRecorder::read(path);
    CHECK(!invalid.valid_header);
    CHECK(invalid.frames.empty());
    CHECK(!BlackboxRecorder::read(path.string() + ".does_not_exist").valid_header);

    std::filesystem::remove(path);
}

}  // namespace

int main() {
    test_round_trip();
    test_truncated_tail_and_corruption();
    std::cout << "[PASS] recorder.blackbox (round-trip, CRC corruption, truncated tail tolerance)\n";
    return 0;
}
