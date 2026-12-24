#include <array>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <string_view>
#include <vector>

#include "check.hpp"
#include "flightlink/link/crc16.hpp"
#include "flightlink/link/fault_injector.hpp"
#include "flightlink/link/frame.hpp"
#include "flightlink/link/messages.hpp"

namespace {

using namespace flightlink;
using namespace flightlink::link;

std::span<const std::byte> as_bytes(std::string_view s) {
    return {reinterpret_cast<const std::byte*>(s.data()), s.size()};
}

void test_crc_known_vector() {
    CHECK(crc16_ccitt(as_bytes("123456789")) == 0x29B1U);
    CHECK(crc16_ccitt({}) == 0xFFFFU);
}

void test_frame_boundaries() {
    Frame max_frame{};
    max_frame.msg_id = MsgId::SensorRaw;
    max_frame.seq = 7;
    max_frame.length = static_cast<std::uint16_t>(kMaxPayloadBytes);
    for (std::size_t i = 0; i < kMaxPayloadBytes; ++i) {
        max_frame.payload[i] = static_cast<std::byte>(i & 0xFFU);
    }
    std::array<std::byte, kMaxFrameBytes> wire{};
    auto max_len = encode_frame(max_frame, wire);
    CHECK(max_len.has_value());
    CHECK(*max_len == kMaxFrameBytes);

    std::vector<std::byte> tiny(wire.begin(), wire.begin() + static_cast<std::ptrdiff_t>(*max_len - 1));
    CHECK(!encode_frame(max_frame, tiny).has_value());

    Frame empty{};
    empty.msg_id = MsgId::Heartbeat;
    empty.length = 0;
    auto empty_len = encode_frame(empty, wire);
    CHECK(empty_len.has_value());
    CHECK(*empty_len == kHeaderBytes + kTrailerBytes);

    Frame too_big{};
    too_big.length = static_cast<std::uint16_t>(kMaxPayloadBytes + 1);
    CHECK(!encode_frame(too_big, wire).has_value());

    FrameDecoder decoder;
    std::vector<Frame> out;
    auto len = empty_len.value();
    decoder.feed(std::span<const std::byte>(wire.data(), len), [&](const Frame& f) { out.push_back(f); });
    CHECK(out.size() == 1);
    CHECK(out[0].msg_id == MsgId::Heartbeat);
    CHECK(out[0].length == 0);
}

void test_stream_decoder_fragmentation_and_corruption() {
    Frame tx{};
    tx.msg_id = MsgId::TelemetryNav;
    tx.seq = 42;
    tx.length = 4;
    tx.payload[0] = std::byte{0xDE};
    tx.payload[1] = std::byte{0xAD};
    tx.payload[2] = std::byte{0xBE};
    tx.payload[3] = std::byte{0xEF};

    std::array<std::byte, kMaxFrameBytes> wire{};
    auto encoded_len = encode_frame(tx, wire);
    CHECK(encoded_len.has_value());
    const auto len = *encoded_len;

    std::vector<std::byte> stream{std::byte{0x00}, std::byte{0x46}, std::byte{0x99}};
    stream.insert(stream.end(), wire.begin(), wire.begin() + static_cast<std::ptrdiff_t>(len));

    std::vector<std::byte> corrupted(wire.begin(), wire.begin() + static_cast<std::ptrdiff_t>(len));
    corrupted[kHeaderBytes] ^= std::byte{0x01};
    stream.insert(stream.end(), corrupted.begin(), corrupted.end());
    stream.insert(stream.end(), wire.begin(), wire.begin() + static_cast<std::ptrdiff_t>(len));

    // Bad version + oversized length are rejected before payload allocation/copy.
    std::vector<std::byte> bad_version(wire.begin(), wire.begin() + static_cast<std::ptrdiff_t>(kHeaderBytes));
    bad_version[2] = std::byte{0x7F};
    stream.insert(stream.end(), bad_version.begin(), bad_version.end());

    FrameDecoder decoder;
    std::vector<Frame> decoded;
    for (std::byte b : stream) {
        std::array<std::byte, 1> chunk{b};
        decoder.feed(chunk, [&](const Frame& f) { decoded.push_back(f); });
    }

    CHECK(decoded.size() == 2);
    CHECK(decoder.bad_crc_count() == 1);
    CHECK(decoder.malformed_count() >= 1);
    CHECK(decoder.decoded_count() == 2);
    CHECK(decoded[0].seq == 42 && decoded[1].seq == 42);
    CHECK(decoded[0].length == 4 && decoded[0].payload[3] == std::byte{0xEF});
    CHECK(decoder.buffered_bytes() == 0);
}

void test_message_codecs() {
    const HeartbeatMessage hb{123456789ULL, 3, 0xAA};
    auto hb_frame = encode_heartbeat(hb, 11);
    CHECK(hb_frame.msg_id == MsgId::Heartbeat);
    CHECK(hb_frame.seq == 11);
    auto hb_out = decode_heartbeat(hb_frame);
    CHECK(hb_out.has_value());
    CHECK(hb_out->timestamp_ns == hb.timestamp_ns);
    CHECK(hb_out->state == hb.state);
    CHECK(hb_out->flags == hb.flags);
    CHECK(!decode_command(hb_frame).has_value());

    NavTelemetry nav{};
    nav.timestamp_ns = 999;
    nav.truth_pos = {1.5, -2.25, 10.75};
    nav.ekf_pos = {1.4, -2.2, 10.6};
    nav.ekf_vel = {0.5, 0.25, -0.125};
    nav.yaw_rad = 1.25;
    nav.fsm_state = 2;
    nav.gps_valid = 1;
    auto nav_frame = encode_nav_telemetry(nav, 12);
    auto nav_out = decode_nav_telemetry(nav_frame);
    CHECK(nav_out.has_value());
    CHECK(nav_out->timestamp_ns == 999);
    CHECK_NEAR(nav_out->truth_pos.x, 1.5, 1e-12);
    CHECK_NEAR(nav_out->truth_pos.y, -2.25, 1e-12);
    CHECK_NEAR(nav_out->truth_pos.z, 10.75, 1e-12);
    CHECK_NEAR(nav_out->ekf_pos.z, 10.6, 1e-12);
    CHECK_NEAR(nav_out->ekf_vel.y, 0.25, 1e-12);
    CHECK_NEAR(nav_out->yaw_rad, 1.25, 1e-12);
    CHECK(nav_out->fsm_state == 2 && nav_out->gps_valid == 1);

    SensorRawMessage raw{};
    raw.timestamp_ns = 555;
    raw.accel_mps2 = {0.1, -0.2, 0.3};
    raw.gyro_rps = {0.01, -0.02, 0.03};
    raw.gps_pos_m = {12.0, 34.0, 56.0};
    raw.baro_alt_m = 55.5;
    raw.has_gps_fix = true;
    auto raw_out = decode_sensor_raw(encode_sensor_raw(raw));
    CHECK(raw_out.has_value());
    CHECK_NEAR(raw_out->accel_mps2.y, -0.2, 1e-6);
    CHECK_NEAR(raw_out->gyro_rps.z, 0.03, 1e-6);
    CHECK_NEAR(raw_out->gps_pos_m.x, 12.0, 1e-12);
    CHECK_NEAR(raw_out->baro_alt_m, 55.5, 1e-12);
    CHECK(raw_out->has_gps_fix);

    CommandMessage cmd{CommandId::StartMission, 0.5F, -1.0F};
    auto cmd_out = decode_command(encode_command(cmd, 21));
    CHECK(cmd_out.has_value());
    CHECK(cmd_out->cmd == CommandId::StartMission);
    CHECK_NEAR(cmd_out->param0, 0.5, 1e-6);
    CHECK_NEAR(cmd_out->param1, -1.0, 1e-6);

    FaultInjectMessage fault{FaultType::GpsDeny, 1.0F, 8000};
    auto fault_out = decode_fault_inject(encode_fault_inject(fault, 22));
    CHECK(fault_out.has_value());
    CHECK(fault_out->fault_type == FaultType::GpsDeny);
    CHECK_NEAR(fault_out->magnitude, 1.0, 1e-6);
    CHECK(fault_out->duration_ms == 8000);

    AckMessage ack{77, static_cast<std::uint8_t>(AckResult::Ok)};
    auto ack_out = decode_ack(encode_ack(ack, 23));
    CHECK(ack_out.has_value());
    CHECK(ack_out->ack_seq == 77);
    CHECK(ack_out->result_code == static_cast<std::uint8_t>(AckResult::Ok));

    // Truncated payload must be rejected by typed decoders.
    Frame truncated = encode_command(cmd, 24);
    truncated.length = static_cast<std::uint16_t>(truncated.length - 1);
    CHECK(!decode_command(truncated).has_value());
}

void test_fault_injector() {
    std::vector<std::byte> packet(32, std::byte{0x00});

    FaultInjector always_drop({.seed = 1, .drop_rate = 1.0});
    CHECK(!always_drop.process(packet));
    CHECK(always_drop.dropped_packets() == 1);

    FaultInjector always_flip({.seed = 2, .bitflip_rate = 1.0});
    CHECK(always_flip.process(packet));
    CHECK(always_flip.flipped_bits() == packet.size() * 8U);
    for (std::byte b : packet) {
        CHECK(b == std::byte{0xFF});
    }

    // Same seed => identical deterministic outcome stream.
    FaultConfig cfg{.seed = 99, .drop_rate = 0.25, .bitflip_rate = 0.01,
                    .duplicate_rate = 0.10, .reorder_rate = 0.10,
                    .base_latency_ms = 5.0, .jitter_ms = 2.0};
    FaultInjector a(cfg);
    FaultInjector b(cfg);
    for (int i = 0; i < 200; ++i) {
        std::vector<std::byte> pa(16, std::byte{0x5A});
        std::vector<std::byte> pb(16, std::byte{0x5A});
        const auto oa = a.inject(pa);
        const auto ob = b.inject(pb);
        CHECK(oa.delivered == ob.delivered);
        CHECK(oa.duplicate == ob.duplicate);
        CHECK(oa.reordered == ob.reordered);
        CHECK(oa.delay_us == ob.delay_us);
        CHECK(oa.bits_flipped == ob.bits_flipped);
        CHECK(pa == pb);
    }
    CHECK(a.dropped_packets() > 0);
    CHECK(a.duplicated_packets() > 0);
    CHECK(a.reordered_packets() > 0);
    CHECK(a.flipped_bits() > 0);
    CHECK(a.dropped_packets() == b.dropped_packets());

    // Runtime rate changes keep the PRNG/counters and clamp invalid rates.
    FaultInjector dynamic({.seed = 5});
    std::vector<std::byte> p(4, std::byte{0x00});
    CHECK(dynamic.process(p));
    dynamic.set_rates(1.0, 0.0);
    CHECK(!dynamic.process(p));
    CHECK(dynamic.dropped_packets() == 1);
    dynamic.set_rates(0.0, 1.0);
    CHECK(dynamic.process(p));
    CHECK(p[0] == std::byte{0xFF});
    CHECK(dynamic.flipped_bits() == 32);
    dynamic.set_rates(-1.0, 2.0);
    std::vector<std::byte> q(2, std::byte{0x00});
    CHECK(dynamic.process(q));  // drop clamped to 0, bitflip clamped to 1
    CHECK(q[0] == std::byte{0xFF} && q[1] == std::byte{0xFF});
    CHECK(dynamic.flipped_bits() == 48);
}

void test_decoder_truncation_and_resync() {
    Frame frame{};
    frame.msg_id = MsgId::TelemetryNav;
    frame.seq = 9;
    frame.length = 5;
    for (std::size_t i = 0; i < frame.length; ++i) {
        frame.payload[i] = static_cast<std::byte>(i + 1U);
    }
    std::array<std::byte, kMaxFrameBytes> wire{};
    const auto encoded = encode_frame(frame, wire);
    CHECK(encoded.has_value());
    const std::size_t total = *encoded;

    // buffered_bytes() must match the exact number of bytes fed for every truncation point.
    for (std::size_t cut = 1; cut < total; ++cut) {
        FrameDecoder partial;
        const std::size_t fed = total - cut;
        partial.feed(std::span<const std::byte>(wire.data(), fed), [](const Frame&) {});
        CHECK(partial.buffered_bytes() == fed);
    }

    // Malformed header whose last byte is 'F' must keep it as a potential magic byte.
    std::array<std::byte, kHeaderBytes> bad_header{};
    bad_header[0] = kMagic0;
    bad_header[1] = kMagic1;
    bad_header[2] = std::byte{0x02};  // invalid version
    bad_header[3] = std::byte{0x01};
    bad_header[4] = std::byte{0x00};
    bad_header[5] = std::byte{0x00};
    bad_header[6] = std::byte{0x00};
    bad_header[7] = std::byte{0x46};  // 'F' at end of malformed header
    std::vector<std::byte> stream(bad_header.begin(), bad_header.end());
    stream.insert(stream.end(), wire.begin(), wire.begin() + static_cast<std::ptrdiff_t>(total));
    FrameDecoder resync;
    std::vector<Frame> out;
    resync.feed(stream, [&](const Frame& f) { out.push_back(f); });
    CHECK(resync.malformed_count() == 1);
    CHECK(out.size() == 1);
    CHECK(out[0].seq == 9);

    // Bad CRC whose high byte is 'F' must also allow the next valid frame to resync.
    std::vector<std::byte> corrupt(wire.begin(), wire.begin() + static_cast<std::ptrdiff_t>(total));
    corrupt[total - 1] = std::byte{0x46};
    corrupt[total - 2] ^= std::byte{0x01};
    std::vector<std::byte> stream2 = corrupt;
    stream2.insert(stream2.end(), wire.begin(), wire.begin() + static_cast<std::ptrdiff_t>(total));
    FrameDecoder crc_resync;
    std::vector<Frame> out2;
    crc_resync.feed(stream2, [&](const Frame& f) { out2.push_back(f); });
    CHECK(crc_resync.bad_crc_count() == 1);
    CHECK(out2.size() == 1);
    CHECK(out2[0].seq == 9);
}

}  // namespace

int main() {
    test_crc_known_vector();
    test_frame_boundaries();
    test_stream_decoder_fragmentation_and_corruption();
    test_message_codecs();
    test_fault_injector();
    test_decoder_truncation_and_resync();
    std::cout << "[PASS] link.protocol (CRC, framing, fragmentation, typed codecs, fault injection, resync)\n";
    return 0;
}
