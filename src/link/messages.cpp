#include "flightlink/link/messages.hpp"

#include <algorithm>
#include <array>

#include "flightlink/link/byte_io.hpp"

namespace flightlink::link {

namespace {

constexpr bool payload_matches(const Frame& frame, MsgId expected_id, std::size_t expected_len) noexcept {
    return frame.msg_id == expected_id && frame.length == expected_len;
}

std::span<const std::byte> payload_span(const Frame& frame) noexcept {
    return {frame.payload.data(), frame.length};
}

std::span<std::byte> payload_span(Frame& frame) noexcept {
    return {frame.payload.data(), frame.length};
}

Frame make_frame(MsgId id, std::uint16_t seq, std::size_t payload_len) noexcept {
    Frame frame{};
    frame.msg_id = id;
    frame.seq = seq;
    frame.length = static_cast<std::uint16_t>(payload_len);
    return frame;
}

void write_vec3(std::span<std::byte> out, std::size_t offset, const Vec3& v) noexcept {
    write_f64_le(out, offset, v.x);
    write_f64_le(out, offset + 8, v.y);
    write_f64_le(out, offset + 16, v.z);
}

Vec3 read_vec3(std::span<const std::byte> in, std::size_t offset) noexcept {
    return Vec3{read_f64_le(in, offset), read_f64_le(in, offset + 8), read_f64_le(in, offset + 16)};
}

}  // namespace

Frame encode_heartbeat(const HeartbeatMessage& msg, std::uint16_t seq) noexcept {
    Frame frame = make_frame(MsgId::Heartbeat, seq, kHeartbeatPayloadBytes);
    const auto out = payload_span(frame);
    write_u64_le(out, 0, msg.timestamp_ns);
    write_u8(out, 8, msg.state);
    write_u8(out, 9, msg.flags);
    return frame;
}

std::optional<HeartbeatMessage> decode_heartbeat(const Frame& frame) noexcept {
    if (!payload_matches(frame, MsgId::Heartbeat, kHeartbeatPayloadBytes)) {
        return std::nullopt;
    }
    const auto in = payload_span(frame);
    HeartbeatMessage msg{};
    msg.timestamp_ns = read_u64_le(in, 0);
    msg.state = read_u8(in, 8);
    msg.flags = read_u8(in, 9);
    return msg;
}

Frame encode_nav_telemetry(const NavTelemetry& msg, std::uint16_t seq) noexcept {
    Frame frame = make_frame(MsgId::TelemetryNav, seq, kNavTelemetryPayloadBytes);
    const auto out = payload_span(frame);
    std::size_t offset = 0;
    write_u64_le(out, offset, msg.timestamp_ns);
    offset += 8;
    write_vec3(out, offset, msg.truth_pos);
    offset += 24;
    write_vec3(out, offset, msg.ekf_pos);
    offset += 24;
    write_vec3(out, offset, msg.ekf_vel);
    offset += 24;
    write_f64_le(out, offset, msg.yaw_rad);
    offset += 8;
    write_u8(out, offset, msg.fsm_state);
    write_u8(out, offset + 1, msg.gps_valid);
    return frame;
}

std::optional<NavTelemetry> decode_nav_telemetry(const Frame& frame) noexcept {
    if (!payload_matches(frame, MsgId::TelemetryNav, kNavTelemetryPayloadBytes)) {
        return std::nullopt;
    }
    const auto in = payload_span(frame);
    std::size_t offset = 0;
    NavTelemetry msg{};
    msg.timestamp_ns = read_u64_le(in, offset);
    offset += 8;
    msg.truth_pos = read_vec3(in, offset);
    offset += 24;
    msg.ekf_pos = read_vec3(in, offset);
    offset += 24;
    msg.ekf_vel = read_vec3(in, offset);
    offset += 24;
    msg.yaw_rad = read_f64_le(in, offset);
    offset += 8;
    msg.fsm_state = read_u8(in, offset);
    msg.gps_valid = read_u8(in, offset + 1);
    return msg;
}

Frame encode_sensor_raw(const SensorRawMessage& msg, std::uint16_t seq) noexcept {
    Frame frame = make_frame(MsgId::SensorRaw, seq, kSensorRawPayloadBytes);
    const auto out = payload_span(frame);
    std::size_t offset = 0;
    write_u64_le(out, offset, msg.timestamp_ns);
    offset += 8;
    write_vec3(out, offset, msg.accel_mps2);
    offset += 24;
    write_vec3(out, offset, msg.gyro_rps);
    offset += 24;
    write_vec3(out, offset, msg.gps_pos_m);
    offset += 24;
    write_f64_le(out, offset, msg.baro_alt_m);
    offset += 8;
    write_u8(out, offset, msg.has_gps_fix ? 1U : 0U);
    return frame;
}

std::optional<SensorRawMessage> decode_sensor_raw(const Frame& frame) noexcept {
    if (!payload_matches(frame, MsgId::SensorRaw, kSensorRawPayloadBytes)) {
        return std::nullopt;
    }
    const auto in = payload_span(frame);
    std::size_t offset = 0;
    SensorRawMessage msg{};
    msg.timestamp_ns = read_u64_le(in, offset);
    offset += 8;
    msg.accel_mps2 = read_vec3(in, offset);
    offset += 24;
    msg.gyro_rps = read_vec3(in, offset);
    offset += 24;
    msg.gps_pos_m = read_vec3(in, offset);
    offset += 24;
    msg.baro_alt_m = read_f64_le(in, offset);
    offset += 8;
    msg.has_gps_fix = read_u8(in, offset) != 0U;
    return msg;
}

Frame encode_command(const CommandMessage& msg, std::uint16_t seq) noexcept {
    Frame frame = make_frame(MsgId::Command, seq, kCommandPayloadBytes);
    const auto out = payload_span(frame);
    write_u8(out, 0, static_cast<std::uint8_t>(msg.cmd));
    write_f32_le(out, 1, msg.param0);
    write_f32_le(out, 5, msg.param1);
    return frame;
}

std::optional<CommandMessage> decode_command(const Frame& frame) noexcept {
    if (!payload_matches(frame, MsgId::Command, kCommandPayloadBytes)) {
        return std::nullopt;
    }
    const auto in = payload_span(frame);
    CommandMessage msg{};
    msg.cmd = static_cast<CommandId>(read_u8(in, 0));
    msg.param0 = read_f32_le(in, 1);
    msg.param1 = read_f32_le(in, 5);
    return msg;
}

Frame encode_fault_inject(const FaultInjectMessage& msg, std::uint16_t seq) noexcept {
    Frame frame = make_frame(MsgId::FaultInject, seq, kFaultInjectPayloadBytes);
    const auto out = payload_span(frame);
    write_u8(out, 0, static_cast<std::uint8_t>(msg.fault_type));
    write_f32_le(out, 1, msg.magnitude);
    write_u32_le(out, 5, msg.duration_ms);
    return frame;
}

std::optional<FaultInjectMessage> decode_fault_inject(const Frame& frame) noexcept {
    if (!payload_matches(frame, MsgId::FaultInject, kFaultInjectPayloadBytes)) {
        return std::nullopt;
    }
    const auto in = payload_span(frame);
    FaultInjectMessage msg{};
    msg.fault_type = static_cast<FaultType>(read_u8(in, 0));
    msg.magnitude = read_f32_le(in, 1);
    msg.duration_ms = read_u32_le(in, 5);
    return msg;
}

Frame encode_ack(const AckMessage& msg, std::uint16_t seq) noexcept {
    Frame frame = make_frame(MsgId::Ack, seq, kAckPayloadBytes);
    const auto out = payload_span(frame);
    write_u16_le(out, 0, msg.ack_seq);
    write_u8(out, 2, msg.result_code);
    return frame;
}

std::optional<AckMessage> decode_ack(const Frame& frame) noexcept {
    if (!payload_matches(frame, MsgId::Ack, kAckPayloadBytes)) {
        return std::nullopt;
    }
    const auto in = payload_span(frame);
    AckMessage msg{};
    msg.ack_seq = read_u16_le(in, 0);
    msg.result_code = read_u8(in, 2);
    return msg;
}

std::string_view to_string(CommandId cmd) noexcept {
    switch (cmd) {
        case CommandId::Arm: return "ARM";
        case CommandId::Disarm: return "DISARM";
        case CommandId::StartMission: return "START_MISSION";
        case CommandId::TriggerRtl: return "TRIGGER_RTL";
        case CommandId::EmergencyLand: return "EMERGENCY_LAND";
    }
    return "UNKNOWN";
}

std::string_view to_string(FaultType fault) noexcept {
    switch (fault) {
        case FaultType::GpsDeny: return "GPS_DENY";
        case FaultType::PacketLoss: return "PACKET_LOSS";
        case FaultType::BitFlip: return "BIT_FLIP";
        case FaultType::WindGust: return "WIND_GUST";
    }
    return "UNKNOWN";
}

std::optional<CommandId> command_id_from_string(std::string_view name) noexcept {
    if (name == "ARM") return CommandId::Arm;
    if (name == "DISARM") return CommandId::Disarm;
    if (name == "START_MISSION") return CommandId::StartMission;
    if (name == "TRIGGER_RTL") return CommandId::TriggerRtl;
    if (name == "EMERGENCY_LAND") return CommandId::EmergencyLand;
    return std::nullopt;
}

std::optional<FaultType> fault_type_from_string(std::string_view name) noexcept {
    if (name == "GPS_DENY") return FaultType::GpsDeny;
    if (name == "PACKET_LOSS") return FaultType::PacketLoss;
    if (name == "BIT_FLIP") return FaultType::BitFlip;
    if (name == "WIND_GUST") return FaultType::WindGust;
    return std::nullopt;
}

}  // namespace flightlink::link
