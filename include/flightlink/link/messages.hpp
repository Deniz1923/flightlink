#pragma once

#include <cstdint>
#include <optional>
#include <string_view>

#include "flightlink/core/types.hpp"
#include "flightlink/link/frame.hpp"

namespace flightlink::link {

enum class CommandId : std::uint8_t {
    Arm = 1,
    Disarm = 2,
    StartMission = 3,
    TriggerRtl = 4,
    EmergencyLand = 5,
};

enum class FaultType : std::uint8_t {
    GpsDeny = 1,
    PacketLoss = 2,
    BitFlip = 3,
    WindGust = 4,
};

enum class AckResult : std::uint8_t {
    Ok = 0,
    Rejected = 1,
    UnknownCommand = 2,
};

struct HeartbeatMessage {
    std::uint64_t timestamp_ns = 0;
    std::uint8_t state = 0;
    std::uint8_t flags = 0;
};

struct SensorRawMessage {
    std::uint64_t timestamp_ns = 0;
    Vec3 accel_mps2{};
    Vec3 gyro_rps{};
    Vec3 gps_pos_m{};
    double baro_alt_m = 0.0;
    bool has_gps_fix = false;
};

struct CommandMessage {
    CommandId cmd = CommandId::Arm;
    float param0 = 0.0F;
    float param1 = 0.0F;
};

struct FaultInjectMessage {
    FaultType fault_type = FaultType::GpsDeny;
    float magnitude = 0.0F;
    std::uint32_t duration_ms = 0;
};

struct AckMessage {
    std::uint16_t ack_seq = 0;
    std::uint8_t result_code = 0;
};

inline constexpr std::size_t kHeartbeatPayloadBytes = 10;
inline constexpr std::size_t kNavTelemetryPayloadBytes = 90;
inline constexpr std::size_t kSensorRawPayloadBytes = 89;
inline constexpr std::size_t kCommandPayloadBytes = 9;
inline constexpr std::size_t kFaultInjectPayloadBytes = 9;
inline constexpr std::size_t kAckPayloadBytes = 3;

[[nodiscard]] Frame encode_heartbeat(const HeartbeatMessage& msg, std::uint16_t seq = 0) noexcept;
[[nodiscard]] Frame encode_nav_telemetry(const NavTelemetry& msg, std::uint16_t seq = 0) noexcept;
[[nodiscard]] Frame encode_sensor_raw(const SensorRawMessage& msg, std::uint16_t seq = 0) noexcept;
[[nodiscard]] Frame encode_command(const CommandMessage& msg, std::uint16_t seq = 0) noexcept;
[[nodiscard]] Frame encode_fault_inject(const FaultInjectMessage& msg, std::uint16_t seq = 0) noexcept;
[[nodiscard]] Frame encode_ack(const AckMessage& msg, std::uint16_t seq = 0) noexcept;

[[nodiscard]] std::optional<HeartbeatMessage> decode_heartbeat(const Frame& frame) noexcept;
[[nodiscard]] std::optional<NavTelemetry> decode_nav_telemetry(const Frame& frame) noexcept;
[[nodiscard]] std::optional<SensorRawMessage> decode_sensor_raw(const Frame& frame) noexcept;
[[nodiscard]] std::optional<CommandMessage> decode_command(const Frame& frame) noexcept;
[[nodiscard]] std::optional<FaultInjectMessage> decode_fault_inject(const Frame& frame) noexcept;
[[nodiscard]] std::optional<AckMessage> decode_ack(const Frame& frame) noexcept;

[[nodiscard]] std::string_view to_string(CommandId cmd) noexcept;
[[nodiscard]] std::string_view to_string(FaultType fault) noexcept;
[[nodiscard]] std::optional<CommandId> command_id_from_string(std::string_view name) noexcept;
[[nodiscard]] std::optional<FaultType> fault_type_from_string(std::string_view name) noexcept;

}  // namespace flightlink::link
