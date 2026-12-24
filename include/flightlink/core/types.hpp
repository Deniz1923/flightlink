#pragma once

#include <cstdint>
#include <cmath>

namespace flightlink {

using TimestampNs = std::uint64_t;

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

[[nodiscard]] constexpr Vec3 operator+(const Vec3& a, const Vec3& b) noexcept {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}

[[nodiscard]] constexpr Vec3 operator-(const Vec3& a, const Vec3& b) noexcept {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

[[nodiscard]] constexpr Vec3 operator*(const Vec3& v, double s) noexcept {
    return {v.x * s, v.y * s, v.z * s};
}

[[nodiscard]] constexpr Vec3 operator*(double s, const Vec3& v) noexcept {
    return v * s;
}

[[nodiscard]] constexpr Vec3 operator/(const Vec3& v, double s) noexcept {
    return {v.x / s, v.y / s, v.z / s};
}

[[nodiscard]] inline double norm(const Vec3& v) noexcept {
    return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

struct NavTelemetry {
    TimestampNs timestamp_ns = 0;
    Vec3 truth_pos{};
    Vec3 ekf_pos{};
    Vec3 ekf_vel{};
    double yaw_rad = 0.0;
    std::uint8_t fsm_state = 0;
    std::uint8_t gps_valid = 1;
};

struct SensorSample {
    TimestampNs timestamp_ns = 0;
    Vec3 accel_mps2{};
    Vec3 gyro_rps{};
    Vec3 gps_pos_m{};
    double baro_alt_m = 0.0;
    bool has_gps_fix = true;
};

}  // namespace flightlink
