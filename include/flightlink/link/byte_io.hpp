#pragma once

#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>

namespace flightlink::link {

inline void write_u8(std::span<std::byte> out, std::size_t offset, std::uint8_t value) noexcept {
    out[offset] = static_cast<std::byte>(value);
}

[[nodiscard]] inline std::uint8_t read_u8(std::span<const std::byte> in, std::size_t offset) noexcept {
    return std::to_integer<std::uint8_t>(in[offset]);
}

inline void write_u16_le(std::span<std::byte> out, std::size_t offset, std::uint16_t value) noexcept {
    out[offset] = static_cast<std::byte>(value & 0xFFU);
    out[offset + 1] = static_cast<std::byte>((value >> 8U) & 0xFFU);
}

[[nodiscard]] inline std::uint16_t read_u16_le(std::span<const std::byte> in, std::size_t offset) noexcept {
    return static_cast<std::uint16_t>(
        static_cast<std::uint16_t>(read_u8(in, offset)) |
        static_cast<std::uint16_t>(static_cast<std::uint16_t>(read_u8(in, offset + 1)) << 8U));
}

inline void write_u32_le(std::span<std::byte> out, std::size_t offset, std::uint32_t value) noexcept {
    out[offset] = static_cast<std::byte>(value & 0xFFU);
    out[offset + 1] = static_cast<std::byte>((value >> 8U) & 0xFFU);
    out[offset + 2] = static_cast<std::byte>((value >> 16U) & 0xFFU);
    out[offset + 3] = static_cast<std::byte>((value >> 24U) & 0xFFU);
}

[[nodiscard]] inline std::uint32_t read_u32_le(std::span<const std::byte> in, std::size_t offset) noexcept {
    return static_cast<std::uint32_t>(read_u8(in, offset)) |
           (static_cast<std::uint32_t>(read_u8(in, offset + 1)) << 8U) |
           (static_cast<std::uint32_t>(read_u8(in, offset + 2)) << 16U) |
           (static_cast<std::uint32_t>(read_u8(in, offset + 3)) << 24U);
}

inline void write_u64_le(std::span<std::byte> out, std::size_t offset, std::uint64_t value) noexcept {
    for (std::size_t i = 0; i < 8; ++i) {
        out[offset + i] = static_cast<std::byte>((value >> (i * 8U)) & 0xFFU);
    }
}

[[nodiscard]] inline std::uint64_t read_u64_le(std::span<const std::byte> in, std::size_t offset) noexcept {
    std::uint64_t value = 0;
    for (std::size_t i = 0; i < 8; ++i) {
        value |= static_cast<std::uint64_t>(read_u8(in, offset + i)) << (i * 8U);
    }
    return value;
}

inline void write_f32_le(std::span<std::byte> out, std::size_t offset, float value) noexcept {
    write_u32_le(out, offset, std::bit_cast<std::uint32_t>(value));
}

[[nodiscard]] inline float read_f32_le(std::span<const std::byte> in, std::size_t offset) noexcept {
    return std::bit_cast<float>(read_u32_le(in, offset));
}

inline void write_f64_le(std::span<std::byte> out, std::size_t offset, double value) noexcept {
    write_u64_le(out, offset, std::bit_cast<std::uint64_t>(value));
}

[[nodiscard]] inline double read_f64_le(std::span<const std::byte> in, std::size_t offset) noexcept {
    return std::bit_cast<double>(read_u64_le(in, offset));
}

}  // namespace flightlink::link
