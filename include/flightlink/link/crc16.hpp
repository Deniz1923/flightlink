#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace flightlink::link {

/// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no final XOR).
[[nodiscard]] std::uint16_t crc16_ccitt(std::span<const std::byte> data) noexcept;

}  // namespace flightlink::link
