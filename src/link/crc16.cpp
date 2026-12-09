#include "flightlink/link/crc16.hpp"

namespace flightlink::link {

std::uint16_t crc16_ccitt(std::span<const std::byte> data) noexcept {
    std::uint32_t crc = 0xFFFFU;
    for (std::byte b : data) {
        crc ^= static_cast<std::uint32_t>(std::to_integer<std::uint8_t>(b)) << 8U;
        for (int bit = 0; bit < 8; ++bit) {
            if ((crc & 0x8000U) != 0U) {
                crc = ((crc << 1U) ^ 0x1021U) & 0xFFFFU;
            } else {
                crc = (crc << 1U) & 0xFFFFU;
            }
        }
    }
    return static_cast<std::uint16_t>(crc);
}

}  // namespace flightlink::link
