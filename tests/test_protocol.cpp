#include <array>
#include <cassert>
#include <cstddef>
#include <iostream>
#include <vector>

#include "flightlink/link/frame.hpp"

int main() {
    using namespace flightlink::link;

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
    assert(encoded_len.has_value());

    // Prefix garbage + byte-by-byte fragmented decode
    std::vector<std::byte> stream{std::byte{0x00}, std::byte{0x46}, std::byte{0x99}};
    stream.insert(stream.end(), wire.begin(), wire.begin() + static_cast<std::ptrdiff_t>(*encoded_len));

    // Corrupted second copy (flip 1 bit in payload) + clean third copy to verify resync
    std::vector<std::byte> corrupted(wire.begin(), wire.begin() + static_cast<std::ptrdiff_t>(*encoded_len));
    corrupted[kHeaderBytes] ^= std::byte{0x01};
    stream.insert(stream.end(), corrupted.begin(), corrupted.end());
    stream.insert(stream.end(), wire.begin(), wire.begin() + static_cast<std::ptrdiff_t>(*encoded_len));

    FrameDecoder decoder;
    std::vector<Frame> decoded;
    for (std::byte b : stream) {
        std::array<std::byte, 1> chunk{b};
        decoder.feed(chunk, [&](const Frame& f) { decoded.push_back(f); });
    }

    assert(decoded.size() == 2);
    assert(decoder.bad_crc_count() == 1);
    assert(decoded[0].seq == 42 && decoded[1].seq == 42);
    assert(decoded[0].length == 4 && decoded[0].payload[3] == std::byte{0xEF});

    std::cout << "[PASS] link.protocol (fragmented decode + CRC rejection + resync)\n";
    return 0;
}
