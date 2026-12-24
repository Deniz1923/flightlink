#include "flightlink/web/websocket.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace flightlink::web {

namespace {

constexpr char kBase64Alphabet[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

std::uint32_t rotl32(std::uint32_t value, unsigned bits) noexcept {
    return (value << bits) | (value >> (32U - bits));
}

std::uint32_t read_be32(const std::uint8_t* p) noexcept {
    return (static_cast<std::uint32_t>(p[0]) << 24U) |
           (static_cast<std::uint32_t>(p[1]) << 16U) |
           (static_cast<std::uint32_t>(p[2]) << 8U) |
           static_cast<std::uint32_t>(p[3]);
}

}  // namespace

std::string base64_encode(std::span<const std::uint8_t> data) {
    std::string out;
    out.reserve(((data.size() + 2U) / 3U) * 4U);
    std::size_t i = 0;
    while (i + 3U <= data.size()) {
        const std::uint32_t block = (static_cast<std::uint32_t>(data[i]) << 16U) |
                                    (static_cast<std::uint32_t>(data[i + 1U]) << 8U) |
                                    static_cast<std::uint32_t>(data[i + 2U]);
        out.push_back(kBase64Alphabet[(block >> 18U) & 0x3FU]);
        out.push_back(kBase64Alphabet[(block >> 12U) & 0x3FU]);
        out.push_back(kBase64Alphabet[(block >> 6U) & 0x3FU]);
        out.push_back(kBase64Alphabet[block & 0x3FU]);
        i += 3U;
    }
    const std::size_t remaining = data.size() - i;
    if (remaining == 1U) {
        const std::uint32_t block = static_cast<std::uint32_t>(data[i]) << 16U;
        out.push_back(kBase64Alphabet[(block >> 18U) & 0x3FU]);
        out.push_back(kBase64Alphabet[(block >> 12U) & 0x3FU]);
        out.push_back('=');
        out.push_back('=');
    } else if (remaining == 2U) {
        const std::uint32_t block = (static_cast<std::uint32_t>(data[i]) << 16U) |
                                    (static_cast<std::uint32_t>(data[i + 1U]) << 8U);
        out.push_back(kBase64Alphabet[(block >> 18U) & 0x3FU]);
        out.push_back(kBase64Alphabet[(block >> 12U) & 0x3FU]);
        out.push_back(kBase64Alphabet[(block >> 6U) & 0x3FU]);
        out.push_back('=');
    }
    return out;
}

std::array<std::uint8_t, 20> sha1(std::span<const std::uint8_t> data) {
    std::uint32_t h0 = 0x67452301U;
    std::uint32_t h1 = 0xEFCDAB89U;
    std::uint32_t h2 = 0x98BADCFEU;
    std::uint32_t h3 = 0x10325476U;
    std::uint32_t h4 = 0xC3D2E1F0U;

    std::vector<std::uint8_t> message(data.begin(), data.end());
    const std::uint64_t bit_len = static_cast<std::uint64_t>(data.size()) * 8U;
    message.push_back(0x80U);
    while ((message.size() % 64U) != 56U) {
        message.push_back(0x00U);
    }
    for (int shift = 56; shift >= 0; shift -= 8) {
        message.push_back(static_cast<std::uint8_t>((bit_len >> static_cast<unsigned>(shift)) & 0xFFU));
    }

    for (std::size_t chunk = 0; chunk < message.size(); chunk += 64U) {
        std::uint32_t w[80] = {};
        for (std::size_t i = 0; i < 16U; ++i) {
            w[i] = read_be32(message.data() + chunk + i * 4U);
        }
        for (std::size_t i = 16U; i < 80U; ++i) {
            w[i] = rotl32(w[i - 3U] ^ w[i - 8U] ^ w[i - 14U] ^ w[i - 16U], 1U);
        }
        std::uint32_t a = h0;
        std::uint32_t b = h1;
        std::uint32_t c = h2;
        std::uint32_t d = h3;
        std::uint32_t e = h4;
        for (std::size_t i = 0; i < 80U; ++i) {
            std::uint32_t f = 0;
            std::uint32_t k = 0;
            if (i < 20U) {
                f = (b & c) | ((~b) & d);
                k = 0x5A827999U;
            } else if (i < 40U) {
                f = b ^ c ^ d;
                k = 0x6ED9EBA1U;
            } else if (i < 60U) {
                f = (b & c) | (b & d) | (c & d);
                k = 0x8F1BBCDCU;
            } else {
                f = b ^ c ^ d;
                k = 0xCA62C1D6U;
            }
            const std::uint32_t temp = rotl32(a, 5U) + f + e + k + w[i];
            e = d;
            d = c;
            c = rotl32(b, 30U);
            b = a;
            a = temp;
        }
        h0 += a;
        h1 += b;
        h2 += c;
        h3 += d;
        h4 += e;
    }

    std::array<std::uint8_t, 20> digest{};
    const std::array<std::uint32_t, 5> words{h0, h1, h2, h3, h4};
    for (std::size_t i = 0; i < words.size(); ++i) {
        digest[i * 4U] = static_cast<std::uint8_t>((words[i] >> 24U) & 0xFFU);
        digest[i * 4U + 1U] = static_cast<std::uint8_t>((words[i] >> 16U) & 0xFFU);
        digest[i * 4U + 2U] = static_cast<std::uint8_t>((words[i] >> 8U) & 0xFFU);
        digest[i * 4U + 3U] = static_cast<std::uint8_t>(words[i] & 0xFFU);
    }
    return digest;
}

std::string websocket_accept_key(std::string_view client_key) {
    std::string combined(client_key);
    combined += "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
    const auto digest = sha1(std::span<const std::uint8_t>(
        reinterpret_cast<const std::uint8_t*>(combined.data()), combined.size()));
    return base64_encode(digest);
}

std::string encode_websocket_frame(WsOpcode opcode, std::string_view payload) {
    std::string frame;
    frame.reserve(payload.size() + 10U);
    frame.push_back(static_cast<char>(0x80U | static_cast<std::uint8_t>(opcode)));
    const std::size_t size = payload.size();
    if (size <= 125U) {
        frame.push_back(static_cast<char>(size));
    } else if (size <= 65535U) {
        frame.push_back(static_cast<char>(126U));
        frame.push_back(static_cast<char>((size >> 8U) & 0xFFU));
        frame.push_back(static_cast<char>(size & 0xFFU));
    } else {
        frame.push_back(static_cast<char>(127U));
        for (int shift = 56; shift >= 0; shift -= 8) {
            frame.push_back(static_cast<char>((static_cast<std::uint64_t>(size) >>
                                               static_cast<unsigned>(shift)) &
                                              0xFFU));
        }
    }
    frame.append(payload);
    return frame;
}

WebSocketParser::WebSocketParser(bool expect_masked) : expect_masked_(expect_masked) {}

void WebSocketParser::reset() {
    failed_ = false;
    buffer_.clear();
    fragmented_payload_.clear();
    fragmented_opcode_ = WsOpcode::Continuation;
    in_fragment_ = false;
}

std::vector<WsMessage> WebSocketParser::feed(std::string_view bytes) {
    std::vector<WsMessage> messages;
    if (failed_) {
        return messages;
    }
    buffer_.append(bytes.data(), bytes.size());

    while (!failed_) {
        if (buffer_.size() < 2U) {
            break;
        }
        const auto b0 = static_cast<std::uint8_t>(buffer_[0]);
        const auto b1 = static_cast<std::uint8_t>(buffer_[1]);
        if ((b0 & 0x70U) != 0U) {
            failed_ = true;
            break;
        }
        const bool fin = (b0 & 0x80U) != 0U;
        const auto opcode = static_cast<WsOpcode>(b0 & 0x0FU);
        const bool masked = (b1 & 0x80U) != 0U;
        if (masked != expect_masked_) {
            failed_ = true;
            break;
        }
        std::uint64_t length = b1 & 0x7FU;
        std::size_t header_len = 2U;
        if (length == 126U) {
            if (buffer_.size() < header_len + 2U) {
                break;
            }
            length = (static_cast<std::uint64_t>(static_cast<std::uint8_t>(buffer_[2])) << 8U) |
                     static_cast<std::uint64_t>(static_cast<std::uint8_t>(buffer_[3]));
            header_len += 2U;
            if (length < 126U) {
                failed_ = true;
                break;
            }
        } else if (length == 127U) {
            if (buffer_.size() < header_len + 8U) {
                break;
            }
            length = 0;
            for (std::size_t i = 0; i < 8U; ++i) {
                length = (length << 8U) |
                         static_cast<std::uint64_t>(static_cast<std::uint8_t>(buffer_[2U + i]));
            }
            if ((length & (std::uint64_t{1} << 63U)) != 0U || length <= 65535U) {
                failed_ = true;
                break;
            }
            header_len += 8U;
        }
        const std::size_t mask_len = masked ? 4U : 0U;
        if (length > kMaxMessageBytes) {
            failed_ = true;
            break;
        }
        if (buffer_.size() < header_len + mask_len + static_cast<std::size_t>(length)) {
            break;
        }
        const std::size_t payload_offset = header_len + mask_len;
        std::array<std::uint8_t, 4> mask_key{};
        if (masked) {
            for (std::size_t i = 0; i < 4U; ++i) {
                mask_key[i] = static_cast<std::uint8_t>(buffer_[header_len + i]);
            }
        }
        std::string payload;
        payload.resize(static_cast<std::size_t>(length));
        for (std::size_t i = 0; i < static_cast<std::size_t>(length); ++i) {
            auto value = static_cast<std::uint8_t>(buffer_[payload_offset + i]);
            if (masked) {
                value ^= mask_key[i % 4U];
            }
            payload[i] = static_cast<char>(value);
        }
        buffer_.erase(0, payload_offset + static_cast<std::size_t>(length));

        const bool is_control = (static_cast<std::uint8_t>(opcode) & 0x08U) != 0U;
        if (is_control) {
            if (!fin || payload.size() > 125U ||
                (opcode != WsOpcode::Close && opcode != WsOpcode::Ping && opcode != WsOpcode::Pong)) {
                failed_ = true;
                break;
            }
            messages.push_back(WsMessage{opcode, std::move(payload)});
            continue;
        }

        if (opcode == WsOpcode::Continuation) {
            if (!in_fragment_) {
                failed_ = true;
                break;
            }
            fragmented_payload_.append(payload);
            if (fragmented_payload_.size() > kMaxMessageBytes) {
                failed_ = true;
                break;
            }
            if (fin) {
                messages.push_back(WsMessage{fragmented_opcode_, std::move(fragmented_payload_)});
                fragmented_payload_.clear();
                in_fragment_ = false;
            }
        } else if (opcode == WsOpcode::Text || opcode == WsOpcode::Binary) {
            if (in_fragment_) {
                failed_ = true;
                break;
            }
            if (fin) {
                messages.push_back(WsMessage{opcode, std::move(payload)});
            } else {
                in_fragment_ = true;
                fragmented_opcode_ = opcode;
                fragmented_payload_ = std::move(payload);
            }
        } else {
            failed_ = true;
            break;
        }
    }
    return messages;
}

}  // namespace flightlink::web
