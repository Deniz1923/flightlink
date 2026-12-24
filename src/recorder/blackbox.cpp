#include "flightlink/recorder/blackbox.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <utility>

#include "flightlink/link/byte_io.hpp"
#include "flightlink/link/crc16.hpp"

namespace flightlink::recorder {

namespace {

constexpr std::array<std::byte, 4> kMagic{std::byte{'F'}, std::byte{'L'}, std::byte{'B'}, std::byte{'B'}};
constexpr std::uint16_t kVersion = 1;

bool magic_matches(const std::array<std::byte, kBlackboxHeaderBytes>& header) {
    for (std::size_t i = 0; i < kMagic.size(); ++i) {
        if (header[i] != kMagic[i]) {
            return false;
        }
    }
    return true;
}

}  // namespace

BlackboxRecorder::~BlackboxRecorder() {
    close();
}

bool BlackboxRecorder::open_write(const std::filesystem::path& path, std::uint64_t start_timestamp_ns) {
    close();
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out.is_open()) {
        return false;
    }

    std::array<std::byte, kBlackboxHeaderBytes> header{};
    for (std::size_t i = 0; i < kMagic.size(); ++i) {
        header[i] = kMagic[i];
    }
    link::write_u16_le(header, 4, kVersion);
    link::write_u16_le(header, 6, 0);
    link::write_u64_le(header, 8, start_timestamp_ns);
    const std::uint16_t crc = link::crc16_ccitt(
        std::span<const std::byte>(header.data(), kBlackboxHeaderBytes - 2));
    link::write_u16_le(header, 16, crc);

    out.write(reinterpret_cast<const char*>(header.data()), static_cast<std::streamsize>(header.size()));
    if (!out.good()) {
        return false;
    }
    path_ = path;
    out_ = std::move(out);
    open_ = true;
    frames_written_ = 0;
    return true;
}

bool BlackboxRecorder::append(const link::Frame& frame) {
    if (!open_ || !out_.is_open()) {
        return false;
    }
    std::array<std::byte, link::kMaxFrameBytes> wire{};
    const auto encoded = link::encode_frame(frame, wire);
    if (!encoded.has_value()) {
        return false;
    }
    out_.write(reinterpret_cast<const char*>(wire.data()), static_cast<std::streamsize>(*encoded));
    if (!out_.good()) {
        return false;
    }
    ++frames_written_;
    return true;
}

void BlackboxRecorder::flush() {
    if (open_) {
        out_.flush();
    }
}

void BlackboxRecorder::close() {
    if (out_.is_open()) {
        out_.flush();
        out_.close();
    }
    out_.clear();
    open_ = false;
    path_.clear();
}

ReplayResult BlackboxRecorder::read(const std::filesystem::path& path) {
    ReplayResult result{};
    std::ifstream in(path, std::ios::binary);
    if (!in.is_open()) {
        return result;
    }

    std::array<std::byte, kBlackboxHeaderBytes> header{};
    in.read(reinterpret_cast<char*>(header.data()), static_cast<std::streamsize>(header.size()));
    if (in.gcount() != static_cast<std::streamsize>(header.size())) {
        return result;
    }
    result.bytes_read = kBlackboxHeaderBytes;

    if (!magic_matches(header)) {
        return result;
    }
    const std::uint16_t version = link::read_u16_le(header, 4);
    const std::uint16_t stored_crc = link::read_u16_le(header, 16);
    const std::uint16_t computed_crc = link::crc16_ccitt(
        std::span<const std::byte>(header.data(), kBlackboxHeaderBytes - 2));
    if (version != kVersion || stored_crc != computed_crc) {
        return result;
    }
    result.valid_header = true;

    link::FrameDecoder decoder;
    std::array<std::byte, 4096> chunk{};
    while (in) {
        in.read(reinterpret_cast<char*>(chunk.data()), static_cast<std::streamsize>(chunk.size()));
        const std::streamsize got = in.gcount();
        if (got <= 0) {
            break;
        }
        result.bytes_read += static_cast<std::uint64_t>(got);
        decoder.feed(
            std::span<const std::byte>(chunk.data(), static_cast<std::size_t>(got)),
            [&](const link::Frame& frame) { result.frames.push_back(frame); });
    }

    result.bad_crc_frames = decoder.bad_crc_count();
    result.malformed_frames = decoder.malformed_count();
    result.truncated_tail_bytes = static_cast<std::uint64_t>(decoder.buffered_bytes());
    return result;
}

std::vector<link::Frame> BlackboxRecorder::replay(const std::filesystem::path& path) {
    return read(path).frames;
}

}  // namespace flightlink::recorder
