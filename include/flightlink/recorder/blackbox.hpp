#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <utility>
#include <vector>

#include "flightlink/link/frame.hpp"

namespace flightlink::recorder {

inline constexpr std::size_t kBlackboxHeaderBytes = 18;

struct ReplayResult {
    bool valid_header = false;
    std::vector<link::Frame> frames;
    std::uint64_t bytes_read = 0;
    std::uint64_t bad_crc_frames = 0;
    std::uint64_t malformed_frames = 0;
    std::uint64_t truncated_tail_bytes = 0;
};

/// CRC-checked binary flight data recorder & deterministic replay reader.
///
/// File layout:
///   0..3   magic "FLBB"
///   4..5   version (u16 LE, currently 1)
///   6..7   flags (u16 LE, 0)
///   8..15  start_timestamp_ns (u64 LE)
///   16..17 header CRC-16/CCITT-FALSE over bytes [0..15]
///   followed by concatenated flightlink wire frames ("FL" framing + CRC-16).
class BlackboxRecorder {
public:
    BlackboxRecorder() = default;
    ~BlackboxRecorder();

    BlackboxRecorder(const BlackboxRecorder&) = delete;
    BlackboxRecorder& operator=(const BlackboxRecorder&) = delete;

    bool open_write(const std::filesystem::path& path, std::uint64_t start_timestamp_ns = 0);
    bool append(const link::Frame& frame);
    void flush();
    void close();

    [[nodiscard]] bool is_open() const noexcept { return open_; }
    [[nodiscard]] std::uint64_t frames_written() const noexcept { return frames_written_; }
    [[nodiscard]] const std::filesystem::path& path() const noexcept { return path_; }

    [[nodiscard]] static ReplayResult read(const std::filesystem::path& path);
    [[nodiscard]] static std::vector<link::Frame> replay(const std::filesystem::path& path);

private:
    std::filesystem::path path_{};
    std::ofstream out_{};
    bool open_ = false;
    std::uint64_t frames_written_ = 0;
};

}  // namespace flightlink::recorder
