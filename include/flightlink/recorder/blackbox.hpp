#pragma once

#include <filesystem>
#include <vector>

#include "flightlink/link/frame.hpp"

namespace flightlink::recorder {

/// CRC-checked binary flight data recorder & deterministic replay reader (Phase 3).
class BlackboxRecorder {
public:
    bool open_write(const std::filesystem::path& path);
    bool append(const link::Frame& frame);
    void close();

    [[nodiscard]] static std::vector<link::Frame> replay(const std::filesystem::path& path);

private:
    std::filesystem::path path_{};
    bool open_ = false;
};

}  // namespace flightlink::recorder
