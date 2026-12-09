#include "flightlink/recorder/blackbox.hpp"

namespace flightlink::recorder {

bool BlackboxRecorder::open_write(const std::filesystem::path& path) {
    // Phase 3 TODO: Open binary file with file header + CRC-checked chunk writer.
    path_ = path;
    open_ = true;
    return open_;
}

bool BlackboxRecorder::append(const link::Frame& /*frame*/) {
    return open_;
}

void BlackboxRecorder::close() {
    open_ = false;
}

std::vector<link::Frame> BlackboxRecorder::replay(const std::filesystem::path& /*path*/) {
    // Phase 3 TODO: Stream framed chunks through FrameDecoder and tolerate truncated tail.
    return {};
}

}  // namespace flightlink::recorder
