#pragma once

#include <cstddef>
#include <span>

namespace flightlink::link {

/// Abstract byte transport implemented by POSIX UDP, Linux PTY serial, and in-memory loopback.
class ITransport {
public:
    virtual ~ITransport() = default;
    virtual bool send(std::span<const std::byte> data) = 0;
    virtual std::size_t receive(std::span<std::byte> out_buffer) = 0;
};

}  // namespace flightlink::link
