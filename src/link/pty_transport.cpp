#ifndef _XOPEN_SOURCE
#define _XOPEN_SOURCE 600
#endif
#ifndef _DEFAULT_SOURCE
#define _DEFAULT_SOURCE 1
#endif

#include "flightlink/link/pty_transport.hpp"

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

namespace flightlink::link {

PtyTransport::~PtyTransport() {
    close();
}

bool PtyTransport::open() {
    close();
#if defined(__linux__)
    const int fd = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        return false;
    }
    const int fd_flags = ::fcntl(fd, F_GETFD, 0);
    if (fd_flags >= 0) {
        (void)::fcntl(fd, F_SETFD, fd_flags | FD_CLOEXEC);
    }
    if (::grantpt(fd) != 0 || ::unlockpt(fd) != 0) {
        ::close(fd);
        return false;
    }
    char name[256] = {};
    if (::ptsname_r(fd, name, sizeof(name)) != 0) {
        ::close(fd);
        return false;
    }
    slave_path_ = name;

    // Put the line discipline into raw mode so binary frames pass unchanged.
    const int slave = ::open(slave_path_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (slave >= 0) {
        termios tio{};
        if (::tcgetattr(slave, &tio) == 0) {
            ::cfmakeraw(&tio);
            (void)::tcsetattr(slave, TCSANOW, &tio);
        }
        ::close(slave);
    }
    master_fd_ = fd;
    return true;
#else
    return false;
#endif
}

void PtyTransport::close() {
    if (master_fd_ >= 0) {
        ::close(master_fd_);
        master_fd_ = -1;
    }
    slave_path_.clear();
}

bool PtyTransport::send(std::span<const std::byte> data) {
    if (master_fd_ < 0 || data.empty()) {
        return false;
    }
    std::size_t total = 0;
    while (total < data.size()) {
        const ssize_t written = ::write(master_fd_, data.data() + total, data.size() - total);
        if (written > 0) {
            total += static_cast<std::size_t>(written);
            continue;
        }
        if (written < 0 && errno == EINTR) {
            continue;
        }
        return false;
    }
    return true;
}

std::size_t PtyTransport::receive(std::span<std::byte> out_buffer) {
    if (master_fd_ < 0 || out_buffer.empty()) {
        return 0;
    }
    const ssize_t received = ::read(master_fd_, out_buffer.data(), out_buffer.size());
    if (received <= 0) {
        return 0;
    }
    return static_cast<std::size_t>(received);
}

}  // namespace flightlink::link
