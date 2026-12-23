#pragma once

#include <cerrno>
#include <fcntl.h>
#include <string>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

namespace t1_control {
inline bool IsSimMotionStartKey(char key) {
    return key == 'f' || key == 'F';
}

inline bool IsSimMotionKey(char key) {
    return IsSimMotionStartKey(key) || key == '[' || key == ']';
}

inline bool SendSimMotionKey(int domain, char key) {
    const auto name = "/tmp/t1-supermimic-" + std::to_string(getuid()) + "-" + std::to_string(domain);
    const int fd = open(name.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC | O_NOFOLLOW);
    if (fd < 0) return false;
    struct stat info{};
    const bool sent = fstat(fd, &info) == 0 && S_ISFIFO(info.st_mode) &&
        info.st_uid == getuid() && flock(fd, LOCK_SH | LOCK_NB) < 0 &&
        errno == EWOULDBLOCK && write(fd, &key, 1) == 1;
    close(fd);
    return sent;
}
}
