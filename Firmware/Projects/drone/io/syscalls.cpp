// The C library (newlib) expects an operating system that provides these functions;
// there is none here, so they all fail, as in the "nosys" library that libDaisy links.
// Defining them avoids a linker warning for each one.

#include <cerrno>
#include <sys/stat.h>
#include <sys/types.h>

/// Reports that the function is not implemented.
static int not_implemented() {
    errno = ENOSYS;
    return -1;
}

extern "C" {
    int _close(int) { return not_implemented(); }
    int _fstat(int, struct stat*) { return not_implemented(); }
    int _getpid() { return not_implemented(); }
    int _kill(int, int) { return not_implemented(); }
    off_t _lseek(int, off_t, int) { return not_implemented(); }
    int _read(int, char*, int) { return not_implemented(); }
    int _write(int, char*, int) { return not_implemented(); }

    int _isatty(int) {
        errno = ENOSYS;
        return 0; // 0 means that it is not a terminal
    }
}
