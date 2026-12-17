#include "utils.h"

#include <cstring>
#include <cerrno>
#include <string>
#include <libgen.h>

int mkpath(const char* dir, mode_t mode) {
    struct stat sb;

    if (!dir) {
        errno = EINVAL;
        return 1;
    }

    if (!stat(dir, &sb))
        return 0;

    // dirname() may modify its argument, so it gets a copy.  std::string rather than a fixed
    // buffer because the previous strcpy into char[1024] had no length check.
    std::string dircopy(dir);
    mkpath(dirname(&dircopy[0]), mode);

#ifdef __MINGW32__
    return mkdir(dir);
#else
    return mkdir(dir, mode);
#endif

}