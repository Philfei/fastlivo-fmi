#ifndef LOGGER_H
#define LOGGER_H

#include <chrono>
#include <iomanip>
#include <sstream>
#include <atomic>
#include <filesystem>
#include "fmtlog/fmtlog.h"


namespace fs = std::filesystem;

namespace Feyman_lio {
class LogSys {
public:
    static void logCallback(int64_t ns, fmtlog::LogLevel level, fmt::string_view location, 
                            size_t basePos,fmt::string_view threadName, fmt::string_view msg, 
                            size_t bodyPos, size_t logFilePos);

    static void rotateLogFile();

public:
    static int max_log_size;
    static std::atomic<size_t> cur_log_size;
    static std::string log_file_path;
};

}

#endif // LOGGER_H