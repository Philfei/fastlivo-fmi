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
    static void stopSysLog();
    static void startSysLog(const std::string& path,fmtlog::LogLevel);
    static void logCallback(int64_t ns, fmtlog::LogLevel level, fmt::string_view location, 
                            size_t basePos,fmt::string_view threadName, fmt::string_view msg, 
                            size_t bodyPos, size_t logFilePos);

private:
    static std::string getFilePath(const std::string&);
    static std::string dataTimeNow(void);

    static void setNewLogFile(const std::string&);
    static void makeDir(const std::string&);

private:
    static std::string FilePath;
};

}

#endif // LOGGER_H
