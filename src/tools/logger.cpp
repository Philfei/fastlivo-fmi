#include "logger.h"


namespace Feyman_lio {

int LogSys::max_log_size = 1024 * 1024 * 5;
std::atomic<size_t> LogSys::cur_log_size(0);
std::string LogSys::log_file_path;
void LogSys::logCallback(int64_t ns, fmtlog::LogLevel level, fmt::string_view location, size_t basePos,
                          fmt::string_view threadName, fmt::string_view msg, size_t bodyPos,
                          size_t logFilePos)
{
        // 1. 更新当前日志大小
    cur_log_size.store(logFilePos, std::memory_order_relaxed);

    // 2. 检查是否达到轮转阈值
    if (cur_log_size.load() >= max_log_size) {
        rotateLogFile();
    }
}

void LogSys::rotateLogFile() 
{
    auto now = std::chrono::system_clock::now();
    auto now_c = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&now_c), "%Y%m%d_%H%M%S");
    size_t last_dot = log_file_path.find_last_of(".");
    std::string base_name = (last_dot != std::string::npos) ? 
                            log_file_path.substr(0, last_dot) : 
                            log_file_path;

    std::string newName = base_name + "_" + ss.str() + ".log";

    if (fs::exists(log_file_path)) {
        fs::rename(log_file_path, newName);
        logi("Log rotated: {} -> {}", log_file_path, newName);
    }

    fmtlog::setLogFile(log_file_path.c_str(), true);
    cur_log_size.store(0);
}

}