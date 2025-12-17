#include "logger.h"
#include <sys/time.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <fstream>
#include <iostream>

namespace Feyman_lio {

std::string LogSys::FilePath = "Log/";

void LogSys::stopSysLog()
{
    fmtlog::stopPollingThread();
    fmtlog::poll(true);
    fmtlog::closeLogFile();
}

void LogSys::startSysLog(const std::string& path,fmtlog::LogLevel log_level)
{
    FilePath = getFilePath(path);
    makeDir(FilePath);
    setNewLogFile(FilePath + "LIO");

    fmtlog::setLogLevel(log_level);
    fmtlog::setFlushDelay(1);
    fmtlog::startPollingThread(1e8);                 // 参数单位是 ns，每 100 ms 输出一次日志
    fmtlog::setLogCB(LogSys::logCallback, log_level);// 设置日志轮询回调函数，日志大小超出限制新建日志文件
}

void LogSys::logCallback(int64_t ns, fmtlog::LogLevel level, fmt::string_view location, size_t basePos,
                          fmt::string_view threadName, fmt::string_view msg, size_t bodyPos,
                          size_t logFilePos)
{
    if (logFilePos >= 1024 * 1024 * 20) {
        setNewLogFile(FilePath + "LIO");
    }

    //fmt::print("{}\n",msg);std::fflush(stdout);
}

void LogSys::setNewLogFile(const std::string &fileName)
{
    std::string name = fileName + "_" + dataTimeNow() + ".log";
    std::ofstream outfile(name.c_str());
    outfile.close();

    fmtlog::setLogFile(name.c_str(), true);
}

void LogSys::makeDir(const std::string& path)
{
#ifdef __linux__
    mkdir(path.c_str(),S_IRUSR | S_IWUSR | S_IXUSR | S_IRWXG | S_IRWXO);
#else
    mkdir(path);
#endif
}

std::string LogSys::getFilePath(const std::string &fileName)
{
    std::string::size_type pos = fileName.find_last_of('/');
    if(pos == std::string::npos) return fileName + "/";

    return fileName.substr(0,pos + 1);
}

std::string LogSys::dataTimeNow()
{
    std::time_t tt = std::chrono::system_clock::to_time_t (std::chrono::system_clock::now());
    struct std::tm * ptm = std::localtime(&tt);

    std::stringstream ss;
    ss << std::put_time(ptm, "%Y%m%d%H%M%S");
    return ss.str();
}

}
