#ifndef SYSTEM_HELPER_H_
#define SYSTEM_HELPER_H_

#include <algorithm>
#include <cstddef>
#include <fstream>
#include <sstream>
#include <string>

class SystemResourceHelper {
public:
    SystemResourceHelper() = default;

    // Return CPU usage ratio in [0, 1]. First call returns 0.0.
    double getCpuUsage();
    // Fill used/total memory in bytes.
    void getMemoryUsage(size_t& used_bytes, size_t& total_bytes);
    // Return max CPU usage ratio observed so far.
    double getMaxCpuUsage() const { return max_cpu_usage_; }
    // Return max memory usage in bytes observed so far.
    size_t getMaxMemoryUsage() const { return max_memory_used_bytes_; }

private:
    unsigned long long last_total_cpu_time_ = 0;
    unsigned long long last_idle_cpu_time_ = 0;
    bool cpu_initialized_ = false;
    double max_cpu_usage_ = 0.0;
    size_t max_memory_used_bytes_ = 0;
};

inline double SystemResourceHelper::getCpuUsage() {
    std::ifstream file("/proc/stat");
    if (!file.is_open()) {
        return -1.0;
    }

    std::string line;
    std::getline(file, line);
    file.close();

    std::istringstream iss(line);
    std::string cpu_label;
    unsigned long long user, nice, system, idle, iowait, irq, softirq, steal, guest, guest_nice;

    iss >> cpu_label >> user >> nice >> system >> idle >> iowait >> irq >> softirq >> steal >> guest >> guest_nice;

    unsigned long long total_time = user + nice + system + idle + iowait + irq + softirq + steal + guest + guest_nice;
    unsigned long long idle_time = idle + iowait;

    if (!cpu_initialized_) {
        last_total_cpu_time_ = total_time;
        last_idle_cpu_time_ = idle_time;
        cpu_initialized_ = true;
        return 0.0;
    }

    unsigned long long total_diff = total_time - last_total_cpu_time_;
    unsigned long long idle_diff = idle_time - last_idle_cpu_time_;

    last_total_cpu_time_ = total_time;
    last_idle_cpu_time_ = idle_time;

    if (total_diff == 0) {
        return 0.0;
    }

    double cpu_usage = 1.0 - static_cast<double>(idle_diff) / static_cast<double>(total_diff);
    cpu_usage = std::max(0.0, std::min(1.0, cpu_usage));
    max_cpu_usage_ = std::max(max_cpu_usage_, cpu_usage);
    return cpu_usage;
}

inline void SystemResourceHelper::getMemoryUsage(size_t& used_bytes, size_t& total_bytes) {
    used_bytes = 0;
    total_bytes = 0;

    std::ifstream file("/proc/meminfo");
    if (!file.is_open()) {
        return;
    }

    std::string line;
    size_t mem_total = 0, mem_free = 0, mem_available = 0, buffers = 0, cached = 0;

    while (std::getline(file, line)) {
        std::istringstream iss(line);
        std::string key;
        size_t value;
        std::string unit;

        iss >> key >> value >> unit;

        if (key == "MemTotal:") {
            mem_total = value * 1024;
        } else if (key == "MemFree:") {
            mem_free = value * 1024;
        } else if (key == "MemAvailable:") {
            mem_available = value * 1024;
        } else if (key == "Buffers:") {
            buffers = value * 1024;
        } else if (key == "Cached:") {
            cached = value * 1024;
        }
    }
    file.close();

    total_bytes = mem_total;

    if (mem_available > 0) {
        used_bytes = mem_total - mem_available;
    } else {
        used_bytes = mem_total - mem_free - buffers - cached;
    }

    used_bytes = std::min(used_bytes, total_bytes);
    if (total_bytes > 0) {
        max_memory_used_bytes_ = std::max(max_memory_used_bytes_, used_bytes);
    }
}

#endif  // SYSTEM_HELPER_H_
