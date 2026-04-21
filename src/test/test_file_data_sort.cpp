#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

#define private public
#include "data/read_data.h"
#undef private

namespace {

bool expect(bool condition, const std::string& message)
{
    if (condition) {
        return true;
    }

    std::cerr << "test_file_data_sort failed: " << message << std::endl;
    return false;
}

bool touchFile(const std::filesystem::path& path)
{
    std::ofstream out(path, std::ios::binary);
    return static_cast<bool>(out);
}

}  // namespace

int main()
{
    namespace fs = std::filesystem;

    const fs::path root = fs::temp_directory_path() / "fastlivo_fmi_test_file_data_sort";
    std::error_code ec;
    fs::remove_all(root, ec);
    fs::create_directories(root / "imu", ec);
    fs::create_directories(root / "lidar", ec);
    fs::create_directories(root / "gnss", ec);
    fs::create_directories(root / "camera", ec);

    if (!expect(!ec, "failed to create temporary sensor directories")) {
        return 1;
    }

    const fs::path imu_b = root / "imu" / "10_000000000_b.pb";
    const fs::path imu_a = root / "imu" / "10_000000000_a.pb";
    const fs::path imu_c = root / "imu" / "11_000000000_c.pb";

    if (!expect(touchFile(imu_b), "failed to create first IMU file")) {
        return 1;
    }
    if (!expect(touchFile(imu_a), "failed to create second IMU file")) {
        return 1;
    }
    if (!expect(touchFile(imu_c), "failed to create third IMU file")) {
        return 1;
    }

    Feyman_lio::LioConfig config{};
    config.blind = 0.0;
    config.point_filter_num = 1;

    Feyman_lio::FileData file_data(root.string(), config, false, 1.0);
    const auto& imu_files = file_data.streams_[1].files;

    if (!expect(imu_files.size() == 3, "expected exactly three IMU files")) {
        return 1;
    }

    if (!expect(fs::path(imu_files[0]).filename() == imu_a.filename(),
                "equal timestamps should be ordered by filename")) {
        return 1;
    }

    if (!expect(fs::path(imu_files[1]).filename() == imu_b.filename(),
                "second equal-timestamp file should follow filename order")) {
        return 1;
    }

    if (!expect(fs::path(imu_files[2]).filename() == imu_c.filename(),
                "later timestamp file should remain last")) {
        return 1;
    }

    fs::remove_all(root, ec);
    return 0;
}
