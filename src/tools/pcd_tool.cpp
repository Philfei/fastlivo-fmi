#include "pcd_tool.h"
#include "logger.h"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <system_error>
#include <thread>
#include <vector>

namespace Feyman_lio {
namespace {

struct PcdHeader {
    std::vector<std::string> fields;
    std::vector<int> sizes;
    std::vector<char> types;
    std::vector<int> counts;
    std::vector<size_t> offsets;
    size_t width = 0;
    size_t height = 0;
    size_t points = 0;
    size_t point_step = 0;
    std::string data_type;
};

struct FieldMap {
    int x = -1;
    int y = -1;
    int z = -1;
    int intensity = -1;
    int time_offset = -1;
};

std::string ToLower(std::string value) {
    for (char& c : value) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return value;
}

bool EnsureParentDir(const std::filesystem::path& path) {
    if (!path.has_parent_path()) {
        return true;
    }
    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);
    return !ec;
}

void WritePcdHeader(std::ostream& os, size_t point_count, bool binary) {
    os << "# .PCD v0.7 - Point Cloud Data file format\n";
    os << "VERSION 0.7\n";
    os << "FIELDS x y z intensity time_offset\n";
    os << "SIZE 4 4 4 4 4\n";
    os << "TYPE F F F F F\n";
    os << "COUNT 1 1 1 1 1\n";
    os << "WIDTH " << point_count << "\n";
    os << "HEIGHT 1\n";
    os << "VIEWPOINT 0 0 0 1 0 0 0\n";
    os << "POINTS " << point_count << "\n";
    os << "DATA " << (binary ? "binary" : "ascii") << "\n";
}

bool WritePcdDataAscii(std::ostream& os, const PointCloud& cloud, int precision) {
    const int safe_precision = (precision > 0) ? precision : 1;
    os.setf(std::ios::fmtflags(0), std::ios::floatfield);
    os << std::setprecision(safe_precision);
    for (const auto& p : cloud) {
        os << p.x << " " << p.y << " " << p.z << " " << p.intensity << " " << p.time_offset << "\n";
    }
    return os.good();
}

bool WritePcdDataBinary(std::ostream& os, const PointCloud& cloud) {
    for (const auto& p : cloud) {
        const float data[5] = {p.x, p.y, p.z, p.intensity, p.time_offset};
        os.write(reinterpret_cast<const char*>(data), sizeof(data));
        if (!os.good()) {
            logw("[ PCD writer ] Failed to write point data");
            return false;
        }
    }
    return true;
}

bool ReadPcdHeader(std::istream& is, PcdHeader& header) {
    std::string line;
    while (std::getline(is, line)) {
        if (line.empty() || line[0] == '#') {
            continue;
        }
        std::istringstream iss(line);
        std::string key;
        if (!(iss >> key)) {
            continue;
        }
        key = ToLower(key);
        if (key == "fields") {
            header.fields.clear();
            std::string name;
            while (iss >> name) {
                header.fields.push_back(name);
            }
        } else if (key == "size") {
            header.sizes.clear();
            int value = 0;
            while (iss >> value) {
                header.sizes.push_back(value);
            }
        } else if (key == "type") {
            header.types.clear();
            std::string value;
            while (iss >> value) {
                header.types.push_back(value.empty() ? '\0' : value[0]);
            }
        } else if (key == "count") {
            header.counts.clear();
            int value = 0;
            while (iss >> value) {
                header.counts.push_back(value);
            }
        } else if (key == "width") {
            iss >> header.width;
        } else if (key == "height") {
            iss >> header.height;
        } else if (key == "points") {
            iss >> header.points;
        } else if (key == "data") {
            iss >> header.data_type;
            header.data_type = ToLower(header.data_type);
            return true;
        }
    }
    return false;
}

bool PrepareHeader(PcdHeader& header) {
    if (header.fields.empty()) {
        return false;
    }
    if (header.counts.empty()) {
        header.counts.assign(header.fields.size(), 1);
    }
    if (header.sizes.size() != header.fields.size() ||
        header.types.size() != header.fields.size() ||
        header.counts.size() != header.fields.size()) {
        return false;
    }
    if (header.points == 0) {
        if (header.width > 0 && header.height > 0) {
            header.points = header.width * header.height;
        } else if (header.width > 0) {
            header.points = header.width;
        }
    }
    if (header.points == 0) {
        return false;
    }
    header.offsets.resize(header.fields.size(), 0);
    size_t offset = 0;
    for (size_t i = 0; i < header.fields.size(); ++i) {
        header.offsets[i] = offset;
        const size_t field_bytes =
            static_cast<size_t>(std::max(0, header.sizes[i])) *
            static_cast<size_t>(std::max(0, header.counts[i]));
        offset += field_bytes;
    }
    header.point_step = offset;
    return header.point_step > 0;
}

FieldMap BuildFieldMap(const PcdHeader& header) {
    FieldMap map;
    for (size_t i = 0; i < header.fields.size(); ++i) {
        const std::string name = ToLower(header.fields[i]);
        if (name == "x") {
            map.x = static_cast<int>(i);
        } else if (name == "y") {
            map.y = static_cast<int>(i);
        } else if (name == "z") {
            map.z = static_cast<int>(i);
        } else if (name == "intensity") {
            map.intensity = static_cast<int>(i);
        } else if (name == "time_offset" || name == "time") {
            map.time_offset = static_cast<int>(i);
        }
    }
    return map;
}

bool ValidateRequiredFields(const PcdHeader& header,
                            const FieldMap& map,
                            bool allow_missing_intensity,
                            bool allow_missing_time_offset) {
    if (map.x < 0 || map.y < 0 || map.z < 0) {
        return false;
    }
    if (!allow_missing_intensity && map.intensity < 0) {
        return false;
    }
    if (!allow_missing_time_offset && map.time_offset < 0) {
        return false;
    }
    const int required_indices[] = {map.x, map.y, map.z, map.intensity, map.time_offset};
    for (int idx : required_indices) {
        if (idx < 0) {
            continue;
        }
        if (header.counts[idx] != 1) {
            return false;
        }
        const char type = static_cast<char>(std::tolower(static_cast<unsigned char>(header.types[idx])));
        if (header.sizes[idx] != 4 || type != 'f') {
            return false;
        }
    }
    return true;
}

bool ReadPcdDataAscii(std::istream& is,
                      const PcdHeader& header,
                      const FieldMap& map,
                      PointCloud& cloud) {
    cloud.clear();
    cloud.reserve(header.points);
    for (size_t i = 0; i < header.points; ++i) {
        Point p{};
        p.x = 0.0f;
        p.y = 0.0f;
        p.z = 0.0f;
        p.intensity = 0.0f;
        p.time_offset = 0.0f;
        for (size_t field_idx = 0; field_idx < header.fields.size(); ++field_idx) {
            for (int c = 0; c < header.counts[field_idx]; ++c) {
                double value = 0.0;
                if (!(is >> value)) {
                    return false;
                }
                if (c != 0) {
                    continue;
                }
                if (static_cast<int>(field_idx) == map.x) {
                    p.x = static_cast<float>(value);
                } else if (static_cast<int>(field_idx) == map.y) {
                    p.y = static_cast<float>(value);
                } else if (static_cast<int>(field_idx) == map.z) {
                    p.z = static_cast<float>(value);
                } else if (static_cast<int>(field_idx) == map.intensity) {
                    p.intensity = static_cast<float>(value);
                } else if (static_cast<int>(field_idx) == map.time_offset) {
                    p.time_offset = static_cast<float>(value);
                }
            }
        }
        cloud.push_back(p);
    }
    return true;
}

bool ReadPcdDataBinary(std::istream& is,
                       const PcdHeader& header,
                       const FieldMap& map,
                       PointCloud& cloud) {
    cloud.clear();
    cloud.reserve(header.points);
    std::vector<char> buffer(header.point_step);
    for (size_t i = 0; i < header.points; ++i) {
        if (!is.read(buffer.data(), static_cast<std::streamsize>(buffer.size()))) {
            return false;
        }
        Point p{};
        p.x = 0.0f;
        p.y = 0.0f;
        p.z = 0.0f;
        p.intensity = 0.0f;
        p.time_offset = 0.0f;
        auto read_field = [&](int index, float& target) {
            if (index < 0) {
                return;
            }
            const size_t offset = header.offsets[static_cast<size_t>(index)];
            std::memcpy(&target, buffer.data() + offset, sizeof(float));
        };
        read_field(map.x, p.x);
        read_field(map.y, p.y);
        read_field(map.z, p.z);
        read_field(map.intensity, p.intensity);
        read_field(map.time_offset, p.time_offset);
        cloud.push_back(p);
    }
    return true;
}

bool WritePointCloudToPcdSync(const std::string& file_path,
                              const PointCloud& cloud,
                              bool binary) {
    const std::filesystem::path path(file_path);
    if (!EnsureParentDir(path)) {
        return false;
    }

    std::ios_base::openmode mode = std::ios::out;
    if (binary) {
        mode |= std::ios::binary;
    }
    std::ofstream ofs(file_path, mode);
    if (!ofs.is_open()) {
        logw("[ PCD writer ] Failed to open file: {}", file_path.c_str());
        return false;
    }

    WritePcdHeader(ofs, cloud.size(), binary);
    if (!ofs.good()) {
        logw("[ PCD writer ] Failed to write header to file: {}", file_path.c_str());
        return false;
    }

    if (binary) {
        return WritePcdDataBinary(ofs, cloud);
    }
    return WritePcdDataAscii(ofs, cloud, std::numeric_limits<float>::max_digits10);
}

}  // namespace

bool PcdTool::WritePointCloudToPcd(const std::string& file_path,
                                   const PointCloud& cloud,
                                   bool binary,
                                   bool async) {
    if (async) {
        try {
            auto cloud_copy = std::make_shared<PointCloud>(cloud);
            std::thread([file_path, cloud_copy, binary]() {
                WritePointCloudToPcdSync(file_path, *cloud_copy, binary);
            }).detach();
            return true;
        } catch (const std::system_error&) {
        }
    }
    return WritePointCloudToPcdSync(file_path, cloud, binary);
}

bool PcdTool::WritePointCloudToPcd(const std::string& file_path,
                                   const PointCloudPtr& cloud,
                                   bool binary,
                                   bool async) {
    if (!cloud) {
        return false;
    }
    if (async) {
        try {
            auto cloud_copy = std::make_shared<PointCloud>(*cloud);
            std::thread([file_path, cloud_copy, binary]() {
                WritePointCloudToPcdSync(file_path, *cloud_copy, binary);
            }).detach();
            return true;
        } catch (const std::system_error&) {
        }
    }
    return WritePointCloudToPcdSync(file_path, *cloud, binary);
}

bool PcdTool::ReadPointCloudFromPcd(const std::string& file_path,
                                    PointCloud& cloud,
                                    bool allow_missing_intensity,
                                    bool allow_missing_time_offset) {
    std::ifstream ifs(file_path, std::ios::in | std::ios::binary);
    if (!ifs.is_open()) {
        return false;
    }

    PcdHeader header;
    if (!ReadPcdHeader(ifs, header)) {
        return false;
    }
    if (header.data_type != "ascii" && header.data_type != "binary") {
        return false;
    }
    if (!PrepareHeader(header)) {
        return false;
    }
    const FieldMap map = BuildFieldMap(header);
    if (!ValidateRequiredFields(header, map, allow_missing_intensity, allow_missing_time_offset)) {
        return false;
    }
    if (header.data_type == "binary") {
        return ReadPcdDataBinary(ifs, header, map, cloud);
    }
    return ReadPcdDataAscii(ifs, header, map, cloud);
}

bool PcdTool::ReadPointCloudFromPcd(const std::string& file_path,
                                    PointCloudPtr& cloud,
                                    bool allow_missing_intensity,
                                    bool allow_missing_time_offset) {
    if (!cloud) {
        cloud = std::make_shared<PointCloud>();
    }
    return ReadPointCloudFromPcd(file_path, *cloud, allow_missing_intensity, allow_missing_time_offset);
}

}  // namespace Feyman_lio
