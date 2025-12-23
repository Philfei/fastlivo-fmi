
#include "core/common/data_types.h"
#include "core/lio.h"
#include "data/read_data.h"
#include "tools/read_config.h"

#include <Eigen/Core>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/impl/voxel_grid.hpp>
#include <pcl/memory.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <limits>
#include <memory>
#include <thread>
#include <unordered_map>
#include <vector>

using namespace Feyman_lio;

// 正确的 fast floor：适用于有限浮点数（你已保证无 NaN/Inf）
static inline int32_t fastFloorToInt(float x) noexcept {
    int32_t i = static_cast<int32_t>(x);     // toward zero
    // 若 x 为负且不是整数，则 i > x 成立，需要 -1
    return i - (static_cast<float>(i) > x);
}

struct Accum2 {
    float sx, sy, sz;
    float si, st;
    uint32_t n;
};

static inline uint64_t packKey21(int32_t ix, int32_t iy, int32_t iz) noexcept {
    constexpr int32_t BIAS = 1 << 20;
    const uint64_t x = static_cast<uint64_t>(ix + BIAS) & ((1u << 21) - 1u);
    const uint64_t y = static_cast<uint64_t>(iy + BIAS) & ((1u << 21) - 1u);
    const uint64_t z = static_cast<uint64_t>(iz + BIAS) & ((1u << 21) - 1u);
    return x | (y << 21) | (z << 42);
}

struct KeyHash {
    size_t operator()(uint64_t v) const noexcept {
        v += 0x9e3779b97f4a7c15ULL;
        v = (v ^ (v >> 30)) * 0xbf58476d1ce4e5b9ULL;
        v = (v ^ (v >> 27)) * 0x94d049bb133111ebULL;
        v = v ^ (v >> 31);
        return static_cast<size_t>(v);
    }
};

inline void voxelgrid_downsample_fast(
    const PointCloud& in,
    float leaf,
    PointCloud& out)
{
    out.clear();
    const size_t N = in.size();
    if (N == 0) return;

    if (!(leaf > 0.0f)) { out = in; return; }

    const float inv = 1.0f / leaf;

    std::unordered_map<uint64_t, Accum2, KeyHash> mp;
    mp.reserve(N / 2);
    mp.max_load_factor(0.7f);

    for (const Point& p : in) {
        const int32_t ix = fastFloorToInt(p.x * inv);
        const int32_t iy = fastFloorToInt(p.y * inv);
        const int32_t iz = fastFloorToInt(p.z * inv);
        const uint64_t key = packKey21(ix, iy, iz);

        auto [it, inserted] = mp.try_emplace(
            key, Accum2{p.x, p.y, p.z, p.intensity, p.time_offset, 1u});
        if (!inserted) {
            Accum2& a = it->second;
            a.sx += p.x;
            a.sy += p.y;
            a.sz += p.z;
            a.si += p.intensity;
            a.st += p.time_offset;
            a.n += 1u;
        }
    }

    out.reserve(mp.size());
    for (const auto& kv : mp) {
        const Accum2& a = kv.second;
        const float invn = 1.0f / static_cast<float>(a.n);

        Point q{};
        q.x = a.sx * invn;
        q.y = a.sy * invn;
        q.z = a.sz * invn;
        q.intensity = a.si * invn;
        q.time_offset = a.st * invn;
        out.emplace_back(q);
    }
}

inline PointCloudPtr voxelgrid_downsample_fast(const PointCloudPtr& in, float leaf) {
    auto out = std::make_shared<PointCloud>();
    if (!in) return out;
    voxelgrid_downsample_fast(*in, leaf, *out);
    return out;
}

inline void toPclPointCloud(
    const PointCloud& in,
    pcl::PointCloud<pcl::PointXYZI>& out)
{
    const size_t N = in.size();
    out.clear();
    out.reserve(N);
    for (size_t i = 0; i < N; ++i) {
        const auto& p = in[i];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
            continue;
        }
        pcl::PointXYZI q;
        q.x = p.x;
        q.y = p.y;
        q.z = p.z;
        q.intensity = p.intensity;
        q.data[3] = 1.0f;
        out.points.emplace_back(q);
    }
    out.width = static_cast<uint32_t>(out.size());
    out.height = 1;
    out.is_dense = false;
}

inline void voxelgrid_downsample_pcl(
    const pcl::PointCloud<pcl::PointXYZI>::ConstPtr& in,
    float leaf,
    pcl::PointCloud<pcl::PointXYZI>::Ptr& out)
{
    out->clear();

    pcl::VoxelGrid<pcl::PointXYZI> vox;
    vox.setLeafSize(leaf, leaf, leaf);
    vox.setInputCloud(in);
    vox.setDownsampleAllData(false);

    vox.filter(*out);
}

class VoxelGridDownsampler {
private:
    struct VoxelKey {
        int64_t x, y, z;

        struct Hash {
            size_t operator()(const VoxelKey& key) const {
                const size_t p1 = 73856093u;
                const size_t p2 = 19349663u;
                const size_t p3 = 83492791u;
                return ((static_cast<size_t>(key.x) * p1) ^
                        (static_cast<size_t>(key.y) * p2) ^
                        (static_cast<size_t>(key.z) * p3));
            }
        };

        bool operator==(const VoxelKey& other) const {
            return x == other.x && y == other.y && z == other.z;
        }
    };

    struct VoxelData {
        Eigen::Vector3f sum{0.0f, 0.0f, 0.0f};
        float sum_intensity = 0.0f;
        // float sum_time_offset = 0.0f;
        int count = 0;

        void addPoint(const Point& point) {
            sum += Eigen::Vector3f(point.x, point.y, point.z);
            sum_intensity += point.intensity;
            // sum_time_offset += point.time_offset;
            ++count;
        }

        Point getCentroid() const {
            Point centroid;
            const float inv_count = 1.0f / static_cast<float>(count);
            centroid.x = sum.x() * inv_count;
            centroid.y = sum.y() * inv_count;
            centroid.z = sum.z() * inv_count;
            centroid.intensity = sum_intensity * inv_count;
            // centroid.time_offset = sum_time_offset * inv_count;
            return centroid;
        }
    };

public:
    PointCloudPtr downsample(const PointCloud& input_cloud, float voxel_size) {
        if (input_cloud.empty() || voxel_size <= 0.0f) {
            return std::make_shared<PointCloud>();
        }

        const float inv_voxel_size = 1.0f / voxel_size;
        std::unordered_map<VoxelKey, VoxelData, VoxelKey::Hash> voxel_map;
        voxel_map.reserve(input_cloud.size());

        for (const auto& point : input_cloud) {
            VoxelKey key;
            key.x = static_cast<int64_t>(std::floor(point.x * inv_voxel_size));
            key.y = static_cast<int64_t>(std::floor(point.y * inv_voxel_size));
            key.z = static_cast<int64_t>(std::floor(point.z * inv_voxel_size));
            voxel_map[key].addPoint(point);
        }

        auto output_cloud = std::make_shared<PointCloud>();
        output_cloud->reserve(voxel_map.size());
        for (const auto& kv : voxel_map) {
            output_cloud->push_back(kv.second.getCentroid());
        }

        return output_cloud;
    }

    PointCloudPtr downsampleEfficient(const PointCloud& input_cloud, float voxel_size) {
        if (input_cloud.empty() || voxel_size <= 0.0f) {
            return std::make_shared<PointCloud>();
        }

        const float inv_voxel_size = 1.0f / voxel_size;

        struct VoxelInfo {
            size_t output_index = 0;
            VoxelData data;
        };

        std::unordered_map<VoxelKey, VoxelInfo, VoxelKey::Hash> voxel_map;
        voxel_map.reserve(input_cloud.size());

        auto output_cloud = std::make_shared<PointCloud>();
        output_cloud->reserve(input_cloud.size());

        for (const auto& point : input_cloud) {
            VoxelKey key;
            key.x = static_cast<int64_t>(std::floor(point.x * inv_voxel_size));
            key.y = static_cast<int64_t>(std::floor(point.y * inv_voxel_size));
            key.z = static_cast<int64_t>(std::floor(point.z * inv_voxel_size));

            auto it = voxel_map.find(key);
            if (it == voxel_map.end()) {
                VoxelInfo info;
                info.output_index = output_cloud->size();
                info.data.addPoint(point);
                voxel_map[key] = info;
                output_cloud->push_back(point);
            } else {
                it->second.data.addPoint(point);
                Point& centroid = (*output_cloud)[it->second.output_index];
                const auto& data = it->second.data;
                const float inv_count = 1.0f / static_cast<float>(data.count);
                centroid.x = data.sum.x() * inv_count;
                centroid.y = data.sum.y() * inv_count;
                centroid.z = data.sum.z() * inv_count;
                centroid.intensity = data.sum_intensity * inv_count;
                // centroid.time_offset = data.sum_time_offset * inv_count;
            }
        }

        return output_cloud;
    }

    PointCloudPtr downsampleFinalOptimized(const PointCloud& input_cloud, float voxel_size) {
        if (input_cloud.empty() || voxel_size <= 0.0f) {
            return std::make_shared<PointCloud>();
        }

        const float inv_voxel_size = 1.0f / voxel_size;

        struct SimpleVoxel {
            float sum[5];
            int count = 0;
            int output_idx = -1;
        };

        auto computeKey = [&](float x, float y, float z) -> int64_t {
            const int64_t ix = static_cast<int64_t>(x * inv_voxel_size);
            const int64_t iy = static_cast<int64_t>(y * inv_voxel_size);
            const int64_t iz = static_cast<int64_t>(z * inv_voxel_size);
            return (ix << 42) ^ (iy << 21) ^ iz;
        };

        std::unordered_map<int64_t, SimpleVoxel> voxel_map;
        voxel_map.reserve(input_cloud.size());

        auto output_cloud = std::make_shared<PointCloud>();
        output_cloud->reserve(input_cloud.size());

        for (const auto& point : input_cloud) {
            const int64_t key = computeKey(point.x, point.y, point.z);

            auto it = voxel_map.find(key);
            if (it != voxel_map.end()) {
                SimpleVoxel& voxel = it->second;
                voxel.sum[0] += point.x;
                voxel.sum[1] += point.y;
                voxel.sum[2] += point.z;
                voxel.sum[3] += point.intensity;
                voxel.sum[4] += point.time_offset;
                ++voxel.count;

                Point& centroid = (*output_cloud)[voxel.output_idx];
                const float inv_count = 1.0f / static_cast<float>(voxel.count);
                centroid.x = voxel.sum[0] * inv_count;
                centroid.y = voxel.sum[1] * inv_count;
                centroid.z = voxel.sum[2] * inv_count;
                centroid.intensity = voxel.sum[3] * inv_count;
                centroid.time_offset = voxel.sum[4] * inv_count;
            } else {
                SimpleVoxel voxel{};
                voxel.sum[0] = point.x;
                voxel.sum[1] = point.y;
                voxel.sum[2] = point.z;
                voxel.sum[3] = point.intensity;
                voxel.sum[4] = point.time_offset;
                voxel.count = 1;
                voxel.output_idx = static_cast<int>(output_cloud->size());

                voxel_map[key] = voxel;
                output_cloud->push_back(point);
            }
        }

        return output_cloud;
    }

};

namespace {
struct AppOptions {
    std::string cfg_path{"./config/a13.yaml"};
    std::string data_dir;
    bool real_time_playback{false};
    double playback_rate{1.0};
    float leaf_size{0.0f};
    int max_frames{0};
    bool show_help{false};
    bool parse_error{false};
};

void printUsage(const char* program)
{
    std::cout << "Usage: " << program
              << " -d data_dir [-c config_path] [--real-time] [--rate playback_rate]"
                 " [--leaf leaf_size] [--frames max_frames]\n";
}

AppOptions parseArgs(int argc, char** argv)
{
    AppOptions opts;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if ((arg == "-c" || arg == "--config") && i + 1 < argc) {
            opts.cfg_path = argv[++i];
        } else if ((arg == "-d" || arg == "--data-dir") && i + 1 < argc) {
            opts.data_dir = argv[++i];
        } else if (arg == "--real-time") {
            opts.real_time_playback = true;
        } else if ((arg == "-r" || arg == "--rate") && i + 1 < argc) {
            opts.playback_rate = std::stod(argv[++i]);
        } else if ((arg == "-l" || arg == "--leaf") && i + 1 < argc) {
            opts.leaf_size = std::stof(argv[++i]);
        } else if ((arg == "-n" || arg == "--frames") && i + 1 < argc) {
            opts.max_frames = std::stoi(argv[++i]);
        } else if (arg == "-h" || arg == "--help") {
            opts.show_help = true;
        } else {
            std::cerr << "Unknown argument: " << arg << std::endl;
            opts.parse_error = true;
            break;
        }
    }
    return opts;
}

struct DownsampleStats {
    size_t frames = 0;
    size_t total_in = 0;
    size_t total_fast = 0;
    size_t total_lio = 0;
    size_t total_pcl = 0;
    size_t total_hash = 0;
    size_t total_eff = 0;
    size_t total_final = 0;
    double fast_ms = 0.0;
    double lio_ms = 0.0;
    double pcl_ms = 0.0;
    double hash_ms = 0.0;
    double eff_ms = 0.0;
    double final_ms = 0.0;
    double fast_min_ms = std::numeric_limits<double>::infinity();
    double fast_max_ms = 0.0;
    double lio_min_ms = std::numeric_limits<double>::infinity();
    double lio_max_ms = 0.0;
    double pcl_min_ms = std::numeric_limits<double>::infinity();
    double pcl_max_ms = 0.0;
    double hash_min_ms = std::numeric_limits<double>::infinity();
    double hash_max_ms = 0.0;
    double eff_min_ms = std::numeric_limits<double>::infinity();
    double eff_max_ms = 0.0;
    double final_min_ms = std::numeric_limits<double>::infinity();
    double final_max_ms = 0.0;
    size_t frames_hash = 0;
    size_t frames_eff = 0;
    size_t frames_final = 0;
};

double toMs(std::chrono::steady_clock::duration d)
{
    return std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(d).count();
}

inline void updateMinMax(double value, double& min_v, double& max_v)
{
    min_v = std::min(min_v, value);
    max_v = std::max(max_v, value);
}
} // namespace

int main(int argc, char** argv)
{
    AppOptions opts = parseArgs(argc, argv);
    if (opts.show_help) {
        printUsage(argv[0]);
        return 0;
    }
    if (opts.parse_error) {
        printUsage(argv[0]);
        return -1;
    }
    if (opts.data_dir.empty()) {
        std::cerr << "Data directory is required. Use -d to specify." << std::endl;
        return -1;
    }
    if (!std::filesystem::exists(opts.data_dir)) {
        std::cerr << "Data directory does not exist: " << opts.data_dir << std::endl;
        return -1;
    }
    if (opts.playback_rate <= 0.0) { opts.playback_rate = 1.0; }

    LioConfig config;
    if (!ReadConfig(opts.cfg_path, config)) {
        std::cerr << "Failed to read config file: " << opts.cfg_path << std::endl;
        return -1;
    }

    float leaf = opts.leaf_size > 0.0f ? opts.leaf_size : static_cast<float>(config.filter_size_surf);
    if (!(leaf > 0.0f)) {
        std::cerr << "Invalid leaf size: " << leaf << std::endl;
        return -1;
    }

    FileData data(opts.data_dir, config, opts.real_time_playback, opts.playback_rate);
    data.start();

    SyncLidarImuData sync_data;
    DownsampleStats stats;
    PointCloud fast_out;
    PointCloudPtr lio_out(new PointCloud());
    auto pcl_in = pcl::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
    auto pcl_out_ptr = pcl::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
    Odom odom;
    VoxelGridDownsampler downsampler;

    int idle_after_finish = 0;
    const int idle_finish_limit = 200;

    while (true) {
        if (!data.getSyncLidarImuData(sync_data)) {
            if (data.finished()) {
                if (++idle_after_finish > idle_finish_limit) {
                    break;
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
        }
        idle_after_finish = 0;
        if (!sync_data.pointcloud || sync_data.pointcloud->empty()) {
            continue;
        }
        if (opts.max_frames > 0 && stats.frames >= static_cast<size_t>(opts.max_frames)) {
            break;
        }

        const auto& cloud = *sync_data.pointcloud;
        const auto t0 = std::chrono::steady_clock::now();
        voxelgrid_downsample_fast(cloud, leaf, fast_out);
        const auto t1 = std::chrono::steady_clock::now();

        toPclPointCloud(cloud, *pcl_in);
        const auto t2 = std::chrono::steady_clock::now();
        voxelgrid_downsample_pcl(pcl_in, leaf, pcl_out_ptr);
        const auto t3 = std::chrono::steady_clock::now();

        const auto t4 = std::chrono::steady_clock::now();
        odom.voxelgridDownsample(sync_data.pointcloud, lio_out, leaf);
        const auto t5 = std::chrono::steady_clock::now();

        const auto t6 = std::chrono::steady_clock::now();
        auto hash_out = downsampler.downsample(cloud, leaf);
        const auto t7 = std::chrono::steady_clock::now();

        const auto t8 = std::chrono::steady_clock::now();
        auto eff_out = downsampler.downsampleEfficient(cloud, leaf);
        const auto t9 = std::chrono::steady_clock::now();

        const auto t10 = std::chrono::steady_clock::now();
        auto final_out = downsampler.downsampleFinalOptimized(cloud, leaf);
        const auto t11 = std::chrono::steady_clock::now();


        stats.frames += 1;
        stats.total_in += cloud.size();
        stats.total_fast += fast_out.size();
        stats.total_lio += lio_out ? lio_out->size() : 0;
        stats.total_pcl += pcl_out_ptr ? pcl_out_ptr->size() : 0;
        const double fast_ms = toMs(t1 - t0);
        const double pcl_ms = toMs(t3 - t2);
        const double lio_ms = toMs(t5 - t4);
        stats.fast_ms += fast_ms;
        stats.pcl_ms += pcl_ms;
        stats.lio_ms += lio_ms;
        updateMinMax(fast_ms, stats.fast_min_ms, stats.fast_max_ms);
        updateMinMax(pcl_ms, stats.pcl_min_ms, stats.pcl_max_ms);
        updateMinMax(lio_ms, stats.lio_min_ms, stats.lio_max_ms);

        if (hash_out) {
            const double hash_ms = toMs(t7 - t6);
            stats.frames_hash += 1;
            stats.total_hash += hash_out->size();
            stats.hash_ms += hash_ms;
            updateMinMax(hash_ms, stats.hash_min_ms, stats.hash_max_ms);
        }
        if (eff_out) {
            const double eff_ms = toMs(t9 - t8);
            stats.frames_eff += 1;
            stats.total_eff += eff_out->size();
            stats.eff_ms += eff_ms;
            updateMinMax(eff_ms, stats.eff_min_ms, stats.eff_max_ms);
        }
        if (final_out) {
            const double final_ms = toMs(t11 - t10);
            stats.frames_final += 1;
            stats.total_final += final_out->size();
            stats.final_ms += final_ms;
            updateMinMax(final_ms, stats.final_min_ms, stats.final_max_ms);
        }


    }

    data.stop();

    if (stats.frames == 0) {
        std::cout << "No frames processed." << std::endl;
        return 0;
    }

    const double avg_fast = stats.fast_ms / static_cast<double>(stats.frames);
    const double avg_pcl = stats.pcl_ms / static_cast<double>(stats.frames);
    const double avg_lio = stats.lio_ms / static_cast<double>(stats.frames);
    const double avg_hash = stats.frames_hash > 0
        ? stats.hash_ms / static_cast<double>(stats.frames_hash) : 0.0;
    const double avg_eff = stats.frames_eff > 0
        ? stats.eff_ms / static_cast<double>(stats.frames_eff) : 0.0;
    const double avg_final = stats.frames_final > 0
        ? stats.final_ms / static_cast<double>(stats.frames_final) : 0.0;
    const double speedup = stats.fast_ms > 0.0 ? (stats.pcl_ms / stats.fast_ms) : 0.0;
    const double speedup_lio = stats.fast_ms > 0.0 ? (stats.lio_ms / stats.fast_ms) : 0.0;
    const double avg_in = static_cast<double>(stats.total_in) / static_cast<double>(stats.frames);
    const double avg_fast_out = static_cast<double>(stats.total_fast) / static_cast<double>(stats.frames);
    const double avg_pcl_out = static_cast<double>(stats.total_pcl) / static_cast<double>(stats.frames);
    const double avg_lio_out = static_cast<double>(stats.total_lio) / static_cast<double>(stats.frames);
    const double avg_hash_out = stats.frames_hash > 0
        ? static_cast<double>(stats.total_hash) / static_cast<double>(stats.frames_hash) : 0.0;
    const double avg_eff_out = stats.frames_eff > 0
        ? static_cast<double>(stats.total_eff) / static_cast<double>(stats.frames_eff) : 0.0;
    const double avg_final_out = stats.frames_final > 0
        ? static_cast<double>(stats.total_final) / static_cast<double>(stats.frames_final) : 0.0;

    std::cout << "Frames: " << stats.frames << "\n"
              << "Leaf size: " << leaf << "\n"
              << "Avg input points: " << avg_in << "\n"
              << "Avg output points (fast): " << avg_fast_out << "\n"
              << "Avg output points (lio): " << avg_lio_out << "\n"
              << "Avg output points (pcl): " << avg_pcl_out << "\n"
              << "Avg output points (hash): " << avg_hash_out << "\n"
              << "Avg output points (efficient): " << avg_eff_out << "\n"
              << "Avg output points (final): " << avg_final_out << "\n"
              << "Avg time per frame (fast): " << avg_fast << " ms\n"
              << "Avg time per frame (lio): " << avg_lio << " ms\n"
              << "Avg time per frame (pcl): " << avg_pcl << " ms\n"
              << "Avg time per frame (hash): " << avg_hash << " ms\n"
              << "Avg time per frame (efficient): " << avg_eff << " ms\n"
              << "Avg time per frame (final): " << avg_final << " ms\n"
              << "Min/Max time (fast): " << stats.fast_min_ms << " / " << stats.fast_max_ms << " ms\n"
              << "Min/Max time (lio): " << stats.lio_min_ms << " / " << stats.lio_max_ms << " ms\n"
              << "Min/Max time (pcl): " << stats.pcl_min_ms << " / " << stats.pcl_max_ms << " ms\n"
              << "Min/Max time (hash): " << stats.hash_min_ms << " / " << stats.hash_max_ms << " ms\n"
              << "Min/Max time (efficient): " << stats.eff_min_ms << " / " << stats.eff_max_ms << " ms\n"
              << "Min/Max time (final): " << stats.final_min_ms << " / " << stats.final_max_ms << " ms\n"
              << "PCL/Fast time ratio: " << speedup << "\n"
              << "LIO/Fast time ratio: " << speedup_lio << "\n";
    return 0;
}
