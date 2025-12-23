#include "core/common/data_types.h"
#include "data/read_data.h"
#include "tools/read_config.h"

#include <Eigen/Core>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/impl/voxel_grid.hpp>
#include <pcl/memory.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>
#include <thread>
#include <unordered_map>
#include <vector>

#ifdef __AVX__
#include <immintrin.h>
#endif

using namespace Feyman_lio;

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

class OptimizedVoxelGridDownsampler {
private:
    struct VoxelDataSoA {
        float sum_x = 0.0f;
        float sum_y = 0.0f;
        float sum_z = 0.0f;
        float sum_intensity = 0.0f;
        float sum_time_offset = 0.0f;
        int count = 0;
        size_t output_index = 0;
        bool active = false;

        void addPoint(const Point& p) {
            sum_x += p.x;
            sum_y += p.y;
            sum_z += p.z;
            sum_intensity += p.intensity;
            sum_time_offset += p.time_offset;
            ++count;
        }

        void getCentroid(Point& centroid) const {
            const float inv_count = 1.0f / static_cast<float>(count);
            centroid.x = sum_x * inv_count;
            centroid.y = sum_y * inv_count;
            centroid.z = sum_z * inv_count;
            centroid.intensity = sum_intensity * inv_count;
            centroid.time_offset = sum_time_offset * inv_count;
        }
    };

    struct PackedVoxelKey {
        union {
            struct {
                int32_t x, y, z;
            };
            int64_t packed;
        };

        PackedVoxelKey() = default;

        PackedVoxelKey(float fx, float fy, float fz, float inv_voxel_size) {
            x = static_cast<int32_t>(std::floor(fx * inv_voxel_size));
            y = static_cast<int32_t>(std::floor(fy * inv_voxel_size));
            z = static_cast<int32_t>(std::floor(fz * inv_voxel_size));

            packed = (static_cast<int64_t>(x) & 0x3FFFFF) |
                     ((static_cast<int64_t>(y) & 0x3FFFFF) << 22) |
                     ((static_cast<int64_t>(z) & 0x1FFFFF) << 44);
        }

        struct Hash {
            size_t operator()(const PackedVoxelKey& key) const {
                uint64_t k = static_cast<uint64_t>(key.packed);
                k ^= k >> 33;
                k *= 0xff51afd7ed558ccdULL;
                k ^= k >> 33;
                k *= 0xc4ceb9fe1a85ec53ULL;
                k ^= k >> 33;
                return static_cast<size_t>(k);
            }
        };

        bool operator==(const PackedVoxelKey& other) const {
            return packed == other.packed;
        }
    };

    template<typename KeyType, typename ValueType, typename Hash, typename KeyEqual>
    class FastHashMap {
    private:
        struct Slot {
            KeyType key;
            ValueType value;
            bool occupied = false;
        };

        std::vector<Slot> slots_;
        size_t size_ = 0;
        size_t capacity_;
        float load_factor_ = 0.7f;
        Hash hasher_;
        KeyEqual key_equal_;

        size_t findSlot(const KeyType& key) const {
            size_t idx = hasher_(key) % capacity_;
            const size_t start_idx = idx;

            while (slots_[idx].occupied) {
                if (key_equal_(slots_[idx].key, key)) {
                    return idx;
                }
                idx = (idx + 1) % capacity_;
                if (idx == start_idx) break;
            }
            return capacity_;
        }

        void rehash() {
            const size_t new_capacity = capacity_ * 2;
            std::vector<Slot> new_slots(new_capacity);

            for (size_t i = 0; i < capacity_; ++i) {
                if (slots_[i].occupied) {
                    size_t new_idx = hasher_(slots_[i].key) % new_capacity;
                    while (new_slots[new_idx].occupied) {
                        new_idx = (new_idx + 1) % new_capacity;
                    }
                    new_slots[new_idx] = std::move(slots_[i]);
                }
            }

            slots_ = std::move(new_slots);
            capacity_ = new_capacity;
        }

    public:
        explicit FastHashMap(size_t initial_capacity = 1024)
            : capacity_(initial_capacity) {
            slots_.resize(capacity_);
        }

        ValueType* find(const KeyType& key) {
            const size_t idx = findSlot(key);
            if (idx < capacity_) {
                return &slots_[idx].value;
            }
            return nullptr;
        }

        ValueType& operator[](const KeyType& key) {
            if (size_ >= capacity_ * load_factor_) {
                rehash();
            }

            size_t idx = hasher_(key) % capacity_;
            size_t start_idx = idx;

            while (slots_[idx].occupied) {
                if (key_equal_(slots_[idx].key, key)) {
                    return slots_[idx].value;
                }
                idx = (idx + 1) % capacity_;
                if (idx == start_idx) {
                    rehash();
                    idx = hasher_(key) % capacity_;
                    start_idx = idx;
                }
            }

            slots_[idx].key = key;
            slots_[idx].occupied = true;
            ++size_;
            return slots_[idx].value;
        }

        void clear() {
            std::fill(slots_.begin(), slots_.end(), Slot{});
            size_ = 0;
        }
    };

public:
    PointCloudPtr downsampleOptimized1(const PointCloud& input_cloud, float voxel_size) {
        if (input_cloud.empty() || voxel_size <= 0.0f) {
            return std::make_shared<PointCloud>();
        }

        const float inv_voxel_size = 1.0f / voxel_size;
        FastHashMap<PackedVoxelKey, VoxelDataSoA,
                    PackedVoxelKey::Hash,
                    std::equal_to<PackedVoxelKey>> voxel_map(input_cloud.size() / 3);

        auto output_cloud = std::make_shared<PointCloud>();
        output_cloud->reserve(input_cloud.size() / 3);

        for (const auto& point : input_cloud) {
            PackedVoxelKey key(point.x, point.y, point.z, inv_voxel_size);

            auto* voxel_data = voxel_map.find(key);
            if (voxel_data) {
                voxel_data->addPoint(point);

                Point& centroid = (*output_cloud)[voxel_data->output_index];
                const float inv_count = 1.0f / static_cast<float>(voxel_data->count);
                centroid.x = voxel_data->sum_x * inv_count;
                centroid.y = voxel_data->sum_y * inv_count;
                centroid.z = voxel_data->sum_z * inv_count;
                centroid.intensity = voxel_data->sum_intensity * inv_count;
                centroid.time_offset = voxel_data->sum_time_offset * inv_count;
            } else {
                VoxelDataSoA new_voxel;
                new_voxel.addPoint(point);
                new_voxel.output_index = output_cloud->size();
                new_voxel.active = true;

                voxel_map[key] = new_voxel;
                output_cloud->push_back(point);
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
            float sum[4];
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
                // voxel.sum[4] += point.time_offset;
                ++voxel.count;

                Point& centroid = (*output_cloud)[voxel.output_idx];
                const float inv_count = 1.0f / static_cast<float>(voxel.count);
                centroid.x = voxel.sum[0] * inv_count;
                centroid.y = voxel.sum[1] * inv_count;
                centroid.z = voxel.sum[2] * inv_count;
                centroid.intensity = voxel.sum[3] * inv_count;
                // centroid.time_offset = voxel.sum[4] * inv_count;
            } else {
                SimpleVoxel voxel{};
                voxel.sum[0] = point.x;
                voxel.sum[1] = point.y;
                voxel.sum[2] = point.z;
                voxel.sum[3] = point.intensity;
                // voxel.sum[4] = point.time_offset;
                voxel.count = 1;
                voxel.output_idx = static_cast<int>(output_cloud->size());

                voxel_map[key] = voxel;
                output_cloud->push_back(point);
            }
        }

        return output_cloud;
    }

    PointCloudPtr downsampleOptimized2(const PointCloud& input_cloud, float voxel_size) {
        if (input_cloud.empty() || voxel_size <= 0.0f) {
            return std::make_shared<PointCloud>();
        }

        const float inv_voxel_size = 1.0f / voxel_size;
        using VoxelMap = std::unordered_map<PackedVoxelKey, VoxelDataSoA, PackedVoxelKey::Hash>;
        VoxelMap voxel_map;
        voxel_map.reserve(input_cloud.size() / 3);

        auto output_cloud = std::make_shared<PointCloud>();
        output_cloud->reserve(input_cloud.size() / 3);

        const size_t batch_size = 1024;
        const size_t num_points = input_cloud.size();

        for (size_t start_idx = 0; start_idx < num_points; start_idx += batch_size) {
            const size_t end_idx = std::min(start_idx + batch_size, num_points);

            for (size_t i = start_idx; i < end_idx; ++i) {
                const auto& point = input_cloud[i];
                PackedVoxelKey key(point.x, point.y, point.z, inv_voxel_size);

                auto it = voxel_map.find(key);
                if (it != voxel_map.end()) {
                    VoxelDataSoA& voxel = it->second;
                    voxel.addPoint(point);

                    Point& centroid = (*output_cloud)[voxel.output_index];
                    const float inv_count = 1.0f / static_cast<float>(voxel.count);
                    centroid.x = voxel.sum_x * inv_count;
                    centroid.y = voxel.sum_y * inv_count;
                    centroid.z = voxel.sum_z * inv_count;
                    centroid.intensity = voxel.sum_intensity * inv_count;
                    centroid.time_offset = voxel.sum_time_offset * inv_count;
                } else {
                    VoxelDataSoA new_voxel;
                    new_voxel.addPoint(point);
                    new_voxel.output_index = output_cloud->size();
                    new_voxel.active = true;

                    voxel_map[key] = new_voxel;
                    output_cloud->push_back(point);
                }
            }
        }

        return output_cloud;
    }

    PointCloudPtr downsampleOptimized3(const PointCloud& input_cloud, float voxel_size) {
        if (input_cloud.empty() || voxel_size <= 0.0f) {
            return std::make_shared<PointCloud>();
        }

        const float inv_voxel_size = 1.0f / voxel_size;
        const size_t num_points = input_cloud.size();

        std::unordered_map<PackedVoxelKey, VoxelDataSoA, PackedVoxelKey::Hash> voxel_map;
        voxel_map.reserve(num_points / 4);

        std::vector<PackedVoxelKey> keys;
        keys.reserve(num_points);
        for (const auto& point : input_cloud) {
            keys.emplace_back(point.x, point.y, point.z, inv_voxel_size);
        }

        for (size_t i = 0; i < num_points; ++i) {
            const auto& key = keys[i];
            const auto& point = input_cloud[i];

            auto& voxel = voxel_map[key];
            voxel.addPoint(point);
            voxel.active = true;
        }

        auto output_cloud = std::make_shared<PointCloud>();
        output_cloud->reserve(voxel_map.size());

        std::array<float, 256> inv_table;
        for (int i = 1; i <= 256; ++i) {
            inv_table[static_cast<size_t>(i - 1)] = 1.0f / static_cast<float>(i);
        }

        for (auto& kv : voxel_map) {
            auto& voxel = kv.second;
            if (voxel.active) {
                Point centroid;
                const float inv_count = (voxel.count <= 256)
                    ? inv_table[static_cast<size_t>(voxel.count - 1)]
                    : 1.0f / static_cast<float>(voxel.count);

                centroid.x = voxel.sum_x * inv_count;
                centroid.y = voxel.sum_y * inv_count;
                centroid.z = voxel.sum_z * inv_count;
                centroid.intensity = voxel.sum_intensity * inv_count;
                centroid.time_offset = voxel.sum_time_offset * inv_count;

                output_cloud->push_back(centroid);
            }
        }

        return output_cloud;
    }

    PointCloudPtr downsampleHybrid(const PointCloud& input_cloud, float voxel_size) {
        if (input_cloud.empty() || voxel_size <= 0.0f) {
            return std::make_shared<PointCloud>();
        }

        const size_t num_points = input_cloud.size();
        if (num_points < 10000) {
            return downsampleSimple(input_cloud, voxel_size);
        }
        if (num_points < 100000) {
            return downsampleOptimized2(input_cloud, voxel_size);
        }
        return downsampleOptimized3(input_cloud, voxel_size);
    }

private:
    PointCloudPtr downsampleSimple(const PointCloud& input_cloud, float voxel_size) {
        const float inv_voxel_size = 1.0f / voxel_size;

        std::unordered_map<PackedVoxelKey, VoxelDataSoA, PackedVoxelKey::Hash> voxel_map;
        voxel_map.reserve(input_cloud.size() / 3);

        auto output_cloud = std::make_shared<PointCloud>();
        output_cloud->reserve(input_cloud.size() / 3);

        for (const auto& point : input_cloud) {
            PackedVoxelKey key(point.x, point.y, point.z, inv_voxel_size);

            auto& voxel = voxel_map[key];
            voxel.addPoint(point);
            voxel.active = true;
        }

        for (auto& kv : voxel_map) {
            auto& voxel = kv.second;
            if (voxel.active) {
                Point centroid;
                voxel.getCentroid(centroid);
                output_cloud->push_back(centroid);
            }
        }

        return output_cloud;
    }

#ifdef __AVX__
    PointCloudPtr downsampleWithAVX(const PointCloud& input_cloud, float voxel_size) {
        const float inv_voxel_size = 1.0f / voxel_size;
        const size_t num_points = input_cloud.size();

        struct AVXVoxelData {
            __m256 sum_xyz;
            __m256 sum_intensity_time;
            int count;
            bool active;
        };

        std::unordered_map<PackedVoxelKey, AVXVoxelData, PackedVoxelKey::Hash> voxel_map;
        voxel_map.reserve(num_points / 4);

        std::vector<PackedVoxelKey> keys(num_points);
        for (size_t i = 0; i < num_points; ++i) {
            const auto& point = input_cloud[i];
            keys[i] = PackedVoxelKey(point.x, point.y, point.z, inv_voxel_size);
        }

        for (size_t i = 0; i < num_points; ++i) {
            const auto& key = keys[i];
            const auto& point = input_cloud[i];

            auto& voxel = voxel_map[key];
            if (!voxel.active) {
                voxel.sum_xyz = _mm256_setzero_ps();
                voxel.sum_intensity_time = _mm256_setzero_ps();
                voxel.count = 0;
                voxel.active = true;
            }

            __m256 point_data = _mm256_set_ps(0, 0, 0, point.time_offset,
                                              point.intensity, point.z, point.y, point.x);

            voxel.sum_xyz = _mm256_add_ps(
                voxel.sum_xyz,
                _mm256_permutevar8x32_ps(point_data, _mm256_set_epi32(0, 0, 0, 0, 0, 2, 1, 0)));
            voxel.sum_intensity_time = _mm256_add_ps(
                voxel.sum_intensity_time,
                _mm256_permutevar8x32_ps(point_data, _mm256_set_epi32(0, 0, 0, 0, 0, 4, 3, 0)));
            voxel.count++;
        }

        auto output_cloud = std::make_shared<PointCloud>();
        output_cloud->reserve(voxel_map.size());

        for (auto& kv : voxel_map) {
            auto& voxel = kv.second;
            if (voxel.active) {
                Point centroid;

                float sum_array[8];
                _mm256_storeu_ps(sum_array, voxel.sum_xyz);

                float int_time_array[8];
                _mm256_storeu_ps(int_time_array, voxel.sum_intensity_time);

                const float inv_count = 1.0f / static_cast<float>(voxel.count);
                centroid.x = sum_array[0] * inv_count;
                centroid.y = sum_array[1] * inv_count;
                centroid.z = sum_array[2] * inv_count;
                centroid.intensity = int_time_array[0] * inv_count;
                centroid.time_offset = int_time_array[1] * inv_count;

                output_cloud->push_back(centroid);
            }
        }

        return output_cloud;
    }
#endif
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

struct MethodStats {
    size_t frames = 0;
    size_t total_out = 0;
    double sum_ms = 0.0;
    double min_ms = std::numeric_limits<double>::infinity();
    double max_ms = 0.0;
};

double toMs(std::chrono::steady_clock::duration d)
{
    return std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(d).count();
}

void updateStats(MethodStats& stats, double ms, size_t out_size)
{
    stats.frames += 1;
    stats.total_out += out_size;
    stats.sum_ms += ms;
    stats.min_ms = std::min(stats.min_ms, ms);
    stats.max_ms = std::max(stats.max_ms, ms);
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

    const float leaf = opts.leaf_size > 0.0f ? opts.leaf_size : static_cast<float>(config.filter_size_surf);
    if (!(leaf > 0.0f)) {
        std::cerr << "Invalid leaf size: " << leaf << std::endl;
        return -1;
    }

    FileData data(opts.data_dir, config, opts.real_time_playback, opts.playback_rate);
    data.start();

    SyncLidarImuData sync_data;
    OptimizedVoxelGridDownsampler downsampler;
    MethodStats stats_opt1;
    MethodStats stats_opt2;
    MethodStats stats_opt3;
    MethodStats stats_hybrid;
    MethodStats stats_final;
    MethodStats stats_pcl;
    size_t total_in = 0;
    size_t total_frames = 0;

    auto pcl_in = pcl::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
    auto pcl_out = pcl::make_shared<pcl::PointCloud<pcl::PointXYZI>>();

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
        if (opts.max_frames > 0 && total_frames >= static_cast<size_t>(opts.max_frames)) {
            break;
        }

        const auto& cloud = *sync_data.pointcloud;
        total_in += cloud.size();
        total_frames += 1;

        const auto t0 = std::chrono::steady_clock::now();
        auto out1 = downsampler.downsampleOptimized1(cloud, leaf);
        const auto t1 = std::chrono::steady_clock::now();
        updateStats(stats_opt1, toMs(t1 - t0), out1 ? out1->size() : 0);

        const auto t2 = std::chrono::steady_clock::now();
        auto out2 = downsampler.downsampleOptimized2(cloud, leaf);
        const auto t3 = std::chrono::steady_clock::now();
        updateStats(stats_opt2, toMs(t3 - t2), out2 ? out2->size() : 0);

        const auto t4 = std::chrono::steady_clock::now();
        auto out3 = downsampler.downsampleOptimized3(cloud, leaf);
        const auto t5 = std::chrono::steady_clock::now();
        updateStats(stats_opt3, toMs(t5 - t4), out3 ? out3->size() : 0);

        const auto t6 = std::chrono::steady_clock::now();
        auto out4 = downsampler.downsampleHybrid(cloud, leaf);
        const auto t7 = std::chrono::steady_clock::now();
        updateStats(stats_hybrid, toMs(t7 - t6), out4 ? out4->size() : 0);

        const auto t8 = std::chrono::steady_clock::now();
        auto out5 = downsampler.downsampleFinalOptimized(cloud, leaf);
        const auto t9 = std::chrono::steady_clock::now();
        updateStats(stats_final, toMs(t9 - t8), out5 ? out5->size() : 0);

        toPclPointCloud(cloud, *pcl_in);
        const auto t10 = std::chrono::steady_clock::now();
        voxelgrid_downsample_pcl(pcl_in, leaf, pcl_out);
        const auto t11 = std::chrono::steady_clock::now();
        updateStats(stats_pcl, toMs(t11 - t10), pcl_out ? pcl_out->size() : 0);
    }

    data.stop();

    if (total_frames == 0) {
        std::cout << "No frames processed." << std::endl;
        return 0;
    }

    const double avg_in = static_cast<double>(total_in) / static_cast<double>(total_frames);
    const auto avgOut = [](const MethodStats& stats) {
        return stats.frames > 0 ? static_cast<double>(stats.total_out) / static_cast<double>(stats.frames) : 0.0;
    };
    const auto avgMs = [](const MethodStats& stats) {
        return stats.frames > 0 ? stats.sum_ms / static_cast<double>(stats.frames) : 0.0;
    };

    std::cout << "Frames: " << total_frames << "\n"
              << "Leaf size: " << leaf << "\n"
              << "Avg input points: " << avg_in << "\n"
              << "Avg output points (opt1): " << avgOut(stats_opt1) << "\n"
              << "Avg output points (opt2): " << avgOut(stats_opt2) << "\n"
              << "Avg output points (opt3): " << avgOut(stats_opt3) << "\n"
              << "Avg output points (hybrid): " << avgOut(stats_hybrid) << "\n"
              << "Avg output points (final): " << avgOut(stats_final) << "\n"
              << "Avg output points (pcl): " << avgOut(stats_pcl) << "\n"
              << "Avg time per frame (opt1): " << avgMs(stats_opt1) << " ms\n"
              << "Avg time per frame (opt2): " << avgMs(stats_opt2) << " ms\n"
              << "Avg time per frame (opt3): " << avgMs(stats_opt3) << " ms\n"
              << "Avg time per frame (hybrid): " << avgMs(stats_hybrid) << " ms\n"
              << "Avg time per frame (final): " << avgMs(stats_final) << " ms\n"
              << "Avg time per frame (pcl): " << avgMs(stats_pcl) << " ms\n"
              << "Min/Max time (opt1): " << stats_opt1.min_ms << " / " << stats_opt1.max_ms << " ms\n"
              << "Min/Max time (opt2): " << stats_opt2.min_ms << " / " << stats_opt2.max_ms << " ms\n"
              << "Min/Max time (opt3): " << stats_opt3.min_ms << " / " << stats_opt3.max_ms << " ms\n"
              << "Min/Max time (hybrid): " << stats_hybrid.min_ms << " / " << stats_hybrid.max_ms << " ms\n"
              << "Min/Max time (final): " << stats_final.min_ms << " / " << stats_final.max_ms << " ms\n"
              << "Min/Max time (pcl): " << stats_pcl.min_ms << " / " << stats_pcl.max_ms << " ms\n";

    return 0;
}
