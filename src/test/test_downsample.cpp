#include "core/lio.h"
#include "core/common/data_types.h"
#include "tools/logger.h"

#include <chrono>
#include <fstream>
#include <iostream>
#include <random>
#include <vector>

using namespace Feyman_lio;

namespace {

// 原始的串行降采样实现（作为基准）
void voxelgridDownsampleBaseline(const PointCloudPtr& input_cloud, PointCloudPtr& trans_cloud, double filter_size)
{
    if (filter_size < 0.001 || !input_cloud) { return; }
    if (!trans_cloud) { trans_cloud = std::make_shared<PointCloud>(); }

    std::unordered_map<VOXEL_LOC, Point> feat_map;
    float loc_xyz[3];
    for (const Point& p_c : *input_cloud)
    {
        for (int j = 0; j < 3; j++)
        {
            loc_xyz[j] = p_c.pos[j] / static_cast<float>(filter_size);
            if (loc_xyz[j] < 0) { loc_xyz[j] -= 1.0f; }
        }

        VOXEL_LOC position(static_cast<int64_t>(loc_xyz[0]), static_cast<int64_t>(loc_xyz[1]), static_cast<int64_t>(loc_xyz[2]));
        auto iter = feat_map.find(position);
        if (iter == feat_map.end())
        {
            Point pp = p_c;
            pp.time_offset = 1;
            feat_map[position] = pp;
        }
        else
        {
            Point& pp = iter->second;
            pp.pos[0] = (pp.pos[0] * pp.time_offset + p_c.pos[0]) / (pp.time_offset + 1);
            pp.pos[1] = (pp.pos[1] * pp.time_offset + p_c.pos[1]) / (pp.time_offset + 1);
            pp.pos[2] = (pp.pos[2] * pp.time_offset + p_c.pos[2]) / (pp.time_offset + 1);
            pp.time_offset += 1;
        }
    }

    trans_cloud->clear();
    trans_cloud->reserve(feat_map.size());
    for (auto iter = feat_map.begin(); iter != feat_map.end(); ++iter) { trans_cloud->push_back(iter->second); }
}

// 生成测试点云
PointCloudPtr generateTestPointCloud(size_t num_points, float range = 100.0f)
{
    auto cloud = std::make_shared<PointCloud>();
    cloud->reserve(num_points);
    
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<float> dis(-range, range);
    std::uniform_real_distribution<float> intensity_dis(0.0f, 255.0f);
    
    for (size_t i = 0; i < num_points; ++i)
    {
        Point p;
        p.pos[0] = dis(gen);
        p.pos[1] = dis(gen);
        p.pos[2] = dis(gen);
        p.intensity = intensity_dis(gen);
        p.time_offset = 0.0f;
        cloud->push_back(p);
    }
    
    return cloud;
}

// 从文件加载点云
bool loadPointCloudFromFile(const std::string& path, PointCloudPtr& cloud)
{
    std::ifstream ifs(path);
    if (!ifs.is_open())
    {
        std::cerr << "Failed to open point cloud file: " << path << std::endl;
        return false;
    }
    
    cloud = std::make_shared<PointCloud>();
    std::string line;
    while (std::getline(ifs, line))
    {
        if (line.empty() || line[0] == '#') { continue; }
        std::istringstream iss(line);
        Point p;
        if (!(iss >> p.pos[0] >> p.pos[1] >> p.pos[2] >> p.intensity)) { continue; }
        // 尝试读取time_offset，如果存在
        if (!(iss >> p.time_offset))
        {
            p.time_offset = 0.0f;
        }
        cloud->push_back(p);
    }
    
    return !cloud->empty();
}

// 保存点云到文件
bool savePointCloudToFile(const std::string& path, const PointCloudPtr& cloud)
{
    std::ofstream ofs(path);
    if (!ofs.is_open())
    {
        std::cerr << "Failed to open output file: " << path << std::endl;
        return false;
    }
    
    ofs << "# x y z intensity time_offset\n";
    for (const auto& p : *cloud)
    {
        ofs << p.pos[0] << " " << p.pos[1] << " " << p.pos[2] << " " 
            << p.intensity << " " << p.time_offset << "\n";
    }
    
    return true;
}

// 计算点云之间的差异
struct CloudDiffStats
{
    double max_distance = 0.0;
    double mean_distance = 0.0;
    double rmse = 0.0;
    size_t point_count = 0;
    double voxel_match_rate = 0.0;  // 体素匹配率
};

CloudDiffStats comparePointClouds(const PointCloudPtr& cloud1, const PointCloudPtr& cloud2, double filter_size)
{
    CloudDiffStats stats;
    if (!cloud1 || !cloud2 || cloud1->empty() || cloud2->empty())
    {
        return stats;
    }
    
    // 构建体素映射来比较
    std::unordered_map<VOXEL_LOC, Point> voxel_map1;
    std::unordered_map<VOXEL_LOC, Point> voxel_map2;
    
    float loc_xyz[3];
    for (const Point& p : *cloud1)
    {
        for (int j = 0; j < 3; j++)
        {
            loc_xyz[j] = p.pos[j] / static_cast<float>(filter_size);
            if (loc_xyz[j] < 0) { loc_xyz[j] -= 1.0f; }
        }
        VOXEL_LOC position(static_cast<int64_t>(loc_xyz[0]), static_cast<int64_t>(loc_xyz[1]), static_cast<int64_t>(loc_xyz[2]));
        voxel_map1[position] = p;
    }
    
    for (const Point& p : *cloud2)
    {
        for (int j = 0; j < 3; j++)
        {
            loc_xyz[j] = p.pos[j] / static_cast<float>(filter_size);
            if (loc_xyz[j] < 0) { loc_xyz[j] -= 1.0f; }
        }
        VOXEL_LOC position(static_cast<int64_t>(loc_xyz[0]), static_cast<int64_t>(loc_xyz[1]), static_cast<int64_t>(loc_xyz[2]));
        voxel_map2[position] = p;
    }
    
    // 计算体素匹配率
    size_t matching_voxels = 0;
    for (const auto& kv : voxel_map1)
    {
        if (voxel_map2.find(kv.first) != voxel_map2.end())
        {
            matching_voxels++;
        }
    }
    
    stats.voxel_match_rate = static_cast<double>(matching_voxels) / std::max(voxel_map1.size(), voxel_map2.size());
    stats.point_count = std::max(cloud1->size(), cloud2->size());
    
    return stats;
}

// 性能测试函数
struct PerformanceResult
{
    double baseline_time_ms = 0.0;
    double optimized_time_ms = 0.0;
    double speedup = 0.0;
    size_t input_points = 0;
    size_t output_points = 0;
    CloudDiffStats diff_stats;
};

PerformanceResult benchmarkDownsample(const PointCloudPtr& input_cloud, double filter_size, Odom& odom)
{
    PerformanceResult result;
    result.input_points = input_cloud->size();
    
    // 测试基准版本
    PointCloudPtr output_baseline;
    auto start = std::chrono::high_resolution_clock::now();
    voxelgridDownsampleBaseline(input_cloud, output_baseline, filter_size);
    auto end = std::chrono::high_resolution_clock::now();
    result.baseline_time_ms = std::chrono::duration<double, std::milli>(end - start).count();
    
    // 测试优化版本
    PointCloudPtr output_optimized;
    start = std::chrono::high_resolution_clock::now();
    odom.voxelgridDownsample(input_cloud, output_optimized, filter_size);
    end = std::chrono::high_resolution_clock::now();
    result.optimized_time_ms = std::chrono::duration<double, std::milli>(end - start).count();
    
    result.speedup = result.baseline_time_ms / result.optimized_time_ms;
    result.output_points = output_optimized->size();
    
    // 比较结果差异
    result.diff_stats = comparePointClouds(output_baseline, output_optimized, filter_size);
    
    return result;
}

} // namespace

int main(int argc, char* argv[])
{
    fmtlog::setLogLevel(fmtlog::LogLevel::OFF);
    
    std::cout << "=== 降采样性能测试 ===\n";
    
    // 创建Odom实例（需要配置）
    LioConfig config;
    config.filter_size_surf = 0.1;
    Odom odom(config);
    
    // 测试不同规模的点云
    std::vector<size_t> test_sizes = {1000, 5000, 10000, 50000, 100000, 200000};
    std::vector<double> test_voxel_sizes = {0.05, 0.1, 0.2, 0.5};
    
    std::cout << "\n--- 生成点云测试 ---\n";
    for (size_t num_points : test_sizes)
    {
        std::cout << "\n测试点云大小: " << num_points << "\n";
        auto test_cloud = generateTestPointCloud(num_points);
        
        for (double voxel_size : test_voxel_sizes)
        {
            std::cout << "  体素大小: " << voxel_size << " -> ";
            auto result = benchmarkDownsample(test_cloud, voxel_size, odom);
            
            std::cout << "输入: " << result.input_points 
                      << ", 输出: " << result.output_points
                      << ", 基准: " << result.baseline_time_ms << "ms"
                      << ", 优化: " << result.optimized_time_ms << "ms"
                      << ", 加速比: " << result.speedup << "x"
                      << ", 体素匹配率: " << result.diff_stats.voxel_match_rate * 100 << "%\n";
        }
    }
    
    // 如果提供了真实点云文件，也进行测试
    if (argc > 1)
    {
        std::string input_file = argv[1];
        std::cout << "\n--- 真实点云测试 ---\n";
        std::cout << "加载点云文件: " << input_file << "\n";
        
        PointCloudPtr real_cloud;
        if (loadPointCloudFromFile(input_file, real_cloud))
        {
            std::cout << "成功加载 " << real_cloud->size() << " 个点\n";
            
            for (double voxel_size : test_voxel_sizes)
            {
                std::cout << "体素大小: " << voxel_size << " -> ";
                auto result = benchmarkDownsample(real_cloud, voxel_size, odom);
                
                std::cout << "输入: " << result.input_points 
                          << ", 输出: " << result.output_points
                          << ", 基准: " << result.baseline_time_ms << "ms"
                          << ", 优化: " << result.optimized_time_ms << "ms"
                          << ", 加速比: " << result.speedup << "x"
                          << ", 体素匹配率: " << result.diff_stats.voxel_match_rate * 100 << "%\n";
                
                // 保存结果点云用于可视化对比
                PointCloudPtr output_optimized;
                odom.voxelgridDownsample(real_cloud, output_optimized, voxel_size);
                
                std::string output_file = "downsample_result_voxel" + std::to_string(int(voxel_size*100)) + ".txt";
                if (savePointCloudToFile(output_file, output_optimized))
                {
                    std::cout << "  结果已保存到: " << output_file << "\n";
                }
            }
        }
        else
        {
            std::cerr << "无法加载点云文件: " << input_file << "\n";
        }
    }
    
    // 多线程扩展性测试
#ifdef _OPENMP
    std::cout << "\n--- OpenMP 扩展性测试 ---\n";
    auto large_cloud = generateTestPointCloud(100000);
    int max_threads = omp_get_max_threads();
    
    for (int num_threads = 1; num_threads <= max_threads; num_threads *= 2)
    {
        omp_set_num_threads(num_threads);
        auto start = std::chrono::high_resolution_clock::now();
        
        PointCloudPtr output;
        odom.voxelgridDownsample(large_cloud, output, 0.1);
        
        auto end = std::chrono::high_resolution_clock::now();
        double time_ms = std::chrono::duration<double, std::milli>(end - start).count();
        
        std::cout << "线程数: " << num_threads << ", 时间: " << time_ms << "ms\n";
    }
#endif
    
    std::cout << "\n=== 测试完成 ===\n";
    return 0;
}