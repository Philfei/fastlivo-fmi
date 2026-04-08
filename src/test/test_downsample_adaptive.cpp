#include "core/lio.h"

#include <cassert>
#include <cmath>
#include <iostream>
#include <string>

using namespace Feyman_lio;

namespace {

PointCloudPtr makeGridCloud(float spacing, int width, int height, float z_scale)
{
    PointCloudPtr cloud = std::make_shared<PointCloud>();
    cloud->reserve(static_cast<size_t>(width * height));

    for (int ix = 0; ix < width; ++ix)
    {
        for (int iy = 0; iy < height; ++iy)
        {
            Point p;
            p.x = spacing * static_cast<float>(ix);
            p.y = spacing * static_cast<float>(iy);
            p.z = z_scale * static_cast<float>((ix + iy) % 5);
            p.intensity = static_cast<float>((ix + iy) % 16);
            p.time_offset = 0.001f * static_cast<float>(ix + iy);
            cloud->push_back(p);
        }
    }

    return cloud;
}

bool expect(bool condition, const std::string& message)
{
    if (condition)
    {
        return true;
    }

    std::cerr << "test_downsample_adaptive failed: " << message << std::endl;
    return false;
}

} // namespace

int main()
{
    LioConfig config{};
    config.filter_size_surf = 0.25;
    Odom odom(config);

    PointCloudPtr state_cloud;
    PointCloudPtr merge_cloud;

    PointCloudPtr near_cloud = makeGridCloud(0.05f, 40, 40, 0.01f);
    PointCloudPtr far_cloud = makeGridCloud(0.6f, 18, 18, 0.2f);
    PointCloudPtr aliased_cloud = std::make_shared<PointCloud>();

    const double initial_voxel_size = odom.getAdaptiveVoxelSize();
    if (!expect(std::abs(initial_voxel_size - config.filter_size_surf) < 1e-9,
                "initial adaptive voxel size should equal filter_size_surf"))
    {
        return 1;
    }

    state_cloud = aliased_cloud;
    merge_cloud = aliased_cloud;
    odom.voxelgridDownsampleAdaptive(near_cloud, state_cloud, merge_cloud);
    if (!expect(state_cloud != nullptr, "aliased state cloud should remain allocated") ||
        !expect(merge_cloud != nullptr, "aliased merge cloud should remain allocated") ||
        !expect(!state_cloud->empty(), "aliased state cloud should not become empty") ||
        !expect(!merge_cloud->empty(), "aliased merge cloud should not become empty") ||
        !expect(state_cloud != merge_cloud, "adaptive downsample should break aliased output pointers"))
    {
        return 1;
    }

    odom.voxelgridDownsampleAdaptive(near_cloud, state_cloud, merge_cloud);
    if (!expect(state_cloud != nullptr, "state cloud should be allocated") ||
        !expect(merge_cloud != nullptr, "merge cloud should be allocated") ||
        !expect(!state_cloud->empty(), "state cloud should not be empty after near cloud downsample") ||
        !expect(!merge_cloud->empty(), "merge cloud should not be empty after near cloud downsample") ||
        !expect(odom.getStateUpdateFeats() == state_cloud,
                "state update feats should match adaptive state output") ||
        !expect(odom.getMapUpdateFeats() == merge_cloud,
                "map update feats should match adaptive map output") ||
        !expect(merge_cloud->size() > state_cloud->size(),
                "dense near cloud should produce a denser map update cloud than state update cloud") ||
        !expect(merge_cloud->size() >= state_cloud->size(),
                "merge cloud should be at least as dense as state cloud"))
    {
        return 1;
    }

    odom.voxelgridDownsampleAdaptive(far_cloud, state_cloud, merge_cloud);
    if (!expect(state_cloud != nullptr, "state cloud should remain allocated") ||
        !expect(merge_cloud != nullptr, "merge cloud should remain allocated") ||
        !expect(!state_cloud->empty(), "state cloud should not be empty after far cloud downsample") ||
        !expect(!merge_cloud->empty(), "merge cloud should not be empty after far cloud downsample") ||
        !expect(odom.getStateUpdateFeats() == state_cloud,
                "state update feats should keep tracking adaptive state output") ||
        !expect(odom.getMapUpdateFeats() == merge_cloud,
                "map update feats should keep tracking adaptive map output") ||
        !expect(merge_cloud->size() >= state_cloud->size(),
                "merge cloud should remain at least as dense as state cloud"))
    {
        return 1;
    }

    const double updated_voxel_size = odom.getAdaptiveVoxelSize();
    if (!expect(std::abs(updated_voxel_size - initial_voxel_size) > 1e-6,
                "adaptive voxel size should change after processing"))
    {
        return 1;
    }

    std::cout << "adaptive voxel size: " << updated_voxel_size << std::endl;
    std::cout << "state cloud size: " << state_cloud->size()
              << ", merge cloud size: " << merge_cloud->size() << std::endl;
    return 0;
}
