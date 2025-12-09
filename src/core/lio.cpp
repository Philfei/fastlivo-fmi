#include "core/common/lio_config.h"
#include "core/lio.h"

#include <unordered_map>

namespace Feyman_lio {

Odom::Odom(const LioConfig& /*config*/) {}

Odom::~Odom() = default;

void Odom::update(SyncLidarImuData& /*data*/) {}

void Odom::voxelgridDownsample(const PointCloudPtr& input_cloud, PointCloudPtr& trans_cloud, double filter_size) 
{
    if (filter_size < 0.001 || !input_cloud) return;
    if (!trans_cloud) {
        trans_cloud.reset(new PointCloud());
    }

    std::unordered_map<VOXEL_LOC, Point> feat_map;
    float loc_xyz[3];
    for(const Point &p_c : *input_cloud)
    {
        for(int j=0; j<3; j++)
        {
            loc_xyz[j] = p_c.pos[j] / filter_size;
            if(loc_xyz[j] < 0)
            loc_xyz[j] -= 1.0;
        }

        VOXEL_LOC position((int64_t)loc_xyz[0], (int64_t)loc_xyz[1], (int64_t)loc_xyz[2]);
        auto iter = feat_map.find(position);
        if(iter == feat_map.end())
        {
            Point pp = p_c;
            pp.time_offset = 1;
            feat_map[position] = pp;
        }
        else
        {
            Point &pp = iter->second;
            pp.pos[0] = (pp.pos[0] * pp.time_offset + p_c.pos[0]) / (pp.time_offset + 1);
            pp.pos[1] = (pp.pos[1] * pp.time_offset + p_c.pos[1]) / (pp.time_offset + 1);
            pp.pos[2] = (pp.pos[2] * pp.time_offset + p_c.pos[2]) / (pp.time_offset + 1);
            pp.time_offset += 1;
        }
    }

    trans_cloud->clear();
    trans_cloud->reserve(feat_map.size());
    for(auto iter=feat_map.begin(); iter!=feat_map.end(); ++iter)
        trans_cloud->push_back(iter->second);
}

void Odom::processImu() {}

void Odom::stateEstimationAndMapping() {}

void Odom::handleLIO() {}

void Odom::gravityAlignment() {}

void Odom::transformLidar(const M3D /*rot*/, const V3D /*t*/, const PointCloudPtr& /*input_cloud*/, PointCloudPtr& /*trans_cloud*/) {}

} // namespace Feyman_lio
