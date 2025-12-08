#include "core/common/lio_config.h"
#include "core/lio.h"

namespace Feyman_lio {

Odom::Odom(const LioConfig& /*config*/) {}

Odom::~Odom() = default;

void Odom::update(SyncLidarImuData& /*data*/) {}

void Odom::voxelgridDownsample(const PointCloudPtr& /*input_cloud*/, PointCloudPtr& /*trans_cloud*/, double /*filter_size*/) {}

void Odom::processImu() {}

void Odom::stateEstimationAndMapping() {}

void Odom::handleLIO() {}

void Odom::gravityAlignment() {}

void Odom::transformLidar(const M3D /*rot*/, const V3D /*t*/, const PointCloudPtr& /*input_cloud*/, PointCloudPtr& /*trans_cloud*/) {}

} // namespace Feyman_lio
