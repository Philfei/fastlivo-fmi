#ifndef PCD_TOOL_H_
#define PCD_TOOL_H_

#include <limits>
#include <string>

#include "core/common/data_types.h"

namespace Feyman_lio {

class PcdTool {
public:
    static bool WritePointCloudToPcd(const std::string& file_path,
                                     const PointCloud& cloud, 
                                     bool binary = true,
                                     bool async = true);

    static bool WritePointCloudToPcd(const std::string& file_path,
                                     const PointCloudPtr& cloud,
                                     bool binary = true,
                                     bool async = true);

    static bool ReadPointCloudFromPcd(const std::string& file_path,
                                      PointCloud& cloud,
                                      bool allow_missing_intensity = false,
                                      bool allow_missing_time_offset = true);

    static bool ReadPointCloudFromPcd(const std::string& file_path,
                                      PointCloudPtr& cloud,
                                      bool allow_missing_intensity = false,
                                      bool allow_missing_time_offset = true);
};

}  // namespace Feyman_lio

#endif  // PCD_TOOL_H_
