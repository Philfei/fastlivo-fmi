#ifndef READ_CONFIG_H_
#define READ_CONFIG_H_

#include <string>

#include "core/common/lio_config.h"

namespace Feyman_lio {

// Read YAML configuration from file path into LioConfig.
// Returns true on success, false otherwise.
bool ReadConfig(const std::string& config_path, LioConfig& config);

void LogConfig(const LioConfig& config);

}  // namespace Feyman_lio

#endif  // READ_CONFIG_H_
