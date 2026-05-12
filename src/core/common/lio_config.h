#ifndef LIO_CONFIG_H_
#define LIO_CONFIG_H_

#include <vector>
#include <string>

namespace Feyman_lio {

struct LioConfig {
    // zmq endpoint setting
    std::string zmq_lidar_endpoint;
    std::string zmq_imu_endpoint;
    std::string zmq_gnss_endpoint;
    std::string zmq_image_endpoint;
    // zmq topic setting
    std::string zmq_lidar_topic;
    std::string zmq_imu_topic;
    std::string zmq_gnss_topic;
    std::string zmq_image_topic;
    // fps setting, for log only
    double zmq_lidar_fps;
    double zmq_imu_fps;
    double zmq_gnss_fps;
    double zmq_image_fps;

    // init info setting
    bool init_from_prior;
    std::vector<double> init_pos;
    std::vector<double> init_quat;
    std::vector<double> init_ba;
    std::vector<double> init_bg;

    // extrin calib setting
    std::vector<double> extrinT;
    std::vector<double> extrinR;

    // preprocess setting
    int point_filter_num;
    double filter_size_surf;
    int downsample_point_min = 2000;
    int downsample_point_max = 6000;
    int scan_line;
    double blind;

    // imu setting
    int imu_init_frame;
    double acc_cov;
    double gyr_cov;
    double b_acc_cov;
    double b_gyr_cov;

    // lio setting
    int max_iterations;
    double dept_err;
    double beam_err;
    double min_eigen_value;
    double voxel_size;
    int max_layer;
    int max_points_num;
    std::vector<int> layer_init_num;
    double sigma_num;

    // localmap setting
    bool map_sliding_en;
    double half_map_size;
    double sliding_thresh;

    // save setting
    std::string traj_save_path;
    std::string log_save_path;
    bool save_pcd_en;
    std::string pcd_path;
    bool pcd_save_all_frame;
    bool save_state_en;
    std::string save_state_path;
    bool save_condation_num_en;
    std::string save_condation_num_path;
};


struct VoxelMapConfig {
    double max_voxel_size_;
    int max_layer_;
    int max_iterations_;
    std::vector<int> layer_init_num_;
    int max_points_num_;
    double planner_threshold_;
    double beam_err_;
    double dept_err_;
    double sigma_num_;

    // config of local map sliding
    double sliding_thresh;
    bool map_sliding_en;
    int half_map_size;
};

}



#endif
