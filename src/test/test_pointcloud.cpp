#include "core/common/eigen_types.h"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <vector>
#include <chrono>
#include <random>

using namespace Feyman_lio;

#define FEYMAN_LIO_MAKE_ALIGNED_OPERATOR_NEW \
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW \
    using _custom_allocator_type_trait = void;

struct PointTypeA
{
    float pos[3] = {0.f, 0.f, 0.f};
    float intensity = 0.f;
    float time_offset = 0.f;
};
typedef std::vector<PointTypeA> PointCloudA;

struct EIGEN_ALIGN16 PointTypeB {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    float x = 0.f, y = 0.f, z = 0.f, intensity = 0.f;
    float time_offset = 0.f;
    uint16_t ring = 0;
    uint16_t pad = 0;
};
typedef std::vector<PointTypeB, Eigen::aligned_allocator<PointTypeB>> PointCloudB;

typedef pcl::PointXYZINormal PointTypeC;
typedef pcl::PointCloud<PointTypeC> PointCloudC;

struct EIGEN_ALIGN16 PointTypeD
{
    PCL_ADD_POINT4D // This adds the members x,y,z which can also be accessed using the point (which is float[4])
    PCL_ADD_NORMAL4D // This adds the member normal[3] which can also be accessed using the point (which is float[4])
    union
    {
        struct
        {
            float intensity;
            float curvature;
        };
        float data_c[4];
    };
    PCL_MAKE_ALIGNED_OPERATOR_NEW
};
typedef std::vector<PointTypeD, Eigen::aligned_allocator<PointTypeD>> PointCloudD;

struct EIGEN_ALIGN16 PointTypeE
{
    union EIGEN_ALIGN16
    {
        float data[4];
        struct 
        {
            float x, y, z;
        };
    };
    union
    {
        struct
        {
            float intensity;
            float curvature;
        };
        float data_c[4];
    };
    PCL_MAKE_ALIGNED_OPERATOR_NEW
};
typedef std::vector<PointTypeE, Eigen::aligned_allocator<PointTypeE>> PointCloudE;

// Volatile sink to keep read loops from being optimized away.
volatile double g_read_sink = 0.0;

constexpr float kIntensity = 0.8f;
constexpr float kAuxValue = 0.004f;

template <typename PointT>
struct PointOps
{
    static void set(PointT& pt, const V3D& p)
    {
        pt.x = static_cast<float>(p.x());
        pt.y = static_cast<float>(p.y());
        pt.z = static_cast<float>(p.z());
        pt.intensity = kIntensity;
        pt.curvature = kAuxValue;
    }

    static void get(const PointT& pt, V3D& out)
    {
        out << pt.x, pt.y, pt.z;
    }
};

template <>
struct PointOps<PointTypeA>
{
    static void set(PointTypeA& pt, const V3D& p)
    {
        pt.pos[0] = static_cast<float>(p.x());
        pt.pos[1] = static_cast<float>(p.y());
        pt.pos[2] = static_cast<float>(p.z());
        pt.intensity = kIntensity;
        pt.time_offset = kAuxValue;
    }

    static void get(const PointTypeA& pt, V3D& out)
    {
        out << pt.pos[0], pt.pos[1], pt.pos[2];
    }
};

template <>
struct PointOps<PointTypeB>
{
    static void set(PointTypeB& pt, const V3D& p)
    {
        pt.x = static_cast<float>(p.x());
        pt.y = static_cast<float>(p.y());
        pt.z = static_cast<float>(p.z());
        pt.intensity = kIntensity;
        pt.time_offset = kAuxValue;
    }

    static void get(const PointTypeB& pt, V3D& out)
    {
        out << pt.x, pt.y, pt.z;
    }
};

template <typename PointT, typename PointCloudT>
void pointcloud_test(const std::vector<V3D>& init_points, const char* cloud_name) 
{
    PointCloudT cloud;
    const size_t num_points = init_points.size();

    auto t_start = std::chrono::steady_clock::now();
    cloud.reserve(num_points);
    for (size_t i = 0; i < num_points; ++i)
    {
        PointT pt;
        PointOps<PointT>::set(pt, init_points[i]);
        cloud.push_back(pt);
    }
    auto t_end = std::chrono::steady_clock::now();
    double t_write = std::chrono::duration_cast<std::chrono::microseconds>(t_end - t_start).count();

    // PointCloud Read test
    V3D pt;

    t_start = std::chrono::steady_clock::now();
    for (size_t i = 0; i < num_points; ++i)
    {
        PointOps<PointT>::get(cloud[i], pt);
        g_read_sink += pt.x() + pt.y() + pt.z();
    }
    t_end = std::chrono::steady_clock::now();
    double t_read = std::chrono::duration_cast<std::chrono::microseconds>(t_end - t_start).count();

    std::cout << "PointCloud type " << cloud_name << ": write " << t_write << " us, read " << t_read << " us" << std::endl;
}


int main()
{
    printf("size of PointTypeA: %d\n", sizeof(PointTypeA));
    printf("size of PointTypeB: %d\n", sizeof(PointTypeB));
    printf("size of PointTypeC: %d\n", sizeof(PointTypeC));
    printf("size of PointTypeD: %d\n", sizeof(PointTypeD));
    printf("size of PointTypeE: %d\n", sizeof(PointTypeE));

    const size_t num_points = 5000000;

    std::mt19937 rng(std::chrono::steady_clock::now().time_since_epoch().count());
    std::uniform_real_distribution<float> dist(-100.f, 100.f);
    std::vector<V3D> init_points;
    init_points.reserve(num_points);
    for (size_t i = 0; i < num_points; ++i)
    {
        init_points.emplace_back(dist(rng), dist(rng), dist(rng));
    }

    printf("PointCloud test with %d points:\n", num_points);
    pointcloud_test<PointTypeA, PointCloudA>(init_points, "A");
    pointcloud_test<PointTypeB, PointCloudB>(init_points, "B");
    pointcloud_test<PointTypeC, PointCloudC>(init_points, "C");
    pointcloud_test<PointTypeD, PointCloudD>(init_points, "D");
    pointcloud_test<PointTypeE, PointCloudE>(init_points, "E");

    return 0;
}
