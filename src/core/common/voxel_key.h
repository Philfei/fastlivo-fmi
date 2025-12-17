#ifndef VOXEL_KEY_H_
#define VOXEL_KEY_H_

#include "data_types.h"

#include <cstdint>
#include <unordered_map>
#include <cmath>

namespace Feyman_lio {


struct VOXEL_LOC
{
    int32_t x, y, z;
    VOXEL_LOC(int32_t vx = 0, int32_t vy = 0, int32_t vz = 0) : x(vx), y(vy), z(vz) {}
    bool operator==(const VOXEL_LOC& o) const noexcept {
        return x == o.x && y == o.y && z == o.z;
    }
};



inline int32_t voxel_index(float v, double inv_filter_size) noexcept {
    return static_cast<int32_t>(std::floor(v * inv_filter_size));
}

inline VOXEL_LOC make_voxel_loc(const Point& p, double inv) noexcept {
    return {static_cast<int32_t>(std::floor(p.x * inv)),
             static_cast<int32_t>(std::floor(p.y * inv)),
             static_cast<int32_t>(std::floor(p.z * inv))};
}

} // namespace Feyman_lio


namespace std
{
template<> struct hash<Feyman_lio::VOXEL_LOC> 
{
    size_t operator()(const Feyman_lio::VOXEL_LOC& k) const noexcept {
        auto mix = [](uint64_t v) noexcept {
            v += 0x9e3779b97f4a7c15ULL;
            v = (v ^ (v >> 30)) * 0xbf58476d1ce4e5b9ULL;
            v = (v ^ (v >> 27)) * 0x94d049bb133111ebULL;
            return v ^ (v >> 31);
        };
        // 将 int32 解释为 uint32，负数也可稳定映射
        uint64_t a = static_cast<uint32_t>(k.x);
        uint64_t b = static_cast<uint32_t>(k.y);
        uint64_t c = static_cast<uint32_t>(k.z);
        uint64_t h = mix(a) ^ (mix(b) << 1) ^ (mix(c) << 2);
        return static_cast<size_t>(h);
    }
};
} // namespace std

#endif