#ifndef VOXEL_KEY_H_
#define VOXEL_KEY_H_

#include "data_types.h"

#include <cstdint>
#include <unordered_map>
#include <cmath>

namespace Feyman_lio {

#define VOXELMAP_HASH_P 116101
#define VOXELMAP_MAX_N 10000000000

struct VOXEL_LOC
{
    int32_t x, y, z;
    VOXEL_LOC(int32_t vx = 0, int32_t vy = 0, int32_t vz = 0) : x(vx), y(vy), z(vz) {}
    bool operator==(const VOXEL_LOC &other) const { 
        return (x == other.x && y == other.y && z == other.z); 
    }
};

} // namespace Feyman_lio


namespace std {
// template<> struct hash<Feyman_lio::VOXEL_LOC> 
// {
//     size_t operator()(const Feyman_lio::VOXEL_LOC& k) const noexcept {
//         uint64_t x = uint32_t(k.x);
//         uint64_t y = uint32_t(k.y);
//         uint64_t z = uint32_t(k.z);

//         uint64_t h = x * 0x9e3779b185ebca87ULL;
//         h ^= y * 0xc2b2ae3d27d4eb4FULL;
//         h ^= z * 0x165667b19e3779f9ULL;
//         h ^= h >> 33;
//         h *= 0xff51afd7ed558ccdULL;
//         h ^= h >> 33;
//         return (size_t)h;
//     }
// };

template <> struct hash<Feyman_lio::VOXEL_LOC>
{
  size_t operator()(const Feyman_lio::VOXEL_LOC &s) const
  {
    using std::hash;
    using std::size_t;
    return ((((s.z) * VOXELMAP_HASH_P) % VOXELMAP_MAX_N + (s.y)) * VOXELMAP_HASH_P) % VOXELMAP_MAX_N + (s.x);
  }
};

} // namespace std

#endif