#ifndef LIDAR_VIEWER_VOXELMAP_H
#define LIDAR_VIEWER_VOXELMAP_H

#include "lidar_viewer/geometry/types/PointCloudWithNormals.h"
#include "lidar_viewer/geometry/types/Transform3D.h"
#include "lidar_viewer/linalg/Point.h"
#include "lidar_viewer/linalg/Vector.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <unordered_map>

namespace lidar_viewer::geometry::types
{

/// Settings of a VoxelMap.
struct VoxelMapParams
{
    /// edge of a voxel, metres; about two or three times the noise of the sensor
    double voxelSize{0.02};
    /// a voxel counts at most this many observations, after that a new point moves its mean by `1 / maxCount` of the difference
    std::uint32_t maxCount{50};
    /// a voxel seen fewer times than this is not reliable (a single noisy pixel does not make a surface)
    std::uint32_t minCount{3};
    /// a voxel is reliable only when its normals agree: the length of the mean of the unit normals is at least this
    double minNormalConsistency{0.85};
    /// A voxel is the shadow of a neighbour (and is left out) when the voxel next to it along its normal, with a similar normal,
    /// holds at least this many times more points: noise puts points of a surface into the next layer. 0: off.
    double shadowRatio{3.0};
};

/// What the nearest neighbour search of a VoxelMap finds: the surface in the voxel.
struct VoxelNeighbour
{
    linalg::Point3D<float> point;     ///< the mean position of the points seen in the voxel
    linalg::Point3D<float> normal;    ///< the unit normal of the surface there, as a direction
    float distance;                   ///< distance from the query to `point`
    std::uint32_t count;              ///< how many points the voxel was made of (at most VoxelMapParams::maxCount)
};

/// A map of surfaces: space is cut into voxels and every voxel which has been hit holds the mean of the points seen in it
/// and the mean of their normals, kept in a hash table. It is meant for registering scans against everything seen so far;
/// its size does not grow with the number of scans, and the means average out the noise. Only points with a normal are
/// inserted. A surface on the boundary of two layers is split between them and the means are pulled apart (by up to about
/// 0.8 of the noise), which is why the voxel size should not be far below the noise of the sensor.
class VoxelMap
{
public:
    /// the content of one voxel
    struct Voxel
    {
        std::uint32_t count{0};
        linalg::Point3D<double> mean{};          ///< mean position
        linalg::Vector3D<double> meanNormal{};   ///< mean of the unit normals, shorter than 1 when they differ
    };

    explicit VoxelMap(const VoxelMapParams params = {})
        : parameters{params}
    {}

    /// Adds a point with the unit normal of its surface; a point which is not finite, too far from the origin or has no normal is not added.
    /// @param point position in the frame of the map, metres
    /// @param normal unit normal, pointing to the side where the sensor was
    /// @return whether the point was added
    bool insert(const linalg::Point3D<double>& point, const linalg::Vector3D<double>& normal)
    {
        constexpr double minNormalLength = 0.5;
        const double normalLength = linalg::norm(normal);
        const auto key = keyOf(point);
        if (!key || !std::isfinite(normalLength) || normalLength < minNormalLength)
        {
            return false;
        }
        const linalg::Vector3D<double> unit = normal / normalLength;

        auto& voxel = voxels[*key];
        if (voxel.count == 0)
        {
            voxel.count = 1;
            voxel.mean = point;
            voxel.meanNormal = unit;
            return true;
        }
        voxel.count = std::min(voxel.count + 1, std::max<std::uint32_t>(parameters.maxCount, 1u));
        const double weight = 1.0 / static_cast<double>(voxel.count);
        for (size_t axis = 0; axis < 3; ++axis)
        {
            voxel.mean[axis] += (point[axis] - voxel.mean[axis]) * weight;
            voxel.meanNormal[axis] += (unit[axis] - voxel.meanNormal[axis]) * weight;
        }
        return true;
    }

    /// Adds a whole scan: the points are moved by `pose` (the pose of the sensor in the map) and the normals turned by its rotation.
    /// @param scan the points in the frame of the sensor and their normals (same size, zero where there is none)
    /// @param pose the pose of the sensor in the frame of the map
    /// @return how many points were added
    size_t insert(const PointCloudWithNormals& scan, const Transform3D<double>& pose)
    {
        size_t added = 0;
        const size_t count = std::min(scan.points.size(), scan.normals.size());
        for (size_t i = 0; i < count; ++i)
        {
            const auto& n = scan.normals[i];
            const auto moved = pose(linalg::Point3D<double>{scan.points[i]});
            const auto turned = pose.rotate(linalg::Vector3D<double>{std::array<double, 3>{n[0], n[1], n[2]}});
            added += insert(moved, turned) ? 1u : 0u;
        }
        return added;
    }

    /// The voxel which contains the position, or nothing when it has not been hit (it may be unreliable, see isReliable()).
    [[nodiscard]] const Voxel* find(const linalg::Point3D<double>& position) const
    {
        const auto key = keyOf(position);
        if (!key)
        {
            return nullptr;
        }
        const auto it = voxels.find(*key);
        return it == voxels.end() ? nullptr : &it->second;
    }

    /// Whether the voxel holds a surface: seen enough times, its normals agree, and it is not the shadow of a neighbour.
    [[nodiscard]] bool isReliable(const Voxel& voxel) const
    {
        return voxel.count >= parameters.minCount
               && linalg::norm(voxel.meanNormal) >= parameters.minNormalConsistency
               && !isShadow(voxel);
    }

    /// The reliable voxel whose mean is nearest to the query, within the maximum distance. The search goes outwards one shell
    /// of voxels at a time, so a query with nothing near it costs all the voxels within `maxDistance`: keep that small.
    /// @param query position in the frame of the map
    /// @param maxDistance voxels whose mean is farther than this are not considered
    /// @return the surface found, or nothing
    [[nodiscard]] std::optional<VoxelNeighbour> nearest(const linalg::Point3D<float>& query, const float maxDistance) const
    {
        const linalg::Point3D<double> position{query};
        const auto centre = keyOf(position);
        if (!centre || voxels.empty() || !(maxDistance >= 0.f))
        {
            return std::nullopt;
        }
        // every voxel k shells away is at least (k - 1) voxel edges from the query, which lies inside the central one
        const int lastShell = static_cast<int>(std::floor(static_cast<double>(maxDistance) / parameters.voxelSize)) + 1;

        const Voxel* best = nullptr;
        double bestSquared = static_cast<double>(maxDistance) * static_cast<double>(maxDistance);
        for (int shell = 0; shell <= lastShell; ++shell)
        {
            for (int dx = -shell; dx <= shell; ++dx)
            {
                for (int dy = -shell; dy <= shell; ++dy)
                {
                    for (int dz = -shell; dz <= shell; ++dz)
                    {
                        if (std::max({std::abs(dx), std::abs(dy), std::abs(dz)}) != shell)
                        {
                            continue;   // inside the shell, visited before
                        }
                        const auto it = voxels.find(Key{centre->x + dx, centre->y + dy, centre->z + dz});
                        if (it == voxels.end())
                        {
                            continue;
                        }
                        const double ex = it->second.mean[0] - position[0];
                        const double ey = it->second.mean[1] - position[1];
                        const double ez = it->second.mean[2] - position[2];
                        const double squared = ex * ex + ey * ey + ez * ez;
                        // the cheap test first: whether the voxel is reliable costs more lookups, and is
                        // needed only for a voxel which would be the nearest so far
                        if (squared <= bestSquared && isReliable(it->second))
                        {
                            bestSquared = squared;
                            best = &it->second;
                        }
                    }
                }
            }
            if (best != nullptr && std::sqrt(bestSquared) <= static_cast<double>(shell) * parameters.voxelSize)
            {
                break;   // the shells farther out are all farther than this
            }
        }
        if (best == nullptr)
        {
            return std::nullopt;
        }
        const double length = linalg::norm(best->meanNormal);
        const auto unit = best->meanNormal / length;
        return VoxelNeighbour{linalg::Point3D<float>{best->mean},
                              linalg::Point3D<float>{linalg::toPoint<float>(unit)},
                              static_cast<float>(std::sqrt(bestSquared)), best->count};
    }

    /// The reliable voxels as a point cloud: the mean position of each and its unit normal.
    [[nodiscard]] PointCloudWithNormals toPointCloud() const
    {
        PointCloudWithNormals cloud;
        cloud.points.reserve(voxels.size());
        cloud.normals.reserve(voxels.size());
        for (const auto& entry : voxels)
        {
            const auto& voxel = entry.second;
            if (!isReliable(voxel))
            {
                continue;
            }
            const auto unit = voxel.meanNormal / linalg::norm(voxel.meanNormal);
            cloud.points.push_back(linalg::Point3D<float>{voxel.mean});
            cloud.normals.push_back(linalg::Point3D<float>{linalg::toPoint<float>(unit)});
        }
        return cloud;
    }

    /// number of voxels which hold anything, reliable or not
    [[nodiscard]] size_t size() const noexcept
    {
        return voxels.size();
    }

    [[nodiscard]] bool empty() const noexcept
    {
        return voxels.empty();
    }

    /// removes everything
    void clear()
    {
        voxels.clear();
    }

    [[nodiscard]] const VoxelMapParams& params() const noexcept
    {
        return parameters;
    }

private:
    struct Key
    {
        std::int32_t x;
        std::int32_t y;
        std::int32_t z;

        bool operator == (const Key&) const = default;
    };

    struct KeyHash
    {
        size_t operator () (const Key& key) const noexcept
        {
            // the three coordinates mixed into one number, the way hashes are combined
            std::uint64_t h = static_cast<std::uint32_t>(key.x) * 0x9E3779B97F4A7C15ull;
            h ^= (static_cast<std::uint32_t>(key.y) + 0x9E3779B97F4A7C15ull + (h << 6) + (h >> 2));
            h ^= (static_cast<std::uint32_t>(key.z) + 0x9E3779B97F4A7C15ull + (h << 6) + (h >> 2));
            return static_cast<size_t>(h);
        }
    };

    /// whether a voxel next to this one along its normal holds far more points, with a similar normal
    [[nodiscard]] bool isShadow(const Voxel& voxel) const
    {
        if (parameters.shadowRatio <= 0.0)
        {
            return false;
        }
        const double length = linalg::norm(voxel.meanNormal);
        if (length <= 0.0)
        {
            return false;
        }
        const linalg::Vector3D<double> normal = voxel.meanNormal / length;
        for (const double side : {1.0, -1.0})
        {
            const linalg::Point3D<double> beside{std::array<double, 3>{
                    voxel.mean[0] + side * normal[0] * parameters.voxelSize,
                    voxel.mean[1] + side * normal[1] * parameters.voxelSize,
                    voxel.mean[2] + side * normal[2] * parameters.voxelSize}};
            const auto* other = find(beside);
            if (other == nullptr || other == &voxel)
            {
                continue;
            }
            const double otherLength = linalg::norm(other->meanNormal);
            if (otherLength > 0.0
                && linalg::dot(normal, other->meanNormal / otherLength) > 0.8
                && static_cast<double>(other->count) >= parameters.shadowRatio * static_cast<double>(voxel.count))
            {
                return true;
            }
        }
        return false;
    }

    /// the voxel which contains the position; nothing when it is not finite or too far for the index
    [[nodiscard]] std::optional<Key> keyOf(const linalg::Point3D<double>& position) const
    {
        constexpr double limit = 1.0e9;   // the index must fit in 32 bits, with room for the search around it
        Key key{};
        const std::array<std::int32_t*, 3> parts{&key.x, &key.y, &key.z};
        for (size_t axis = 0; axis < 3; ++axis)
        {
            const double cell = std::floor(position[axis] / parameters.voxelSize);
            if (!std::isfinite(cell) || std::abs(cell) > limit)
            {
                return std::nullopt;
            }
            *parts[axis] = static_cast<std::int32_t>(cell);
        }
        return key;
    }

    VoxelMapParams parameters;
    std::unordered_map<Key, Voxel, KeyHash> voxels;
};

} // namespace lidar_viewer::geometry::types

#endif //LIDAR_VIEWER_VOXELMAP_H
