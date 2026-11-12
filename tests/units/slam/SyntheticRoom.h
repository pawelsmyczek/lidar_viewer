#ifndef LIDAR_VIEWER_TESTS_SYNTHETICROOM_H
#define LIDAR_VIEWER_TESTS_SYNTHETICROOM_H

#include "lidar_viewer/geometry/types/PointCloudWithNormals.h"
#include "lidar_viewer/geometry/types/Transform3D.h"
#include "lidar_viewer/linalg/Point.h"
#include "lidar_viewer/linalg/Vector.h"

#include <array>
#include <cmath>

/// A small room to look at with a sensor of a limited field of view, for the tests of the mapping.
namespace lidar_viewer::tests::units::room
{

inline constexpr double Pi = 3.14159265358979323846;

inline linalg::Point3D<float> point(const double x, const double y, const double z)
{
    return linalg::Point3D<float>{std::array<float, 3>{static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)}};
}

inline linalg::Vector3D<double> vec(const double x, const double y, const double z)
{
    return linalg::Vector3D<double>{std::array<double, 3>{x, y, z}};
}

/// A room 3 m x 3 m with the floor 0.8 m below and the ceiling 1.0 m above the origin, as surfaces with the normals
/// pointing into the room; with a cabinet against one wall and a column in one corner, which break the symmetry.
inline const geometry::types::PointCloudWithNormals& world()
{
    static const geometry::types::PointCloudWithNormals scene = []
    {
        geometry::types::PointCloudWithNormals s;
        constexpr double step = 0.05;
        const auto add = [&s](const double x, const double y, const double z, const double nx, const double ny, const double nz)
        {
            s.points.push_back(point(x, y, z));
            s.normals.push_back(point(nx, ny, nz));
        };
        for (double a = -1.5; a <= 1.5; a += step)
        {
            for (double y = -0.8; y <= 1.0; y += step)
            {
                add(a, y, 1.5, 0, 0, -1);
                add(a, y, -1.5, 0, 0, 1);
                add(1.5, y, a, -1, 0, 0);
                add(-1.5, y, a, 1, 0, 0);
            }
            for (double b = -1.5; b <= 1.5; b += step)
            {
                add(a, -0.8, b, 0, 1, 0);
                add(a, 1.0, b, 0, -1, 0);
            }
        }
        for (double x = 0.2; x <= 1.0; x += step) { for (double y = -0.8; y <= 0.2; y += step) { add(x, y, 1.1, 0, 0, -1); } }
        for (double y = -0.8; y <= 1.0; y += step)
        {
            for (double t = 0.0; t <= 0.4; t += step)
            {
                add(-1.1, y, -1.5 + t, 1, 0, 0);
                add(-1.5 + t, y, -1.1, 0, 0, 1);
            }
        }
        return s;
    }();
    return scene;
}

/// What a sensor with the pose `pose` in the room sees: the points and normals within its field of view (55 degrees to each
/// side, 30 up and down) and range (0.1 to 2 m), in the frame of the sensor.
inline geometry::types::PointCloudWithNormals scanAt(const geometry::types::Transform3D<double>& pose)
{
    const auto inverse = pose.inverse();
    geometry::types::PointCloudWithNormals scan;
    for (std::size_t i = 0; i < world().points.size(); ++i)
    {
        const auto p = inverse(linalg::Point3D<double>{world().points[i]});
        const double range = std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
        const double azimuth = std::atan2(p[0], p[2]);
        const double elevation = std::atan2(p[1], std::hypot(p[0], p[2]));
        if (range > 2.0 || range < 0.1 || std::abs(azimuth) > 55.0 * Pi / 180.0 || std::abs(elevation) > 30.0 * Pi / 180.0)
        {
            continue;
        }
        const auto& n = world().normals[i];
        const auto turned = inverse.rotate(vec(n[0], n[1], n[2]));
        scan.points.push_back(linalg::Point3D<float>{p});
        scan.normals.push_back(point(turned[0], turned[1], turned[2]));
    }
    return scan;
}

} // namespace lidar_viewer::tests::units::room

#endif //LIDAR_VIEWER_TESTS_SYNTHETICROOM_H
