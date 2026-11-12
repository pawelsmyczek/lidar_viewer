#ifndef LIDAR_VIEWER_CORRESPONDENCE_H
#define LIDAR_VIEWER_CORRESPONDENCE_H

#include <cstddef>

namespace lidar_viewer::geometry::types
{

/// A pair of points which are believed to be the same physical point seen twice: point number
/// `source` of one cloud and point number `target` of another. Produced by a nearest neighbour
/// search, consumed by the rigid transform estimation.
struct Correspondence
{
    size_t source;           ///< index in the source cloud
    size_t target;           ///< index in the target cloud
    double distance{0.0};    ///< distance between the two points when it is known, used to reject outliers
};

} // namespace lidar_viewer::geometry::types

#endif //LIDAR_VIEWER_CORRESPONDENCE_H
