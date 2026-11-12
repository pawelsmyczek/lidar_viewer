#ifndef LIDAR_VIEWER_PROPORTIONALSCREENRANGES_H
#define LIDAR_VIEWER_PROPORTIONALSCREENRANGES_H

#include "lidar_viewer/geometry/types/ScreenRanges.h"

namespace lidar_viewer::geometry::types
{

/// Screen ranges for drawing a point cloud true to scale: the depth is mapped linearly (`depth / maxDepth * scale`), so a flat
/// wall stays flat, unlike with ScreenRangeGl. The horizontal and vertical ranges are not used by the conversion.
/// @note the depth range must be the one of the conversion this object is passed to
struct ProportionalScreenRanges
        : public ScreenRanges
{
    /// @param depthRange valid depth values {min, max}, the unit does not matter
    /// @param scale the value the largest depth is mapped to, e.g. 1 for the whole depth range to fit
    ///        in the unit cube of the OpenGL view
    explicit ProportionalScreenRanges(const UintRange depthRange, const float scale = 1.f)
        : zRange{scale * static_cast<float>(depthRange.first) / static_cast<float>(depthRange.second), scale}
    {}

    [[nodiscard]] FloatRange fullRangeX() const override { return {-1.f, 1.f}; }
    [[nodiscard]] FloatRange fullRangeY() const override { return {1.f, -1.f}; }
    [[nodiscard]] FloatRange fullRangeZ() const override { return zRange; }

private:
    FloatRange zRange;
};

} // namespace lidar_viewer::geometry::types

#endif //LIDAR_VIEWER_PROPORTIONALSCREENRANGES_H
