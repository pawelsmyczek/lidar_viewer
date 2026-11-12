#ifndef LIDAR_VIEWER_METRICSCREENRANGES_H
#define LIDAR_VIEWER_METRICSCREENRANGES_H

#include "lidar_viewer/geometry/types/ScreenRanges.h"

namespace lidar_viewer::geometry::types
{

/// Screen ranges for which getDepthImageToPointCloudProcessor() produces real units instead of
/// OpenGL coordinates: the pixels map to +-0.5 of the field of view (x to the right, y upwards), and
/// the depth range, given in millimetres, to metres, without turning it around. The ranges of
/// ScreenRangeGl are for drawing; a rigid motion of the sensor is not rigid in those coordinates, so
/// they cannot be used to register scans.
struct MetricScreenRanges
        : public ScreenRanges
{
    /// @param depthRangeMm valid depth values {min, max} in millimetres
    explicit MetricScreenRanges(const UintRange depthRangeMm)
        : zRange{static_cast<float>(depthRangeMm.first) / 1000.f, static_cast<float>(depthRangeMm.second) / 1000.f}
    {}

    [[nodiscard]] FloatRange fullRangeX() const override { return {-0.5f, 0.5f}; }
    [[nodiscard]] FloatRange fullRangeY() const override { return {0.5f, -0.5f}; }
    [[nodiscard]] FloatRange fullRangeZ() const override { return zRange; }

private:
    FloatRange zRange;
};

} // namespace lidar_viewer::geometry::types

#endif //LIDAR_VIEWER_METRICSCREENRANGES_H
