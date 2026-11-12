#ifndef LIDAR_VIEWER_DEPTHFRAMEATTRIBUTES_H
#define LIDAR_VIEWER_DEPTHFRAMEATTRIBUTES_H

#include "ScreenRanges.h"

#include <cmath>

namespace lidar_viewer::geometry::types
{

/// Describes a depth frame delivered by a depth sensor and its field of view.
struct DepthFrameAttributes
{
    /// @param frameResolution_ frame size in pixels as {width, height}
    /// @param depthRange_ range of valid depth values as {min, max}, values outside of it are discarded
    /// @param rotationX_ horizontal field of view in degrees
    /// @param rotationY_ vertical field of view in degrees
    /// @param principalX_ column of the principal point in pixels from the left edge (the middle of pixel `n` is `n + 0.5`); negative: the middle
    /// @param principalY_ row of the principal point, in pixels from the top edge; negative: the middle
    /// @param depthScale_ factor the measured depth is multiplied by to get the true distance
    /// @param validColumns_ first and last column ({first, last}, inclusive) of the pixels to be used; the
    ///        columns outside of it are skipped, e.g. where the sensor is not reliable (default: all)
    /// @param horizontalFocalScale_ horizontal focal length divided by the vertical one (1: the vertical field of view alone decides)
    constexpr DepthFrameAttributes(UintRange frameResolution_,
                                   UintRange depthRange_,
                                   float rotationX_, float rotationY_,
                                   float principalX_ = -1.f, float principalY_ = -1.f,
                                   float depthScale_ = 1.f,
                                   UintRange validColumns_ = {0u, ~0u},
                                   float horizontalFocalScale_ = 1.f)
            : frameResolution { frameResolution_ }
            , depthRange { depthRange_ }
            , rotationX { rotationX_ }
            , rotationY { rotationY_ }
            , principalX { principalX_ < 0.f ? static_cast<float>(frameResolution_.first) / 2.f : principalX_ }
            , principalY { principalY_ < 0.f ? static_cast<float>(frameResolution_.second) / 2.f : principalY_ }
            , depthScale { depthScale_ }
            , validColumns { validColumns_.first, validColumns_.second < frameResolution_.first ? validColumns_.second
                                                                                                  : frameResolution_.first - 1u }
            , horizontalFocalScale { horizontalFocalScale_ }
    {}

    /// Vertical focal length of the stereographic lens model, pixels (the top and bottom rows look at half the field of view).
    double focalLengthY() const
    {
        return (static_cast<double>(frameResolution.second) / 2.0) / (2.0 * std::tan(rotationY * 3.14159265358979323846 / 720.0));
    }

    /// Horizontal focal length of the lens model, pixels (see horizontalFocalScale).
    double focalLengthX() const
    {
        return focalLengthY() * horizontalFocalScale;
    }

    /// Full horizontal field of view in degrees covered by the valid columns, which the lens model gives.
    double horizontalFieldOfView() const
    {
        const double left = principalX - static_cast<double>(validColumns.first);
        const double right = static_cast<double>(validColumns.second) + 1.0 - principalX;
        const double toTheta = 2.0 * 180.0 / 3.14159265358979323846;
        return toTheta * (std::atan(left / (2.0 * focalLengthX())) + std::atan(right / (2.0 * focalLengthX())));
    }
    UintRange frameResolution; ///< {width, height} in pixels
    UintRange depthRange;      ///< {min, max} valid depth value
    float rotationX;           ///< horizontal field of view, degrees
    float rotationY;           ///< vertical field of view, degrees
    float principalX;          ///< column of the principal point, pixels from the left edge of the image
    float principalY;          ///< row of the principal point, pixels from the top edge of the image
    float depthScale;          ///< factor correcting the measured depth (1: none)
    UintRange validColumns;    ///< {first, last} column of the pixels to be used, inclusive
    float horizontalFocalScale;///< horizontal focal length / vertical focal length of the lens model
};

} // namespace lidar_viewer::geometry::types

#endif //LIDAR_VIEWER_DEPTHFRAMEATTRIBUTES_H
