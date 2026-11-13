#ifndef LIDAR_VIEWER_CYGLIDARD1DEPTHFRAME_H
#define LIDAR_VIEWER_CYGLIDARD1DEPTHFRAME_H

#include "lidar_viewer/geometry/types/DepthFrameAttributes.h"

namespace lidar_viewer::geometry::types
{

/// The 3D depth frame of the CygLidar D1 for everything that converts or displays it: 160 x 60 pixels, depth 50-2000 mm,
/// the lens model and the two corrections below. The resolution must match dev::cyglidar::CygLidarD1::get3dFrameWindow().
inline constexpr DepthFrameAttributes CygLidarD1DepthFrame{
        {160u, 60u}, {50u, 2000u}, 120.f,
        // fitted to a flat wall 1.5 m away (2.0 x 2.3 m, the sensor facing it): 70 degrees makes the wall flat
        // (16 mm rms, 23 mm at 65) and puts it at 1500 mm as measured with a tape
        70.f,
        -1.f, -1.f,
        // tested with a tape measure at 30-110 cm: the D1 reads about 10% too far
        0.91f,
        // the sensor returns no or unreliable depth outside of these columns
        {22u, 138u},
        // horizontal focal length / vertical one: 1.1 (about 52 px, 117 degrees over the valid columns, the datasheet says 120) makes a
        // 360 degree turn in a 3.5 x 2.5 m room close its loop to 18 mm with square corners (2 degrees rms);
        // 1.0 gave 4-5 degrees
        1.1f};

} // namespace lidar_viewer::geometry::types

#endif //LIDAR_VIEWER_CYGLIDARD1DEPTHFRAME_H
