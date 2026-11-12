#ifndef LIDAR_VIEWER_VIEWMANAGERGL_H
#define LIDAR_VIEWER_VIEWMANAGERGL_H

#include "lidar_viewer/ui/window/ViewManager.h"
#include "lidar_viewer/ui/display/gl2/DisplayManagerGl.h"

#include <chrono>
#include <memory>

namespace lidar_viewer::ui
{

struct ViewManagerGl
        : public ViewManager
{
    struct Config
    {
        unsigned int x;
        unsigned int y;
        unsigned int w;
        unsigned int h;
    };

    ViewManagerGl(Config );
    ~ViewManagerGl() override;

    void startImpl(int *argc, char **argv) override;
    void stopImpl() override;

private:
    Config configuration;
    std::atomic<int> rotx{0};
    std::atomic<int> roty{0};
    float windowScale{1.f};
    /// id of the GLUT window, 0 while there is none (before start() and after the window is destroyed);
    /// GLUT numbers its windows from 1
    std::atomic<int> windowId{0};
};

} // namespace lidar_viewer::ui

#endif //LIDAR_VIEWER_VIEWMANAGERGL_H
