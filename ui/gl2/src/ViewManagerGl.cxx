#include "lidar_viewer/ui/window/gl2/ViewManagerGl.h"

#include <GL/glew.h>
#include <GL/glut.h>
#include <GL/freeglut.h>

namespace lidar_viewer::ui
{

ViewManagerGl::ViewManagerGl(ViewManagerGl::Config config)
: ViewManager()
, configuration{config}
{
}

void ViewManagerGl::startImpl(int *argc, char **argv)
{
    glutInit(argc, argv);
    glutSetOption(GLUT_ACTION_ON_WINDOW_CLOSE, GLUT_ACTION_CONTINUE_EXECUTION); // continue execution ofter window close to cleanup properly
    glutInitWindowSize(static_cast<int>(configuration.w),
                       static_cast<int>(configuration.h));
    windowId = glutCreateWindow("LidarViewer");
    glutSetWindow(windowId.load());
}

void ViewManagerGl::stopImpl()
{
    stopped = true;
    // The window is destroyed once, whoever stops the viewer first (the main thread, a signal handler,
    // the destructor). When there is no window the viewer was never started, so GLUT may not even be
    // initialised, and any call to it would make freeglut terminate the whole process.
    const int window = windowId.exchange(0);
    if(window == 0)
    {
        return ;
    }
    if(glutGetWindow() != window)
    {
        std::cout << "window already closed\n";
        return ;
    }

    std::cout << "trying to destroy window : " << window << '\n';
    glutDestroyWindow(window);
}

ViewManagerGl::~ViewManagerGl()
{
    try
    {
        stop();
    }
    catch ( ... )
    {

    }
}


} // namespace lidar_viewer::ui
