# Lidar Viewer

Yet another app to view the point cloud from a lidar. Made specifically for __CygLidar D1__.

[![CMake on a Ubuntu](https://github.com/pawelsmyczek/lidar_viewer/actions/workflows/cmake-single-platform.yml/badge.svg?branch=main)](https://github.com/pawelsmyczek/lidar_viewer/actions/workflows/cmake-single-platform.yml)
---

## Motivation
The purpose is to create a bare minimum application for __Linux/Unix__ that can view data from CygLidar D1.
Right now its focus is 3D data, but more is to be added in future...

Currently, applications on the market for viewing CygLidar data require quite heavy dependencies:
either boost, ros, are written in py or are for Windows only etc... They are in my opinion, simply, not necessary :)

---

## Usage

### Dependencies

run:

    $ ./tools/install_tools.sh to install all needed dependencies

On debian based distributions run following command to install necessary for OpenGL (assuming OpenGL is not present):

    $ sudo apt install -y mesa-utils libglu1-mesa-dev freeglut3-dev mesa-common-dev libglew-dev libglfw3-dev libglm-dev libao-dev libmpg123-dev

## Build & run

### Build

Inside the cloned project repo, run following commands:

    $ mkdir build; cd build;
    $ cmake ..
    $ make

### Run

	./lidar_viewer
		-d [deviceName] 
		-f [inputFileName] 
		-b serialBaudRate { B57k6,B115k2,B250k,B3M } 
		-l lidarBaudRateConfig { B57k6,B115k2,B250k,B3M } 
		-m lidarMode { 2D,3D,Dual } 
		-c frequencyChannel {0-15} 
		-p pulseDuration (for 3D) { 0-10000 } [in ms] 
		-s sensitivity {0-255}
		-o outputFileName file to write frames to

#### Timestamps

Every frame read from the lidar gets a timestamp of a monotonic clock (`std::chrono::steady_clock`),
taken when the header of the frame arrives, i.e. when the lidar starts sending it. Only differences
between timestamps are meaningful, not the values.

With `-o file` the frames are written to `file` as before, one per received frame, and their
timestamps to the file `file.ts` (the header `LVTS`, a version, then one little endian 64 bit count of
nanoseconds per frame). With `-f file` the viewer uses `file.ts` for the times of the replayed frames
when it exists; recordings without it (e.g. `assets/coffee_cup.bin`) get frames spaced by an assumed
100 ms, because the frame rate of the sensor is not known.


### Offline odometry analysis

`lidar_icp_offline recording.bin` runs the lidar odometry (`slam::LidarOdometry`: ICP between a frame and
a reference frame, with plausibility checks) over a recording made with `lidar_viewer -o recording.bin`
and prints what became of the frames (accepted, or rejected and why), how far the sensor moved between
frames, the residual, the speed and the time per frame. It uses `recording.bin.ts` for the frame times
when it exists. `--csv file` writes one line per frame. Options: `--distance`, `--min-distance`,
`--iterations`, `--min-points`, `--max-residual`, `--min-overlap`, `--max-speed`, `--max-turn`,
`--max-rejections`, `--fov-x`, `--fov-y`, `--max-frames`, `--stride`; the limits are first guesses, tune them on your
recordings. The depth is taken as millimetres and the field of view as the 60 x 32.5 degrees of the viewer;
both are assumptions, check them for your sensor. Build with `-DCMAKE_BUILD_TYPE=Release` for meaningful
timings.

The CSV also has the accumulated pose (`pose_x_mm`..`pose_z_mm`) of every frame. If you sum CSV columns with
`awk`, run it as `LC_ALL=C awk ...`: with a decimal comma in the locale `awk` reads `0.58` as `0`.

`lidar_synthetic_recording out.bin frames step_x_mm step_y_mm step_z_mm yaw_deg` writes a recording of
a synthetic scene seen by a sensor which moves by a known step per frame, to check the odometry against
the known motion, e.g. `lidar_synthetic_recording slow.bin 60 5 2 3 0.2` and then
`lidar_icp_offline slow.bin`.

## Unit Tests

On Ubuntu, you can install Google Test by running:

    $ sudo apt-get update
    $ sudo apt-get install libgtest-dev

Afterward, you need to build the library manually, as libgtest-dev only provides the source code:

    $ cd /usr/src/gtest
    $ sudo cmake .
    $ sudo make
    $ sudo cp *.a /usr/lib


#If you have problems with generation of code coverage try to install newest lcov version:

Use wget to download the latest tarball. For example, if the latest version is 1.16, you can do:
#wget https://github.com/linux-test-project/lcov/archive/refs/tags/v1.16.tar.gz

Extract the downloaded tarball outside the repo:

    $ tar -xvzf v1.16.tar.gz
    $ cd lcov-1.16

Build and Install lcov

    $ sudo make install

## UI functions

Arrows - move around the projection
'-' / '=' - zoom out / zoom in

### Demo

<img src="https://github.com/pawelsmyczek/lidar_viewer/blob/main/assets/demo22.gif" />

