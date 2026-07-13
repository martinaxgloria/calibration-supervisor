# Copyright: (C) 2015 iCub Facility - Istituto Italiano di Tecnologia
# Authors: Valentina Vasco
# CopyPolicy: Released under the terms of the GNU GPL v2.0.

project(cameraSupervision)
find_package(gz-sim9 QUIET)

add_subdirectory(app)
add_subdirectory(modules)
if(TARGET gz-sim9::gz-sim9)
    add_subdirectory(gazebo)
    add_subdirectory(camera-calibration-best-pos)
endif()
