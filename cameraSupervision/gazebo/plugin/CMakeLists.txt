# Copyright: (C) 2015 iCub Facility - Istituto Italiano di Tecnologia
# Authors: Ugo Pattacini
# CopyPolicy: Released under the terms of the GNU GPL v2.0.

project(movePattern)

find_package(gz-plugin3 REQUIRED COMPONENTS register)

add_library(${PROJECT_NAME}-world SHARED world.cpp)
target_compile_features(${PROJECT_NAME}-world PRIVATE cxx_std_17)
target_compile_definitions(${PROJECT_NAME}-world PRIVATE _USE_MATH_DEFINES)
target_link_libraries(${PROJECT_NAME}-world
                      PRIVATE
                      gz-plugin3::gz-plugin3
                      gz-sim9::gz-sim9
                      ${YARP_LIBRARIES})

install(TARGETS ${PROJECT_NAME}-world
        LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
        COMPONENT shlib)
