cmake_minimum_required(VERSION 3.20)
project(ClayRigRbfPoseDriver LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_rig_rbf_pose_driver
    PACKAGE_ID clay.rig.rbf_pose_driver
    SOURCES
        Native/src/RbfPoseDriver.cpp
)
