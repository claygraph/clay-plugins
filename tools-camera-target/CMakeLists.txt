cmake_minimum_required(VERSION 3.20)
project(ClayToolsCameraTarget LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_tools_camera_target
    PACKAGE_ID clay.tools.camera_target
    SOURCES
        Native/src/CameraTargetTool.cpp
)
