cmake_minimum_required(VERSION 3.20)
project(ClayLiveLinkOscMocap LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_livelink_osc_mocap
    PACKAGE_ID clay.livelink.osc_mocap
    SOURCES
        Native/src/OscMocapLiveLink.cpp
)
