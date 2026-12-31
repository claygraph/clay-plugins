cmake_minimum_required(VERSION 3.20)
project(ClaySurfaceModeling LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_surface_modeling
    PACKAGE_ID clay.surface_modeling
    INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/Native/src"
    SOURCES
        Native/src/SurfaceActions.cpp
        Native/src/SurfaceCommands.cpp
        Native/src/SurfaceJson.cpp
        Native/src/SurfaceKernelBridge.cpp
        Native/src/SurfaceModelingExtension.cpp
        Native/src/SurfaceTools.cpp
)
