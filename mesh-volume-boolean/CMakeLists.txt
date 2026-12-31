cmake_minimum_required(VERSION 3.20)
project(ClayVolumeBoolean LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_volume_boolean
    PACKAGE_ID clay.volume_boolean
    INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/Native/src"
    SOURCES
        Native/src/Plugin.cpp
        Native/src/VolumeBooleanOperation.cpp
        Native/src/VolumeBooleanSchema.cpp
        Native/src/geometry/BVH.cpp
        Native/src/geometry/DualContouring.cpp
        Native/src/geometry/MeshToSDF.cpp
        Native/src/geometry/SDFGrid.cpp
)
