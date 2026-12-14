cmake_minimum_required(VERSION 3.20)
project(ClayMeshSubdivideSmooth LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_mesh_subdivide_smooth
    PACKAGE_ID clay.mesh.subdivide_smooth
    SOURCES
        Native/src/SubdivideSmooth.cpp
)
