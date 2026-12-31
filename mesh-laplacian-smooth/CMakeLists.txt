cmake_minimum_required(VERSION 3.20)
project(ClayMeshLaplacianSmooth LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_mesh_laplacian_smooth
    PACKAGE_ID clay.mesh.laplacian_smooth
    INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/Native/src"
    SOURCES
        Native/src/LaplacianSmooth.cpp
)
