cmake_minimum_required(VERSION 3.20)
project(ClayMeshOperators LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_mesh_operators
    PACKAGE_ID clay.mesh_operators
    INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/Native/src"
    SOURCES
        Native/src/MirrorOperator.cpp
        Native/src/Plugin.cpp
        Native/src/ReduceOperator.cpp
        Native/src/RemeshOperator.cpp
        Native/src/RetopoOperator.cpp
        Native/src/SmoothOperator.cpp
)
