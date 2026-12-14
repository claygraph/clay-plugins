cmake_minimum_required(VERSION 3.20)
project(ClayIoAsciiMesh LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_io_ascii_mesh
    PACKAGE_ID clay.io.ascii_mesh
    SOURCES
        Native/src/AsciiMeshFormat.cpp
)
