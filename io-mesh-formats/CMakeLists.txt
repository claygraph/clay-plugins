cmake_minimum_required(VERSION 3.20)
project(ClayIoMeshFormats LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_io_mesh_formats
    PACKAGE_ID clay.io.mesh_formats
    INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/Native/src"
    SOURCES
        Native/src/MeshFormatsExtension.cpp
        Native/src/ObjCodec.cpp
        Native/src/OffCodec.cpp
        Native/src/PlyCodec.cpp
        Native/src/StlCodec.cpp
)
