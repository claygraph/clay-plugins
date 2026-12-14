cmake_minimum_required(VERSION 3.20)
project(ClayToolsSurfacePlacer LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_tools_surface_placer
    PACKAGE_ID clay.tools.surface_placer
    SOURCES
        Native/src/SurfacePlacerTool.cpp
)
