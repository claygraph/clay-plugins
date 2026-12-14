cmake_minimum_required(VERSION 3.20)
project(ClayRenderAovPostExample LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_render_aov_post_example
    PACKAGE_ID clay.render.aov_post_example
    SOURCES
        Native/src/AovPostExample.cpp
)
