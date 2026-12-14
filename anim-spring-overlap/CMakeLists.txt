cmake_minimum_required(VERSION 3.20)
project(ClayAnimSpringOverlap LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_anim_spring_overlap
    PACKAGE_ID clay.anim.spring_overlap
    SOURCES
        Native/src/SpringOverlapModifier.cpp
)
