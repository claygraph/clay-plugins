cmake_minimum_required(VERSION 3.20)
project(ClayDeformerTwist LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_deformer_twist
    PACKAGE_ID clay.deformer.twist
    INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/Native/src"
    SOURCES
        Native/src/TwistBounds.cpp
        Native/src/TwistOperation.cpp
    SHADERS
        Shaders/twist.comp
)
