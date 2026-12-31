cmake_minimum_required(VERSION 3.20)
project(ClayDeformerSkin LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_deformer_skin
    PACKAGE_ID clay.deformer.skin
    INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/Native/src"
    SOURCES
        Native/src/SkinBounds.cpp
        Native/src/SkinExtension.cpp
    SHADERS
        Shaders/skin_lbs.comp
)
