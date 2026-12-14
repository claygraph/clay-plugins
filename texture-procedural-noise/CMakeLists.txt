cmake_minimum_required(VERSION 3.20)
project(ClayTextureProceduralNoise LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_texture_procedural_noise
    PACKAGE_ID clay.texture.procedural_noise
    SOURCES
        Native/src/ProceduralNoiseTextures.cpp
)
