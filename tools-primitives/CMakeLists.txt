cmake_minimum_required(VERSION 3.20)
project(ClayPrimitives LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_primitives
    PACKAGE_ID clay.primitives
    INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/Native/src"
    SOURCES
        Native/src/CreationActions.cpp
        Native/src/MechanicalGeometry.cpp
        Native/src/MeshAuthoring.cpp
        Native/src/PrimitiveCommands.cpp
        Native/src/PrimitiveGenerator.cpp
        Native/src/PrimitiveTools.cpp
        Native/src/PrimitivesExtension.cpp
        Native/src/SampleAssets.cpp
)
