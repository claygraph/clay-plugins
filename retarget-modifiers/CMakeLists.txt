cmake_minimum_required(VERSION 3.20)
project(ClayRetargetModifiers LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_retarget_modifiers
    PACKAGE_ID clay.retarget.modifiers
    INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/Native/src"
    SOURCES
        Native/src/FkChainModifier.cpp
        Native/src/FkRotationModifier.cpp
        Native/src/IkChainModifier.cpp
        Native/src/PelvisModifier.cpp
        Native/src/PelvisOffsetIkModifier.cpp
        Native/src/PlantIkModifier.cpp
        Native/src/RetargetModifiersExtension.cpp
)
