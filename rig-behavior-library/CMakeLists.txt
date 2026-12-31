cmake_minimum_required(VERSION 3.20)
project(ClayRigBehaviorLibrary LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_rig_behavior_library
    PACKAGE_ID clay.rig.behavior_library
    INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/Native/src"
    SOURCES
        Native/src/BehaviorLibraryExtension.cpp
        Native/src/ChainDynamics.cpp
        Native/src/DenseChainIK.cpp
        Native/src/LimbIK.cpp
        Native/src/PoleAngleChain.cpp
        Native/src/SplineIK.cpp
        Native/src/TransformChainBlend.cpp
        Native/src/TwoBoneIK.cpp
)
