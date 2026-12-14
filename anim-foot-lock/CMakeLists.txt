cmake_minimum_required(VERSION 3.20)
project(ClayAnimFootLock LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_anim_foot_lock
    PACKAGE_ID clay.anim.foot_lock
    SOURCES
        Native/src/FootLockModifier.cpp
)
