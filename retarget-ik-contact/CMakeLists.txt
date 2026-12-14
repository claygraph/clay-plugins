cmake_minimum_required(VERSION 3.20)
project(ClayRetargetIkContact LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_retarget_ik_contact
    PACKAGE_ID clay.retarget.ik_contact
    SOURCES
        Native/src/IkContactRetarget.cpp
)
