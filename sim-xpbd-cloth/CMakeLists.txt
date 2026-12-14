cmake_minimum_required(VERSION 3.20)
project(ClaySimXpbdCloth LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_sim_xpbd_cloth
    PACKAGE_ID clay.sim.xpbd_cloth
    SOURCES
        Native/src/XpbdClothSolver.cpp
)
