cmake_minimum_required(VERSION 3.20)
project(ClayRigPickerUi LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_rig_picker_ui
    PACKAGE_ID clay.rig.picker_ui
    SOURCES
        Native/src/RigPickerPanel.cpp
)
