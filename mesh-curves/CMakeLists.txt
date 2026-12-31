cmake_minimum_required(VERSION 3.20)
project(ClayCurves LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_curves
    PACKAGE_ID clay.curves
    INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/Native/src"
    SOURCES
        Native/src/CurveActions.cpp
        Native/src/CurveCommands.cpp
        Native/src/CurveMath.cpp
        Native/src/CurveOperations.cpp
        Native/src/CurvePropertyEditor.cpp
        Native/src/CurveResampleTool.cpp
        Native/src/CurveTool.cpp
        Native/src/CurvesExtension.cpp
)
