cmake_minimum_required(VERSION 3.20)
project(ClaySelectionTools LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_selection_tools
    PACKAGE_ID clay.selection_tools
    INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/Native/src"
    SOURCES
        Native/src/BrushTool.cpp
        Native/src/LassoTool.cpp
        Native/src/MeshTopologyUtil.cpp
        Native/src/SelectTool.cpp
        Native/src/SelectionActions.cpp
        Native/src/SelectionCommands.cpp
        Native/src/SelectionStateUtil.cpp
        Native/src/SelectionToolsExtension.cpp
)
