cmake_minimum_required(VERSION 3.20)
project(ClayMeshModeling LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

if(NOT TARGET eigen)
    set(_clay_eigen_dir "")
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/third_party/eigen/Eigen/Dense")
        set(_clay_eigen_dir "${CMAKE_CURRENT_SOURCE_DIR}/third_party/eigen")
    elseif(CLAY_EIGEN_DIR AND EXISTS "${CLAY_EIGEN_DIR}/Eigen/Dense")
        set(_clay_eigen_dir "${CLAY_EIGEN_DIR}")
    elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/eigen/Eigen/Dense")
        set(_clay_eigen_dir "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/eigen")
    endif()
    if(_clay_eigen_dir)
        add_library(eigen INTERFACE)
        target_include_directories(eigen SYSTEM INTERFACE "${_clay_eigen_dir}")
        target_compile_definitions(eigen INTERFACE EIGEN_MPL2_ONLY)
        if(NOT TARGET Eigen3::Eigen)
            add_library(Eigen3::Eigen ALIAS eigen)
        endif()
        set(EIGEN3_INCLUDE_DIR "${_clay_eigen_dir}" CACHE PATH "Vendored Eigen include path" FORCE)
    else()
        find_package(Eigen3 CONFIG QUIET)
        if(TARGET Eigen3::Eigen)
            add_library(eigen ALIAS Eigen3::Eigen)
        else()
            include(FetchContent)
            FetchContent_Declare(
                clay_ext_eigen_fc
                GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
                GIT_TAG 3.4.0
                GIT_SHALLOW TRUE)
            FetchContent_GetProperties(clay_ext_eigen_fc)
            if(NOT clay_ext_eigen_fc_POPULATED)
                FetchContent_Populate(clay_ext_eigen_fc)
            endif()
            add_library(eigen INTERFACE)
            target_include_directories(eigen SYSTEM INTERFACE "${clay_ext_eigen_fc_SOURCE_DIR}")
            target_compile_definitions(eigen INTERFACE EIGEN_MPL2_ONLY)
            add_library(Eigen3::Eigen ALIAS eigen)
        endif()
    endif()
endif()

clay_add_extension(clay_mesh_modeling
    SKIP_PCH
    PACKAGE_ID clay.mesh_modeling
    INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/Native/src"
    SOURCES
        Native/src/MeshModelingExtension.cpp
        Native/src/actions/ModelingActions.cpp
        Native/src/commands/AlgorithmCleanNormalCommands.cpp
        Native/src/commands/BevelBridgeFillPolyCommands.cpp
        Native/src/commands/CutDeleteDuplicateMergeCommands.cpp
        Native/src/commands/ExtrudeInsetThicknessCommands.cpp
        Native/src/commands/ModelingCommandHelpers.cpp
        Native/src/commands/ShapingSoftTransformCommands.cpp
        Native/src/m1/BevelTool.cpp
        Native/src/m1/BridgeTool.cpp
        Native/src/m1/CircularizeTool.cpp
        Native/src/m1/ExtrudeOperation.cpp
        Native/src/m1/ExtrudeTool.cpp
        Native/src/m1/M1Common.cpp
        Native/src/m1/M1OverlayPreview.cpp
        Native/src/m1/M1ToolsRegistration.cpp
        Native/src/m1/MirrorTool.cpp
        Native/src/m1/RedistributeTool.cpp
        Native/src/m1/RelaxTool.cpp
        Native/src/m1/StraightenTool.cpp
        Native/src/m2/CutLoopPreview.cpp
        Native/src/m2/CutPathPlanner.cpp
        Native/src/m2/CutTool.cpp
        Native/src/m2/FillTool.cpp
        Native/src/m2/M2Common.cpp
        Native/src/m2/M2ToolsRegistration.cpp
        Native/src/m2/MergeThresholdTool.cpp
        Native/src/m2/MergeTool.cpp
        Native/src/m2/MeshCleanerModal.cpp
        Native/src/m2/PolyTool.cpp
        Native/src/m2/RetessellateModal.cpp
        Native/src/m2/SewTool.cpp
)
target_link_libraries(clay_mesh_modeling PRIVATE eigen)
if(MSVC)
    target_compile_options(clay_mesh_modeling PRIVATE /bigobj)
    target_compile_definitions(clay_mesh_modeling PRIVATE _CRT_SECURE_NO_WARNINGS NOMINMAX _USE_MATH_DEFINES)
elseif(WIN32)
    target_compile_definitions(clay_mesh_modeling PRIVATE _CRT_SECURE_NO_WARNINGS NOMINMAX _USE_MATH_DEFINES)
endif()
