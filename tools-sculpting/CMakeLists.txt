cmake_minimum_required(VERSION 3.20)
project(ClaySculpting LANGUAGES C CXX)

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

if(NOT TARGET geometry-central)
    set(_clay_gc_dir "")
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/third_party/geometry-central/CMakeLists.txt")
        set(_clay_gc_dir "${CMAKE_CURRENT_SOURCE_DIR}/third_party/geometry-central")
    elseif(CLAY_GEOMETRY_CENTRAL_DIR AND EXISTS "${CLAY_GEOMETRY_CENTRAL_DIR}/CMakeLists.txt")
        set(_clay_gc_dir "${CLAY_GEOMETRY_CENTRAL_DIR}")
    elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/geometry-central/CMakeLists.txt")
        set(_clay_gc_dir "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/geometry-central")
    endif()
    if(_clay_gc_dir)
        cmake_policy(PUSH)
        cmake_policy(SET CMP0077 NEW)
        set(BUILD_SHARED_LIBS OFF)
        set(SUITESPARSE OFF CACHE BOOL "" FORCE)
        add_subdirectory("${_clay_gc_dir}" "${CMAKE_CURRENT_BINARY_DIR}/third_party/geometry-central" EXCLUDE_FROM_ALL)
        cmake_policy(POP)
        if(TARGET geometry-central)
            set_target_properties(geometry-central PROPERTIES POSITION_INDEPENDENT_CODE ON)
        endif()
    else()
        find_package(GeometryCentral QUIET)
        if(NOT TARGET geometry-central)
            include(FetchContent)
            cmake_policy(PUSH)
            cmake_policy(SET CMP0077 NEW)
            set(BUILD_SHARED_LIBS OFF)
            set(SUITESPARSE OFF CACHE BOOL "" FORCE)
            FetchContent_Declare(
                clay_ext_gc_fc
                GIT_REPOSITORY https://github.com/nmwsharp/geometry-central.git
                GIT_TAG 6c3779e431187cf01b751d199973761bb6a2350c)
            FetchContent_MakeAvailable(clay_ext_gc_fc)
            cmake_policy(POP)
            if(TARGET geometry-central)
                set_target_properties(geometry-central PROPERTIES POSITION_INDEPENDENT_CODE ON)
            endif()
        endif()
    endif()
endif()

clay_add_extension(clay_sculpting
    SKIP_PCH
    PACKAGE_ID clay.sculpting
    INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/Native/src"
    SOURCES
        Native/src/DragStrokeModes.cpp
        Native/src/DragTool.cpp
        Native/src/ExactSurfaceBrush.cpp
        Native/src/MeshSnapshot.cpp
        Native/src/SculptTool.cpp
        Native/src/SculptingExtension.cpp
        Native/src/StrokeCommit.cpp
        Native/src/SurfaceSlideSolver.cpp
)
target_link_libraries(clay_sculpting PRIVATE eigen)
target_link_libraries(clay_sculpting PRIVATE geometry-central)
if(MSVC)
    target_compile_options(clay_sculpting PRIVATE /bigobj)
    target_compile_definitions(clay_sculpting PRIVATE _CRT_SECURE_NO_WARNINGS NOMINMAX _USE_MATH_DEFINES)
elseif(WIN32)
    target_compile_definitions(clay_sculpting PRIVATE _CRT_SECURE_NO_WARNINGS NOMINMAX _USE_MATH_DEFINES)
endif()
