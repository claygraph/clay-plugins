cmake_minimum_required(VERSION 3.20)
project(ClayRetopo LANGUAGES C CXX)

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

if(NOT TARGET cdt)
    set(_clay_cdt_dir "")
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/third_party/cdt/CMakeLists.txt")
        set(_clay_cdt_dir "${CMAKE_CURRENT_SOURCE_DIR}/third_party/cdt")
    elseif(CLAY_CDT_DIR AND EXISTS "${CLAY_CDT_DIR}/CMakeLists.txt")
        set(_clay_cdt_dir "${CLAY_CDT_DIR}")
    elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/cdt/CMakeLists.txt")
        set(_clay_cdt_dir "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/cdt")
    endif()
    if(_clay_cdt_dir)
        add_subdirectory("${_clay_cdt_dir}" "${CMAKE_CURRENT_BINARY_DIR}/third_party/cdt" EXCLUDE_FROM_ALL)
        if(TARGET cdt)
            set_target_properties(cdt PROPERTIES POSITION_INDEPENDENT_CODE ON)
        endif()
    else()
        find_package(CDT REQUIRED)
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

if(NOT TARGET instant_meshes)
    set(_clay_im_dir "")
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/third_party/instant-meshes/src/field.cpp")
        set(_clay_im_dir "${CMAKE_CURRENT_SOURCE_DIR}/third_party/instant-meshes")
    elseif(CLAY_INSTANT_MESHES_DIR AND EXISTS "${CLAY_INSTANT_MESHES_DIR}/src/field.cpp")
        set(_clay_im_dir "${CLAY_INSTANT_MESHES_DIR}")
    elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/instant-meshes/src/field.cpp")
        set(_clay_im_dir "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/instant-meshes")
    endif()
    if(_clay_im_dir)
        add_library(instant_meshes STATIC
            "${_clay_im_dir}/src/adjacency.cpp"
            "${_clay_im_dir}/src/bvh.cpp"
            "${_clay_im_dir}/src/cleanup.cpp"
            "${_clay_im_dir}/src/dedge.cpp"
            "${_clay_im_dir}/src/extract.cpp"
            "${_clay_im_dir}/src/field.cpp"
            "${_clay_im_dir}/src/hierarchy.cpp"
            "${_clay_im_dir}/src/meshstats.cpp"
            "${_clay_im_dir}/src/normal.cpp"
            "${_clay_im_dir}/src/reorder.cpp"
            "${_clay_im_dir}/src/subdivide.cpp")
        target_include_directories(instant_meshes SYSTEM PUBLIC
            "${_clay_im_dir}"
            "${_clay_im_dir}/src"
            "${_clay_im_dir}/ext/dset"
            "${_clay_im_dir}/ext/pcg32"
            "${_clay_im_dir}/ext/half")
        target_link_libraries(instant_meshes PUBLIC eigen)
        target_compile_features(instant_meshes PRIVATE cxx_std_14)
        set_target_properties(instant_meshes PROPERTIES POSITION_INDEPENDENT_CODE ON)
        if(NOT MSVC)
            target_compile_options(instant_meshes PRIVATE -w)
        else()
            target_compile_options(instant_meshes PRIVATE /wd5055)
        endif()
    else()
        message(FATAL_ERROR "Pass -DCLAY_INSTANT_MESHES_DIR=<path to instant-meshes checkout>")
    endif()
endif()

clay_add_extension(clay_retopo
    SKIP_PCH
    PACKAGE_ID clay.retopo
    INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/Native/src"
    SOURCES
        Native/src/RetopoDefinition.cpp
        Native/src/RetopoDefinitionCommands.cpp
        Native/src/RetopoExtension.cpp
        Native/src/RetopoMeshCommands.cpp
        Native/src/RetopoMeshIndex.cpp
        Native/src/RetopoPreviewHelpers.cpp
        Native/src/RetopoPropertyEditor.cpp
        Native/src/RetopoSurfaceSlideSolver.cpp
        Native/src/meshing/RetopoChartMath.cpp
        Native/src/meshing/RetopoFieldGuidedSolver.cpp
        Native/src/meshing/RetopoGuidedInstantMeshes.cpp
        Native/src/meshing/RetopoMeshBuilder.cpp
        Native/src/meshing/RetopoMeshing.cpp
        Native/src/meshing/RetopoPatchGeometry.cpp
        Native/src/meshing/RetopoPatchPattern.cpp
        Native/src/meshing/RetopoSurfaceChart.cpp
        Native/src/meshing/RetopoSurfacePaths.cpp
        Native/src/meshing/RetopoTopology.cpp
        Native/src/meshing/RetopoTubeBuilder.cpp
        Native/src/tool/RetopoAppendageBuilder.cpp
        Native/src/tool/RetopoBakedMeshOverlay.cpp
        Native/src/tool/RetopoBoundaryConstraints.cpp
        Native/src/tool/RetopoBoundarySpanGesture.cpp
        Native/src/tool/RetopoCurveProcessor.cpp
        Native/src/tool/RetopoEditController.cpp
        Native/src/tool/RetopoGeometry.cpp
        Native/src/tool/RetopoGuideModel.cpp
        Native/src/tool/RetopoGuidePicker.cpp
        Native/src/tool/RetopoGuideRenderer.cpp
        Native/src/tool/RetopoMeshPreview.cpp
        Native/src/tool/RetopoModals.cpp
        Native/src/tool/RetopoSliceBuilder.cpp
        Native/src/tool/RetopoStrokeBuilder.cpp
        Native/src/tool/RetopoSurfaceProjector.cpp
        Native/src/tool/RetopoSymmetry.cpp
        Native/src/tool/RetopoTool.cpp
)
target_link_libraries(clay_retopo PRIVATE eigen)
if(TARGET cdt)
    target_link_libraries(clay_retopo PRIVATE cdt)
else()
    target_link_libraries(clay_retopo PRIVATE CDT::CDT)
endif()
target_link_libraries(clay_retopo PRIVATE geometry-central)
target_link_libraries(clay_retopo PRIVATE instant_meshes)
if(MSVC)
    target_compile_options(clay_retopo PRIVATE /bigobj)
    target_compile_definitions(clay_retopo PRIVATE _CRT_SECURE_NO_WARNINGS NOMINMAX _USE_MATH_DEFINES)
elseif(WIN32)
    target_compile_definitions(clay_retopo PRIVATE _CRT_SECURE_NO_WARNINGS NOMINMAX _USE_MATH_DEFINES)
endif()
