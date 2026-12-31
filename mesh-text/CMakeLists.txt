cmake_minimum_required(VERSION 3.20)
project(ClayText LANGUAGES C CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

cmake_policy(PUSH)
cmake_policy(SET CMP0077 NEW)
set(BUILD_SHARED_LIBS OFF)
set(FT_DISABLE_ZLIB ON CACHE BOOL "" FORCE)
set(FT_DISABLE_BZIP2 ON CACHE BOOL "" FORCE)
set(FT_DISABLE_PNG ON CACHE BOOL "" FORCE)
set(FT_DISABLE_HARFBUZZ ON CACHE BOOL "" FORCE)
set(FT_DISABLE_BROTLI ON CACHE BOOL "" FORCE)
add_subdirectory(third_party/freetype ${CMAKE_CURRENT_BINARY_DIR}/third_party/freetype EXCLUDE_FROM_ALL)
set(HB_HAVE_CAIRO OFF CACHE BOOL "" FORCE)
set(HB_HAVE_FREETYPE OFF CACHE BOOL "" FORCE)
set(HB_HAVE_GRAPHITE2 OFF CACHE BOOL "" FORCE)
set(HB_HAVE_GLIB OFF CACHE BOOL "" FORCE)
set(HB_HAVE_ICU OFF CACHE BOOL "" FORCE)
set(HB_HAVE_GOBJECT OFF CACHE BOOL "" FORCE)
set(HB_HAVE_INTROSPECTION OFF CACHE BOOL "" FORCE)
set(HB_HAVE_CORETEXT OFF CACHE BOOL "" FORCE)
set(HB_HAVE_UNISCRIBE OFF CACHE BOOL "" FORCE)
set(HB_HAVE_GDI OFF CACHE BOOL "" FORCE)
set(HB_HAVE_DIRECTWRITE OFF CACHE BOOL "" FORCE)
set(HB_BUILD_UTILS OFF CACHE BOOL "" FORCE)
set(HB_BUILD_SUBSET OFF CACHE BOOL "" FORCE)
set(HB_BUILD_RASTER OFF CACHE BOOL "" FORCE)
set(HB_BUILD_VECTOR OFF CACHE BOOL "" FORCE)
set(HB_BUILD_GPU OFF CACHE BOOL "" FORCE)
add_subdirectory(third_party/harfbuzz ${CMAKE_CURRENT_BINARY_DIR}/third_party/harfbuzz EXCLUDE_FROM_ALL)
cmake_policy(POP)

add_library(clay_text_clipper2 STATIC
    third_party/clipper2/CPP/Clipper2Lib/src/clipper.engine.cpp
    third_party/clipper2/CPP/Clipper2Lib/src/clipper.offset.cpp
    third_party/clipper2/CPP/Clipper2Lib/src/clipper.rectclip.cpp)
target_include_directories(clay_text_clipper2 PUBLIC third_party/clipper2/CPP/Clipper2Lib/include)
target_compile_features(clay_text_clipper2 PUBLIC cxx_std_17)
set_target_properties(clay_text_clipper2 freetype harfbuzz PROPERTIES POSITION_INDEPENDENT_CODE ON)
add_library(clay_text_cdt INTERFACE)
target_include_directories(clay_text_cdt INTERFACE third_party/cdt/CDT/include)

clay_add_extension(clay_text
    SKIP_PCH
    PACKAGE_ID clay.text
    INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/Native/src"
    SOURCES
        Native/src/TextExtension.cpp
        Native/src/TextMeshGenerator.cpp
)
target_link_libraries(clay_text PRIVATE freetype harfbuzz clay_text_clipper2 clay_text_cdt)
if(MSVC)
    target_compile_options(clay_text PRIVATE /bigobj)
    target_compile_definitions(clay_text PRIVATE _CRT_SECURE_NO_WARNINGS NOMINMAX _USE_MATH_DEFINES)
elseif(WIN32)
    target_compile_definitions(clay_text PRIVATE _CRT_SECURE_NO_WARNINGS NOMINMAX _USE_MATH_DEFINES)
endif()
