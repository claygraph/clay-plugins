add_library(cdt STATIC
    src/CDT.cpp
)

target_include_directories(cdt SYSTEM PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_compile_features(cdt PUBLIC cxx_std_17)

if(NOT MSVC)
    target_compile_options(cdt PRIVATE -w)
endif()
