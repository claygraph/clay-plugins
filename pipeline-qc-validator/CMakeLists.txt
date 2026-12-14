cmake_minimum_required(VERSION 3.20)
project(ClayPipelineQcValidator LANGUAGES CXX)

if(NOT CLAYGRAPH_SDK)
    message(FATAL_ERROR "Configure with -DCLAYGRAPH_SDK=<Clay Graph sdk folder>")
endif()

include("${CLAYGRAPH_SDK}/cmake/ClayExtension.cmake")

clay_add_extension(clay_pipeline_qc_validator
    PACKAGE_ID clay.pipeline.qc_validator
    SOURCES
        Native/src/QcValidator.cpp
)
