# Copyright 2026 Timothy Place
#
# CatTools: TapTools' objects on catenae's contracts. One INTERFACE target, cattools::cattools,
# the headers of include/ over catenae::catenae; its battery under tests/, and the comparison
# with TapTools' own kernels under compare/ where CATTOOLS_TAPTOOLS names a checkout.
cmake_minimum_required(VERSION 3.25)

project(cattools VERSION 0.0.0 LANGUAGES CXX)

option(CATTOOLS_BUILD_TESTS "Build CatTools' battery" ${PROJECT_IS_TOP_LEVEL})
set(CATTOOLS_CATENAE_DIR "${PROJECT_SOURCE_DIR}/submodules/catenae" CACHE PATH
    "The catenae checkout to build against (the submodule by default)")
set(CATTOOLS_TAPTOOLS "" CACHE PATH "A TapTools checkout to compare the objects with (compare/)")
set(CATTOOLS_DSPTAP "" CACHE PATH "A DspTap checkout, where TapTools' submodule is not initialised")

if(PROJECT_IS_TOP_LEVEL)
    set(CATTOOLS_CXX_STANDARD 17 CACHE STRING "C++ standard of CatTools' own build: 17, 20 or 23")
    set(CMAKE_CXX_STANDARD ${CATTOOLS_CXX_STANDARD})
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
    set(CMAKE_CXX_EXTENSIONS OFF)
endif()

if(NOT EXISTS "${CATTOOLS_CATENAE_DIR}/include/catenae/catenae.h")
    message(FATAL_ERROR "No catenae under ${CATTOOLS_CATENAE_DIR}: run `git submodule update --init` "
                        "or set CATTOOLS_CATENAE_DIR")
endif()
# Where CatTools builds its battery, it is a library written on catenae as catenae's
# docs/contracts/outside.md offers: catenae's test support (cmake/catenae_testing.cmake) and its
# warnings as errors, and, as the top-level project, no exceptions and no RTTI anywhere, the test
# framework included.
if(CATTOOLS_BUILD_TESTS)
    set(CATENAE_TEST_SUPPORT ON)
    set(CATENAE_WERROR ON)
endif()
if(PROJECT_IS_TOP_LEVEL)
    if(MSVC)
        string(REPLACE "/EHsc" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
        add_compile_options("$<$<COMPILE_LANGUAGE:CXX>:/EHs-c-;/GR->")
        add_compile_definitions(_HAS_EXCEPTIONS=0)
    else()
        add_compile_options("$<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions;-fno-rtti>")
    endif()
endif()
add_subdirectory("${CATTOOLS_CATENAE_DIR}" "${PROJECT_BINARY_DIR}/catenae" EXCLUDE_FROM_ALL)

add_library(cattools INTERFACE)
add_library(cattools::cattools ALIAS cattools)
target_include_directories(cattools INTERFACE "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>")
target_link_libraries(cattools INTERFACE catenae::catenae)
target_compile_features(cattools INTERFACE cxx_std_17)

# CatTools' own targets: catenae's warning set for tests (submodules/catenae/tools/warnings/),
# errors where CATENAE_WERROR is on, no exceptions or RTTI, and contraction off, as catenae's
# numbers are pinned.
add_library(cattools_strict INTERFACE)
target_link_libraries(cattools_strict INTERFACE catenae::test_warnings catenae::no_exceptions catenae::contraction)

if(CATTOOLS_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
    add_subdirectory(tools)
    if(CATTOOLS_TAPTOOLS AND NOT CMAKE_CROSSCOMPILING)
        add_subdirectory(compare)
    endif()
endif()
