# Copyright 2026 Timothy Place
#
# CatTools' battery: GoogleTest v1.14.0 (f8d7d77, catenae's pin); CatTools' own sources are built
# without exceptions or RTTI.
include(FetchContent)
FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG f8d7d77c06936315286eb55f8de22cd23c188571 # v1.14.0
    SYSTEM)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

include(GoogleTest)
file(GLOB _cattools_tests CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/test_*.cpp")
add_executable(cattools_tests ${_cattools_tests} support/flush_to_zero.cpp)
# catenae's generic harness, which every stage runs (`test_stage_contract.cpp`).
target_include_directories(cattools_tests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}"
                                                  "${PROJECT_SOURCE_DIR}/submodules/catenae/tests/support")
# catenae's numbers are pinned with contraction off; CatTools' are measured the same way.
target_link_libraries(cattools_tests PRIVATE cattools::cattools catenae::trap_handler catenae_contraction
                                             cattools_strict GTest::gtest_main)
gtest_discover_tests(cattools_tests DISCOVERY_MODE PRE_TEST)
