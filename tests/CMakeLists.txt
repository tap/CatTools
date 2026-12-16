# Copyright 2026 Timothy Place
#
# CatTools' battery: one image that catenae's test support makes (catenae_add_test_image, from
# cmake/catenae_testing.cmake), over catenae's generic harness, which every stage runs
# (`test_stage_contract.cpp`), and its check trap, GoogleTest at the commit catenae pins.
file(GLOB _cattools_tests CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/test_*.cpp")
catenae_add_test_image(cattools_tests SOURCES ${_cattools_tests} support/flush_to_zero.cpp)
target_include_directories(cattools_tests PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(cattools_tests PRIVATE cattools::cattools cattools_strict)
