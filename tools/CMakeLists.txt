# Copyright 2026 Timothy Place
#
# render_tr808: the TR-808 voices to WAV files, `samples/`'s source. Run by CTest into the build
# tree, so it is built and run on every leg.
add_executable(cattools_render_tr808 render_tr808.cpp "${PROJECT_SOURCE_DIR}/tests/support/flush_to_zero.cpp")
target_include_directories(cattools_render_tr808 PRIVATE "${PROJECT_SOURCE_DIR}/tests")
target_link_libraries(cattools_render_tr808 PRIVATE cattools::cattools catenae::trap_handler catenae_contraction cattools_strict)
add_test(NAME tools.RenderTr808 COMMAND cattools_render_tr808 "${CMAKE_CURRENT_BINARY_DIR}")
