# Copyright 2026 Timothy Place
#
# The render tools: the TR-808 voices, the TB-303 voice and the ladders, the distortions, the
# spectral objects, the envelope driving the amplifier, the envelope filter, the Ondes Martenot
# through its diffuseurs, the step sequencers, the oscillator, the stutter, the scrub and the loop bank, to WAV files, `samples/`'s
# source. Run by CTest into the build tree, so they are built and run on every leg.
foreach(_tool tr808 acid drive spectral envelopes autowah ondes step_seq vco tape)
    add_executable(cattools_render_${_tool} render_${_tool}.cpp "${PROJECT_SOURCE_DIR}/tests/support/flush_to_zero.cpp")
    target_include_directories(cattools_render_${_tool} PRIVATE "${PROJECT_SOURCE_DIR}/tests")
    target_link_libraries(cattools_render_${_tool} PRIVATE cattools::cattools catenae::trap_handler cattools_strict)
    # The tools write files with the standard library's fopen, which MSVC calls unsafe.
    if(MSVC)
        target_compile_definitions(cattools_render_${_tool} PRIVATE _CRT_SECURE_NO_WARNINGS)
    endif()
endforeach()
add_test(NAME tools.RenderTr808 COMMAND cattools_render_tr808 "${CMAKE_CURRENT_BINARY_DIR}")
add_test(NAME tools.RenderAcid COMMAND cattools_render_acid "${CMAKE_CURRENT_BINARY_DIR}")
add_test(NAME tools.RenderDrive COMMAND cattools_render_drive "${CMAKE_CURRENT_BINARY_DIR}")
add_test(NAME tools.RenderSpectral COMMAND cattools_render_spectral "${CMAKE_CURRENT_BINARY_DIR}")
add_test(NAME tools.RenderEnvelopes COMMAND cattools_render_envelopes "${CMAKE_CURRENT_BINARY_DIR}")
add_test(NAME tools.RenderAutowah COMMAND cattools_render_autowah "${CMAKE_CURRENT_BINARY_DIR}")
add_test(NAME tools.RenderOndes COMMAND cattools_render_ondes "${CMAKE_CURRENT_BINARY_DIR}")
add_test(NAME tools.RenderStepSeq COMMAND cattools_render_step_seq "${CMAKE_CURRENT_BINARY_DIR}")
add_test(NAME tools.RenderVco COMMAND cattools_render_vco "${CMAKE_CURRENT_BINARY_DIR}")
add_test(NAME tools.RenderTape COMMAND cattools_render_tape "${CMAKE_CURRENT_BINARY_DIR}")

# The oversamplers' low-passes are constants this generator writes from catenae's designer; the
# check fails when the committed header is not what it writes now. As catenae's own generators, it
# is built and checked where the header was written, a Linux host with glibc: another libm may
# round the designer's tangent otherwise.
if(NOT CMAKE_CROSSCOMPILING AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_executable(cattools_oversampling_tables oversampling_tables.cpp)
    target_link_libraries(cattools_oversampling_tables PRIVATE catenae::catenae catenae::trap_handler
                                                               catenae_contraction cattools_strict)
    add_test(NAME tools.OversamplingTablesAreTheGeneratorsOutput
             COMMAND "${CMAKE_COMMAND}" -DGENERATOR=$<TARGET_FILE:cattools_oversampling_tables>
                     "-DCOMMITTED=${PROJECT_SOURCE_DIR}/include/cattools/support/oversampling_tables.h"
                     "-DWORK=${CMAKE_CURRENT_BINARY_DIR}" -P "${CMAKE_CURRENT_SOURCE_DIR}/check_tables.cmake")
endif()
