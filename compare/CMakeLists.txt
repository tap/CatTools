# Copyright 2026 Timothy Place
#
# The comparison with TapTools' own kernels, sample for sample, where CATTOOLS_TAPTOOLS names a
# TapTools checkout (and CATTOOLS_DSPTAP a DspTap one, where its submodule is not initialised): at
# C++20, which TapTools needs, and with contraction off, as catenae's numbers are pinned.
if(NOT EXISTS "${CATTOOLS_TAPTOOLS}/include/taptools/svf.h")
    message(FATAL_ERROR "CATTOOLS_TAPTOOLS: no include/taptools/svf.h under ${CATTOOLS_TAPTOOLS}")
endif()
set(_cattools_dsptap "${CATTOOLS_TAPTOOLS}/submodules/dsptap")
if(CATTOOLS_DSPTAP)
    set(_cattools_dsptap "${CATTOOLS_DSPTAP}")
endif()
if(NOT EXISTS "${_cattools_dsptap}/include/tap/dsp")
    message(FATAL_ERROR "No DspTap under ${_cattools_dsptap}: initialise TapTools' submodule or set CATTOOLS_DSPTAP")
endif()

add_executable(cattools_compare compare_with_taptools.cpp svf.cpp tr808.cpp ladders.cpp tb303.cpp distortions.cpp spectral.cpp envelopes.cpp autowah.cpp ondes.cpp step_seq.cpp vco.cpp buffers.cpp tapes.cpp delays.cpp tapecho.cpp)
target_link_libraries(cattools_compare PRIVATE cattools::cattools catenae::trap_handler catenae::contraction)
target_include_directories(cattools_compare SYSTEM PRIVATE "${CATTOOLS_TAPTOOLS}/include" "${_cattools_dsptap}/include")
set_target_properties(cattools_compare PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON)
add_test(NAME compare.TheObjectsAreTapToolsKernels COMMAND cattools_compare)
set_tests_properties(compare.TheObjectsAreTapToolsKernels PROPERTIES
    LABELS compare PASS_REGULAR_EXPRESSION "CATTOOLS_COMPARE scenarios_failing=0" TIMEOUT 300)
