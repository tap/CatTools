# Copyright 2026 Timothy Place
#
# Runs a table generator and fails when the committed header is not what it writes now, so the
# constants cannot drift from the designer.
#
#   cmake -DGENERATOR=exe -DCOMMITTED=include/cattools/support/oversampling_tables.h -DWORK=dir
#         -P check_tables.cmake
get_filename_component(_name "${COMMITTED}" NAME)
execute_process(COMMAND "${GENERATOR}" "${WORK}/${_name}" RESULT_VARIABLE ran)
if(NOT ran EQUAL 0)
    message(FATAL_ERROR "the generator failed (${ran})")
endif()
execute_process(COMMAND "${CMAKE_COMMAND}" -E compare_files --ignore-eol "${WORK}/${_name}" "${COMMITTED}"
                RESULT_VARIABLE differs)
if(NOT differs EQUAL 0)
    message(FATAL_ERROR "${COMMITTED} is not what the generator writes now; regenerate it:\n"
                        "  ${GENERATOR} ${COMMITTED}")
endif()
message(STATUS "${_name} is what the generator writes")
