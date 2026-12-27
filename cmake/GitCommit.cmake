# Writes the header FILE with MUJOCO_STAGE_COMMIT, the commit of the sources in SOURCE_DIR: empty if they do not come from a
# clone of the repository, and with "-dirty" if some file has changes. It is a script (cmake -P) that runs in each build,
# and the header only changes if the commit does.
set(commit "")
find_program(GIT_EXECUTABLE git)
if(GIT_EXECUTABLE)
    execute_process(COMMAND ${GIT_EXECUTABLE} rev-parse --show-toplevel WORKING_DIRECTORY ${SOURCE_DIR}
                    OUTPUT_VARIABLE root OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    # A copy of the sources can be inside another repository
    if(root)
        file(REAL_PATH "${root}" root)
        file(REAL_PATH "${SOURCE_DIR}" source)
        if(root STREQUAL source)
            execute_process(COMMAND ${GIT_EXECUTABLE} --no-optional-locks describe --always --dirty --abbrev=12 --exclude=*
                            WORKING_DIRECTORY ${SOURCE_DIR}
                            OUTPUT_VARIABLE commit OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
        endif()
    endif()
endif()
set(content "#define MUJOCO_STAGE_COMMIT \"${commit}\"\n")
set(previous "")
if(EXISTS "${FILE}")
    file(READ "${FILE}" previous)
endif()
if(NOT content STREQUAL previous)
    file(WRITE "${FILE}" "${content}")
endif()
