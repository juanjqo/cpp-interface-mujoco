# DQ Robotics does not install a CMake package, and the linker of macOS does not look for it in /usr/local/lib. This file makes the
# target dqrobotics, with its library and its headers. The package of mujoco_stage includes it, for the projects that use it.

if(NOT TARGET dqrobotics)
    # Its default folder, or that of CMAKE_PREFIX_PATH
    find_path(DQROBOTICS_INCLUDE_DIR NAMES dqrobotics/DQ.h PATHS /usr/local /opt/homebrew PATH_SUFFIXES include)
    find_library(DQROBOTICS_LIBRARY NAMES dqrobotics PATHS /usr/local /opt/homebrew PATH_SUFFIXES lib)
    if(NOT DQROBOTICS_INCLUDE_DIR OR NOT DQROBOTICS_LIBRARY)
        message(FATAL_ERROR "DQ Robotics was not found. Build it from https://github.com/dqrobotics/cpp and install it, or give its "
                            "folder with -DCMAKE_PREFIX_PATH=<folder>.")
    endif()
    add_library(dqrobotics UNKNOWN IMPORTED GLOBAL)
    set_target_properties(dqrobotics PROPERTIES
        IMPORTED_LOCATION "${DQROBOTICS_LIBRARY}"
        INTERFACE_INCLUDE_DIRECTORIES "${DQROBOTICS_INCLUDE_DIR}")
endif()
