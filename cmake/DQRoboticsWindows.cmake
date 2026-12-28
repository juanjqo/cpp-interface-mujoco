# DQ Robotics does not install a CMake package. On Linux and macOS its library is where the linker finds it. On Windows, this file
# makes the target dqrobotics, with its library, its DLL and its headers, and the same one with the name that sas_cpp uses,
# dqrobotics::dqrobotics. The package of mujoco_stage includes it too.

# Its default folder, or that of CMAKE_PREFIX_PATH. sas_cpp uses the same variables
set(DQROBOTICS_PATHS "$ENV{ProgramFiles}/dqrobotics" "$ENV{ProgramFiles} (x86)/dqrobotics")
find_path(DQROBOTICS_INCLUDE_DIR NAMES dqrobotics/DQ.h PATHS ${DQROBOTICS_PATHS} PATH_SUFFIXES include)
find_library(DQROBOTICS_LIBRARY NAMES dqrobotics PATHS ${DQROBOTICS_PATHS} PATH_SUFFIXES lib)
if(NOT DQROBOTICS_INCLUDE_DIR OR NOT DQROBOTICS_LIBRARY)
    message(FATAL_ERROR "DQ Robotics was not found. Build it from https://github.com/dqrobotics/cpp and install it, or give its "
                        "folder with -DCMAKE_PREFIX_PATH=<folder>.")
endif()
get_filename_component(DQROBOTICS_ROOT "${DQROBOTICS_LIBRARY}" DIRECTORY)
get_filename_component(DQROBOTICS_ROOT "${DQROBOTICS_ROOT}" DIRECTORY)
find_file(DQROBOTICS_DLL NAMES dqrobotics.dll PATHS "${DQROBOTICS_ROOT}/bin" NO_DEFAULT_PATH)
if(NOT DQROBOTICS_DLL)
    message(FATAL_ERROR "${DQROBOTICS_ROOT}/bin/dqrobotics.dll was not found: DQ Robotics has to be a DLL.")
endif()

foreach(name IN ITEMS dqrobotics dqrobotics::dqrobotics)
    if(NOT TARGET ${name})
        add_library(${name} SHARED IMPORTED GLOBAL)
        set_target_properties(${name} PROPERTIES
            IMPORTED_LOCATION "${DQROBOTICS_DLL}"
            IMPORTED_IMPLIB "${DQROBOTICS_LIBRARY}"
            INTERFACE_INCLUDE_DIRECTORIES "${DQROBOTICS_INCLUDE_DIR}"
            INTERFACE_COMPILE_DEFINITIONS _USE_MATH_DEFINES)  # M_PI
    endif()
endforeach()
