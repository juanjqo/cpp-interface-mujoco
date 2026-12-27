# Takes Filament from the release of MuJoCo for macOS, a disk image. Included by Filament.cmake.
#
# The library is made for mujoco.framework, and here it must use the libmujoco of this build, which is not a framework: the
# paths that it has inside are changed, and it is signed again (ad hoc), since Apple silicon does not load a library whose
# signature does not match.
#
# Input: FILAMENT_URL (without the extension), FILAMENT_HASH and FILAMENT_BUILD_DIR. It sets FILAMENT_RELEASE_DIR to a folder
# with assets/ and THIRD_PARTY_NOTICES, and creates ${FILAMENT_BUILD_DIR}/libmujoco_filament.dylib.

function(filament_run)
    execute_process(COMMAND ${ARGN} RESULT_VARIABLE result OUTPUT_VARIABLE output ERROR_VARIABLE output)
    if(NOT result EQUAL 0)
        list(JOIN ARGN " " command)
        message(FATAL_ERROR "MUJOCO_STAGE_BUILD_FILAMENT: \"${command}\" failed:\n${output}")
    endif()
endfunction()

set(FILAMENT_EXTRACTED_DIR ${CMAKE_BINARY_DIR}/_deps/mujoco_release-extracted)
if(NOT EXISTS ${FILAMENT_EXTRACTED_DIR}/${FILAMENT_HASH})  # only the first time
    set(FILAMENT_IMAGE ${CMAKE_BINARY_DIR}/_deps/mujoco_release.dmg)
    message(STATUS "Downloading ${FILAMENT_URL}.dmg")
    file(DOWNLOAD ${FILAMENT_URL}.dmg ${FILAMENT_IMAGE} EXPECTED_HASH SHA256=${FILAMENT_HASH})
    set(FILAMENT_MOUNT_DIR ${CMAKE_BINARY_DIR}/_deps/mujoco_release-mount)
    file(MAKE_DIRECTORY ${FILAMENT_MOUNT_DIR})
    file(REMOVE_RECURSE ${FILAMENT_EXTRACTED_DIR})
    filament_run(hdiutil attach ${FILAMENT_IMAGE} -readonly -nobrowse -noautoopen -mountpoint ${FILAMENT_MOUNT_DIR})
    set(FILAMENT_FRAMEWORK ${FILAMENT_MOUNT_DIR}/mujoco.framework/Versions/A)
    # Without stopping if they fail, to eject the image in any case
    execute_process(
        COMMAND ${CMAKE_COMMAND} -E copy_directory ${FILAMENT_FRAMEWORK}/Resources/assets ${FILAMENT_EXTRACTED_DIR}/assets
        RESULT_VARIABLE FILAMENT_ASSETS_RESULT)
    execute_process(
        COMMAND ${CMAKE_COMMAND} -E copy ${FILAMENT_FRAMEWORK}/libmujoco_filament.dylib
                ${FILAMENT_MOUNT_DIR}/THIRD_PARTY_NOTICES ${FILAMENT_EXTRACTED_DIR}
        RESULT_VARIABLE FILAMENT_COPY_RESULT)
    execute_process(COMMAND hdiutil detach ${FILAMENT_MOUNT_DIR} -force OUTPUT_QUIET)
    if(NOT FILAMENT_ASSETS_RESULT EQUAL 0 OR NOT FILAMENT_COPY_RESULT EQUAL 0)
        message(FATAL_ERROR "MUJOCO_STAGE_BUILD_FILAMENT: ${FILAMENT_IMAGE} does not have the files expected.")
    endif()

    set(FILAMENT_DYLIB ${FILAMENT_EXTRACTED_DIR}/libmujoco_filament.dylib)
    filament_run(chmod u+w ${FILAMENT_DYLIB})
    filament_run(install_name_tool
        -id @rpath/libmujoco_filament.dylib
        -change @rpath/mujoco.framework/Versions/A/libmujoco.${MUJOCO_VERSION}.dylib @rpath/libmujoco.${MUJOCO_VERSION}.dylib
        -rpath @loader_path/../../.. @loader_path/..  # libmujoco is in the folder above
        ${FILAMENT_DYLIB})
    filament_run(codesign --force --sign - ${FILAMENT_DYLIB})
    file(TOUCH ${FILAMENT_EXTRACTED_DIR}/${FILAMENT_HASH})
endif()
set(FILAMENT_RELEASE_DIR ${FILAMENT_EXTRACTED_DIR})
file(COPY ${FILAMENT_RELEASE_DIR}/libmujoco_filament.dylib DESTINATION ${FILAMENT_BUILD_DIR})
