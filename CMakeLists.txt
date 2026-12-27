#---------------------------------------------------------------------------------------------------
# Build and install (run from the repository root)
#
#   1. Configure (Release is the default; /usr/local is the default install prefix)
#        cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local
#      To build only the library, add: -DDQ_MUJOCO_BUILD_EXAMPLES=OFF -DDQ_MUJOCO_BUILD_TESTS=OFF
#      To skip the robots library (embedded robot models), add: -DDQ_MUJOCO_BUILD_ROBOTS=OFF
#      To skip the UMIRobot, whose model is under the GPL, add: -DDQ_MUJOCO_BUILD_UMIROBOT=OFF
#      To build without the GUI of the viewer (Dear ImGui), add: -DDQ_MUJOCO_BUILD_GUI=OFF
#      To build without the realistic images (Filament, a download of 30 MB), add: -DDQ_MUJOCO_BUILD_FILAMENT=OFF
#
#   2. Build the library, examples and tests
#        cmake --build build -j$(nproc)
#
#   3. (Optional) Run the tests
#        ctest --test-dir build --output-on-failure
#
#   4. Install the library, its header and MuJoCo, then refresh the linker cache
#        sudo cmake --install build
#        sudo ldconfig
#
# Without sudo: use -DCMAKE_INSTALL_PREFIX=$HOME/opt in step 1, run step 4 as "cmake --install build"
# (no sudo, no ldconfig), and configure other projects with -DCMAKE_PREFIX_PATH=$HOME/opt.
#
# Then, in another CMake project:
#   find_package(dqrobotics-interface-mujoco REQUIRED)
#   target_link_libraries(my_app PRIVATE dqrobotics_extensions::interface-mujoco)
# and, to use the generic robot models (e.g., GenericQuadrupedRobot::description()):
#   target_link_libraries(my_app PRIVATE dqrobotics_extensions::interface-mujoco-generic-robots)
# or, to use the UMIRobot (its model is under the GPL-3.0-or-later):
#   target_link_libraries(my_app PRIVATE dqrobotics_extensions::interface-mujoco-umirobot)
# The package also provides dq_mujoco_embed_model(), to embed models in a target. Models of other real
# robots are in cpp-interface-mujoco-robots (https://github.com/juanjqo/cpp-interface-mujoco-robots).
#---------------------------------------------------------------------------------------------------

cmake_minimum_required(VERSION 3.22...3.28)
# https://cmake.org/cmake/help/latest/variable/BUILD_SHARED_LIBS.html
option(BUILD_SHARED_LIBS "Build using shared libraries" ON)

if(WIN32 AND NOT DEFINED CMAKE_TOOLCHAIN_FILE AND EXISTS C:/vcpkg/scripts/buildsystems/vcpkg.cmake)
    set(CMAKE_TOOLCHAIN_FILE C:/vcpkg/scripts/buildsystems/vcpkg.cmake)
endif()

project(dqrobotics-interface-mujoco
        VERSION 1.15.3
        DESCRIPTION "A C++ toolkit for MuJoCo: scenes, real-time robot simulation, GUI, visualization and recording"
        HOMEPAGE_URL "https://github.com/juanjqo/cpp-interface-mujoco"
        LANGUAGES CXX)

# The public headers only use C++17, so that the programs that use this library can be in C++17
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# strongly encouraged to enable this globally to avoid conflicts between
# -Wpedantic being enabled and -std=c++20 and -std=gnu++20 for example
# when compiling with PCH enabled
set(CMAKE_CXX_EXTENSIONS OFF)

# Default to an optimized build (-O3 -DNDEBUG) when no build type is given
if(PROJECT_IS_TOP_LEVEL AND NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(DQ_MUJOCO_BUILD_EXAMPLES "Build the examples" ${PROJECT_IS_TOP_LEVEL})
option(DQ_MUJOCO_BUILD_TESTS "Build the tests" ${PROJECT_IS_TOP_LEVEL})
option(DQ_MUJOCO_BUILD_ROBOTS "Build the generic robots library (generic robot models embedded in the library)" ON)
option(DQ_MUJOCO_BUILD_UMIROBOT "Build the library of the UMIRobot, whose model is under the GPL (needs the robots library)" ON)
option(DQ_MUJOCO_BUILD_GUI "Build the GUI of the viewer (Dear ImGui, built into the library)" ON)
# Only where the release of MuJoCo has its library (see cmake/Filament.cmake)
set(FILAMENT_BY_DEFAULT OFF)
if(BUILD_SHARED_LIBS AND ((CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64|aarch64|arm64)$")
                          OR (CMAKE_SYSTEM_NAME STREQUAL "Darwin" AND CMAKE_SYSTEM_PROCESSOR STREQUAL "arm64")))
    set(FILAMENT_BY_DEFAULT ON)
endif()
option(DQ_MUJOCO_BUILD_FILAMENT "Build the images of Filament, a physically based renderer (Linux and macOS)" ${FILAMENT_BY_DEFAULT})
option(DQ_MUJOCO_BUILD_EDITOR "Build the editor of models (needs the GUI)" ${PROJECT_IS_TOP_LEVEL})

include(dependencies.cmake)
include(GNUInstallDirs)

#---------------------------------------------------------------------------------------------------
# Library
#---------------------------------------------------------------------------------------------------
add_library(${PROJECT_NAME}
    src/dqrobotics_extensions/interfaces/mujoco/DQ_MujocoInterface.cpp
    src/dqrobotics_extensions/interfaces/mujoco/DQ_MujocoSceneBuilder.cpp
    src/dqrobotics_extensions/interfaces/mujoco/DQ_MujocoCameras.cpp
    src/dqrobotics_extensions/interfaces/mujoco/DQ_MujocoCapture.cpp
    src/dqrobotics_extensions/interfaces/mujoco/DQ_MujocoCenterOfMass.cpp
    src/dqrobotics_extensions/interfaces/mujoco/DQ_MujocoContacts.cpp
    src/dqrobotics_extensions/interfaces/mujoco/DQ_MujocoDistance.cpp
    src/dqrobotics_extensions/interfaces/mujoco/DQ_MujocoFileHistory.cpp
    src/dqrobotics_extensions/interfaces/mujoco/DQ_MujocoMessages.cpp
    src/dqrobotics_extensions/interfaces/mujoco/DQ_MujocoPreview.cpp
    src/dqrobotics_extensions/interfaces/mujoco/DQ_MujocoRecording.cpp
    src/dqrobotics_extensions/interfaces/mujoco/DQ_MujocoSignals.cpp
    src/dqrobotics_extensions/interfaces/mujoco/DQ_MujocoSupportPolygon.cpp
    src/dqrobotics_extensions/interfaces/mujoco/DQ_MujocoViewMode.cpp
)
add_library(dqrobotics_extensions::interface-mujoco ALIAS ${PROJECT_NAME})
set_target_properties(${PROJECT_NAME} PROPERTIES EXPORT_NAME interface-mujoco)

target_include_directories(${PROJECT_NAME} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)

# The public header only exposes DQ Robotics (and Eigen through it).
# MuJoCo, sas, GLFW and OpenGL are implementation details.
target_link_libraries(${PROJECT_NAME}
    PUBLIC
    dqrobotics
    Eigen3::Eigen
    PRIVATE
    mujoco::mujoco
    marinholab::sas::core
    ${TOOL_LIBS}
)

# get_version(), the title of the window and the About window of the GUI
target_compile_definitions(${PROJECT_NAME} PRIVATE DQ_MUJOCO_VERSION="${PROJECT_VERSION}")
# The recordings (.mjrec) say which version wrote them, and its commit
set(DQ_MUJOCO_COMMIT_DIR ${CMAKE_CURRENT_BINARY_DIR}/generated)
add_custom_target(dq_mujoco_commit
    COMMAND ${CMAKE_COMMAND} -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR} -DFILE=${DQ_MUJOCO_COMMIT_DIR}/dq_mujoco_commit.h
            -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/GitCommit.cmake
    BYPRODUCTS ${DQ_MUJOCO_COMMIT_DIR}/dq_mujoco_commit.h
    VERBATIM
)
add_dependencies(${PROJECT_NAME} dq_mujoco_commit)
target_include_directories(${PROJECT_NAME} PRIVATE $<BUILD_INTERFACE:${DQ_MUJOCO_COMMIT_DIR}>)
if(DQ_MUJOCO_HAS_EGL)
    target_compile_definitions(${PROJECT_NAME} PRIVATE DQ_MUJOCO_HAS_EGL)
endif()

# embed_as_array(<file> <name> <description>) writes generated/<name>.cpp, with the bytes of the file in
# the array <name> and their number in <name>_size
function(embed_as_array file name description)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${file})
    file(READ ${file} hex HEX)
    string(REPEAT "[0-9a-f]" 32 line_pattern)  # 16 bytes per line
    string(REGEX REPLACE "(${line_pattern})" "\\1\n" hex "${hex}")
    string(REGEX REPLACE "([0-9a-f][0-9a-f])" "0x\\1," hex "${hex}")
    file(SIZE ${file} size)
    file(CONFIGURE OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/generated/${name}.cpp
         CONTENT "// Generated by CMakeLists.txt from ${description}\nextern const unsigned char ${name}[];\nextern const unsigned int ${name}_size;\nconst unsigned char ${name}[] = {\n${hex}};\nconst unsigned int ${name}_size = ${size};\n"
         @ONLY)
endfunction()

# The logo: the icon of the window, and in the About window of the GUI (see tools/embed-logo.sh)
embed_as_array(${CMAKE_CURRENT_SOURCE_DIR}/resources/logo_192.rgba dq_mujoco_logo "resources/logo_192.rgba")
embed_as_array(${CMAKE_CURRENT_SOURCE_DIR}/resources/logo_32.rgba dq_mujoco_logo_small "resources/logo_32.rgba")
set(LOGO_SOURCES
    src/dqrobotics_extensions/interfaces/mujoco/DQ_MujocoLogo.cpp
    ${CMAKE_CURRENT_BINARY_DIR}/generated/dq_mujoco_logo.cpp
    ${CMAKE_CURRENT_BINARY_DIR}/generated/dq_mujoco_logo_small.cpp
)
target_sources(${PROJECT_NAME} PRIVATE ${LOGO_SOURCES})
if(NOT WIN32)
    set_source_files_properties(${LOGO_SOURCES} PROPERTIES COMPILE_OPTIONS "-fvisibility=hidden")
endif()

# The objects of DQ_MujocoSceneBuilder::add_asset(): each one is an MJCF file of the folder assets, with a body named object.
# They are all embedded together, since they share their textures (made by tools/laboratory)
include(cmake/DQMujocoEmbedModel.cmake)
file(GLOB LIBRARY_ASSETS RELATIVE ${CMAKE_CURRENT_SOURCE_DIR}/assets CONFIGURE_DEPENDS assets/*.xml assets/files/*)
list(REMOVE_ITEM LIBRARY_ASSETS beaker.xml)
dq_mujoco_embed_model(${PROJECT_NAME}
    FUNCTION  library_assets
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/assets
    MAIN      beaker.xml  # any of them
    ASSETS    ${LIBRARY_ASSETS}
)

# LodePNG writes the screenshots. MuJoCo, which downloads it, does not export it: it is built into this library too
FetchContent_GetProperties(lodepng)
target_sources(${PROJECT_NAME} PRIVATE ${lodepng_SOURCE_DIR}/lodepng.cpp)
target_include_directories(${PROJECT_NAME} PRIVATE $<BUILD_INTERFACE:${lodepng_SOURCE_DIR}>)
if(NOT WIN32)
    set_source_files_properties(${lodepng_SOURCE_DIR}/lodepng.cpp PROPERTIES COMPILE_OPTIONS "-fvisibility=hidden;-w")
endif()

# GUI of the viewer (set_gui_enabled()). Dear ImGui, ImGuizmo, ImOGuizmo and ImPlot are implementation details, like
# MuJoCo's tinyxml2: their sources are built into this library (a separate static target would have
# to be exported in static builds), and their symbols are hidden, so that the programs that load
# this library and use their own ImGui do not bind to this copy. Each viewer thread has its own
# ImGui, ImGuizmo, ImOGuizmo and ImPlot states (dq_mujoco_imconfig.h, cmake/PatchThreadLocal.cmake).
# Without the GUI, the public API is the same.
if(DQ_MUJOCO_BUILD_GUI)
    set(IMGUI_SOURCES
        ${imgui_SOURCE_DIR}/imgui.cpp
        ${imgui_SOURCE_DIR}/imgui_draw.cpp
        ${imgui_SOURCE_DIR}/imgui_tables.cpp
        ${imgui_SOURCE_DIR}/imgui_widgets.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
        ${imguizmo_SOURCE_DIR}/src/ImGuizmo.cpp
        ${implot_SOURCE_DIR}/implot.cpp
        ${implot_SOURCE_DIR}/implot_items.cpp
    )
    set(GUI_SOURCES
        src/dqrobotics_extensions/interfaces/mujoco/DQ_MujocoGui.cpp
        src/dqrobotics_extensions/interfaces/mujoco/DQ_MujocoOpenUrl.cpp
        ${CMAKE_CURRENT_BINARY_DIR}/generated/dq_mujoco_gui_font.cpp
    )
    # The font of the GUI (Roboto, in ImGui's sources)
    embed_as_array(${imgui_SOURCE_DIR}/misc/fonts/Roboto-Medium.ttf dq_mujoco_gui_font "Roboto-Medium.ttf (Apache-2.0)")

    target_sources(${PROJECT_NAME} PRIVATE ${IMGUI_SOURCES} ${GUI_SOURCES})
    if(NOT WIN32)
        set_source_files_properties(${IMGUI_SOURCES} PROPERTIES COMPILE_OPTIONS "-fvisibility=hidden;-w")
        set_source_files_properties(${GUI_SOURCES} PROPERTIES COMPILE_OPTIONS "-fvisibility=hidden")
    endif()
    target_include_directories(${PROJECT_NAME} PRIVATE
        $<BUILD_INTERFACE:${imgui_SOURCE_DIR}>
        $<BUILD_INTERFACE:${imgui_SOURCE_DIR}/backends>
        $<BUILD_INTERFACE:${imguizmo_SOURCE_DIR}/src>
        $<BUILD_INTERFACE:${imoguizmo_SOURCE_DIR}>
        $<BUILD_INTERFACE:${implot_SOURCE_DIR}>
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src/dqrobotics_extensions/interfaces/mujoco>
    )
    target_compile_definitions(${PROJECT_NAME} PRIVATE
        DQ_MUJOCO_HAS_GUI
        IMGUI_USER_CONFIG="dq_mujoco_imconfig.h"
        "IMPLOT_CUSTOM_NUMERIC_TYPES=(double)"  # the only type used here: it compiles faster
    )
endif()

# Images rendered with Filament (set_image_renderer()). Without it, the public API is the same.
if(DQ_MUJOCO_BUILD_FILAMENT)
    include(cmake/Filament.cmake)
    target_sources(${PROJECT_NAME} PRIVATE $<TARGET_OBJECTS:dq_mujoco_filament>)
    target_compile_definitions(${PROJECT_NAME} PRIVATE DQ_MUJOCO_HAS_FILAMENT)
    target_link_libraries(${PROJECT_NAME} PRIVATE $<BUILD_INTERFACE:${FILAMENT_LIBRARY}> ${CMAKE_DL_LIBS})
    install(FILES ${FILAMENT_LIBRARY} DESTINATION ${CMAKE_INSTALL_LIBDIR}/${FILAMENT_LIBRARY_DIR})
    install(FILES ${FILAMENT_ASSETS} DESTINATION ${CMAKE_INSTALL_LIBDIR}/${FILAMENT_LIBRARY_DIR}/assets)
    install(FILES ${FILAMENT_MATH_DIR}/LICENSE DESTINATION ${CMAKE_INSTALL_DOCDIR}/third_party/filament)
    install(FILES ${FILAMENT_RELEASE_DIR}/THIRD_PARTY_NOTICES DESTINATION ${CMAKE_INSTALL_DOCDIR}/third_party/filament)
    if(APPLE)
        target_link_libraries(${PROJECT_NAME} PRIVATE "-framework CoreGraphics")
        set_property(TARGET ${PROJECT_NAME} APPEND PROPERTY BUILD_RPATH ${FILAMENT_BUILD_DIR})
    endif()
endif()

# Find the MuJoCo library installed next to this one
if(APPLE AND DQ_MUJOCO_BUILD_FILAMENT)
    set_target_properties(${PROJECT_NAME} PROPERTIES INSTALL_RPATH "@loader_path;@loader_path/${FILAMENT_LIBRARY_DIR}")
elseif(APPLE)
    set_target_properties(${PROJECT_NAME} PROPERTIES INSTALL_RPATH "@loader_path")
elseif(DQ_MUJOCO_BUILD_FILAMENT)
    set_target_properties(${PROJECT_NAME} PROPERTIES INSTALL_RPATH "$ORIGIN:$ORIGIN/${FILAMENT_LIBRARY_DIR}")
elseif(UNIX)
    set_target_properties(${PROJECT_NAME} PROPERTIES INSTALL_RPATH "$ORIGIN")
endif()

#---------------------------------------------------------------------------------------------------
# Install: provides find_package(dqrobotics-interface-mujoco) and the target dqrobotics_extensions::interface-mujoco
#---------------------------------------------------------------------------------------------------
include(CMakePackageConfigHelpers)
set(CONFIG_INSTALL_DIR ${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME}
    EXPORT ${PROJECT_NAME}Targets
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

# The licenses, with the documentation: this library's (LICENSE, the LGPL-3.0, and COPYING, the GPL-3.0
# that it supplements), and those of MuJoCo (Apache-2.0), which is installed with this library, and
# of the libraries built into it. Licenses of sources that were not fetched (e.g., a MuJoCo found on
# the system) are skipped.
install(FILES LICENSE COPYING DESTINATION ${CMAKE_INSTALL_DOCDIR})
set(BUNDLED_LICENSES  # <fetched dependency> <its license file>
    mujoco          LICENSE
    ccd             BSD-LICENSE
    lodepng         LICENSE
    marchingcubecpp README.md      # public domain or MIT, as stated in its README
    miniz           LICENSE
    qhull           COPYING.txt
    tinyobjloader   LICENSE
    tinyxml2        LICENSE.txt
    imgui           LICENSE.txt
    imguizmo        LICENSE
    imoguizmo       LICENSE
    implot          LICENSE)
while(BUNDLED_LICENSES)
    list(POP_FRONT BUNDLED_LICENSES dependency license_file)
    FetchContent_GetProperties(${dependency} SOURCE_DIR source_dir)
    if(source_dir AND EXISTS ${source_dir}/${license_file})
        install(FILES ${source_dir}/${license_file} DESTINATION ${CMAKE_INSTALL_DOCDIR}/third_party/${dependency})
    endif()
endwhile()
# The font of the GUI (Roboto, from ImGui's sources) is embedded in the library
if(DQ_MUJOCO_BUILD_GUI)
    install(FILES cmake/third_party/roboto/NOTICE DESTINATION ${CMAKE_INSTALL_DOCDIR}/third_party/roboto)
endif()

# The icon of the windows in the docks of Linux desktops
if(UNIX AND NOT APPLE)
    install(FILES resources/cpp-interface-mujoco.desktop DESTINATION ${CMAKE_INSTALL_DATADIR}/applications)
    install(FILES docs/images/logo.svg DESTINATION ${CMAKE_INSTALL_DATADIR}/icons/hicolor/scalable/apps
            RENAME cpp-interface-mujoco.svg)
endif()

# Generic robots library: dqrobotics_extensions::interface-mujoco-generic-robots (same export set)
if(DQ_MUJOCO_BUILD_ROBOTS)
    add_subdirectory(robots)
endif()

install(EXPORT ${PROJECT_NAME}Targets
    NAMESPACE dqrobotics_extensions::
    DESTINATION ${CONFIG_INSTALL_DIR}
)

configure_package_config_file(
    cmake/${PROJECT_NAME}Config.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}Config.cmake
    INSTALL_DESTINATION ${CONFIG_INSTALL_DIR}
)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}ConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)
# The package also provides dq_mujoco_embed_model(), to embed models in other libraries (e.g., the
# robots of cpp-interface-mujoco-robots) and programs
install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}Config.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}ConfigVersion.cmake
    cmake/DQMujocoEmbedModel.cmake
    DESTINATION ${CONFIG_INSTALL_DIR}
)

#---------------------------------------------------------------------------------------------------
# Examples and tests
#---------------------------------------------------------------------------------------------------
# The editor of models: mujoco_editor [model.xml]
if(DQ_MUJOCO_BUILD_EDITOR AND DQ_MUJOCO_BUILD_GUI)
    add_executable(mujoco_editor apps/mujoco_editor.cpp)
    target_link_libraries(mujoco_editor PRIVATE ${PROJECT_NAME})
    # Finds the library when both are installed
    file(RELATIVE_PATH LIBRARY_FROM_BIN ${CMAKE_INSTALL_FULL_BINDIR} ${CMAKE_INSTALL_FULL_LIBDIR})
    if(APPLE)
        set_target_properties(mujoco_editor PROPERTIES INSTALL_RPATH "@loader_path/${LIBRARY_FROM_BIN}")
    elseif(UNIX)
        set_target_properties(mujoco_editor PROPERTIES INSTALL_RPATH "$ORIGIN/${LIBRARY_FROM_BIN}")
    endif()
    install(TARGETS mujoco_editor RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

if(DQ_MUJOCO_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

if(DQ_MUJOCO_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
