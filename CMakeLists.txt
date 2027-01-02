#---------------------------------------------------------------------------------------------------
# Build and install (run from the repository root): ./install.sh, or its steps
#
#   1. Configure (Release is the default; /usr/local is the default install prefix)
#        cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local
#      To build only the library, add: -DMUJOCO_STAGE_BUILD_EXAMPLES=OFF -DMUJOCO_STAGE_BUILD_TESTS=OFF
#      To skip the robots library (embedded robot models), add: -DMUJOCO_STAGE_BUILD_ROBOTS=OFF
#      To build without the realistic images (Filament, a download of 30 MB), add: -DMUJOCO_STAGE_BUILD_FILAMENT=OFF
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
#   find_package(mujoco_stage REQUIRED)
#   target_link_libraries(my_app PRIVATE mujoco_stage::mujoco_stage)
# It has the library (mujoco_stage::core) and the generic robots (mujoco_stage::generic_robots, e.g., GenericQuadrupedRobot::description()).
# The package also provides mujoco_stage_embed_model(), to embed models in a target. Models of other real
# robots are in mujoco_stage_robots (https://github.com/juanjqo/mujoco_stage_robots).
#---------------------------------------------------------------------------------------------------

cmake_minimum_required(VERSION 3.22...3.28)
# https://cmake.org/cmake/help/latest/variable/BUILD_SHARED_LIBS.html
option(BUILD_SHARED_LIBS "Build using shared libraries" ON)

if(WIN32 AND NOT DEFINED CMAKE_TOOLCHAIN_FILE AND EXISTS C:/vcpkg/scripts/buildsystems/vcpkg.cmake)
    set(CMAKE_TOOLCHAIN_FILE C:/vcpkg/scripts/buildsystems/vcpkg.cmake)
endif()

project(mujoco_stage
        VERSION 2.53.13
        DESCRIPTION "A C++ toolkit for MuJoCo: scenes, real-time robot simulation, GUI, visualization and recording"
        HOMEPAGE_URL "https://github.com/juanjqo/mujoco_stage"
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

option(MUJOCO_STAGE_BUILD_EXAMPLES "Build the examples" ${PROJECT_IS_TOP_LEVEL})
option(MUJOCO_STAGE_BUILD_TESTS "Build the tests" ${PROJECT_IS_TOP_LEVEL})
option(MUJOCO_STAGE_BUILD_ROBOTS "Build the generic robots library (generic robot models embedded in the library)" ON)
# Only where the release of MuJoCo has its library (see cmake/Filament.cmake)
set(FILAMENT_BY_DEFAULT OFF)
if(BUILD_SHARED_LIBS AND ((CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64|aarch64|arm64)$")
                          OR (CMAKE_SYSTEM_NAME STREQUAL "Darwin" AND CMAKE_SYSTEM_PROCESSOR STREQUAL "arm64")))
    set(FILAMENT_BY_DEFAULT ON)
endif()
option(MUJOCO_STAGE_BUILD_FILAMENT "Build the images of Filament, a physically based renderer (Linux and macOS)" ${FILAMENT_BY_DEFAULT})
option(MUJOCO_STAGE_BUILD_EDITOR "Build the editor of models" ${PROJECT_IS_TOP_LEVEL})

include(dependencies.cmake)
include(GNUInstallDirs)

#---------------------------------------------------------------------------------------------------
# Library
#---------------------------------------------------------------------------------------------------
add_library(${PROJECT_NAME}
    src/Assistant.cpp
    src/BodyLayers.cpp
    src/SceneTexts.cpp
    src/SceneDrawings.cpp
    src/Simulator.cpp
    src/SceneBuilder.cpp
    src/Cameras.cpp
    src/Capture.cpp
    src/CenterOfMass.cpp
    src/Contacts.cpp
    src/ContextUse.cpp
    src/Distance.cpp
    src/FileHistory.cpp
    src/LibraryFolder.cpp
    src/Messages.cpp
    src/MoveGuide.cpp
    src/MujocoPlugins.cpp
    src/FitView.cpp
    src/ScaleObject.cpp
    src/ScreenCaptions.cpp
    src/ScreenFont.cpp
    src/SelectionBox.cpp
    src/SiteFrames.cpp
    src/CutMesh.cpp
    src/CutObject.cpp
    src/Ink.cpp
    src/Particles.cpp
    src/Placement.cpp
    src/Plugin.cpp
    src/PluginFile.cpp
    src/PluginList.cpp
    src/PluginItem.cpp
    src/PluginSettings.cpp
    src/Preview.cpp
    src/Recording.cpp
    src/Signals.cpp
    src/SupportPolygon.cpp
    src/TextFont.cpp
    src/Thumbnails.cpp
    src/ViewMode.cpp
)
add_library(mujoco_stage::core ALIAS ${PROJECT_NAME})
set_target_properties(${PROJECT_NAME} PROPERTIES EXPORT_NAME core)
# What the programs link, mujoco_stage::mujoco_stage: the library and, if they are built, the generic robots (see robots/CMakeLists.txt).
add_library(${PROJECT_NAME}_all INTERFACE)
add_library(mujoco_stage::mujoco_stage ALIAS ${PROJECT_NAME}_all)
set_target_properties(${PROJECT_NAME}_all PROPERTIES EXPORT_NAME mujoco_stage)
target_link_libraries(${PROJECT_NAME}_all INTERFACE ${PROJECT_NAME})
if(WIN32)
    # The headers do not say which symbols the DLL exports, so it exports all of them, as on Linux
    set_target_properties(${PROJECT_NAME} PROPERTIES WINDOWS_EXPORT_ALL_SYMBOLS ON)
    add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:dqrobotics> $<TARGET_FILE_DIR:${PROJECT_NAME}>
        VERBATIM)
endif()

target_include_directories(${PROJECT_NAME} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)

# For the programs that use the library, since some compilers use an older C++ by default, e.g., that of macOS
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)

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

# The plugins that come with MuJoCo, which its library does not have. Built into this one, they do not have to be found nor loaded
set(MUJOCO_PLUGIN_SOURCES)
foreach(plugin IN ITEMS actuator/pid sensor/touch_grid sdf/sdf sdf/bolt sdf/bowl sdf/gear sdf/nut sdf/torus)
    list(APPEND MUJOCO_PLUGIN_SOURCES ${mujoco_SOURCE_DIR}/plugin/${plugin}.cc)
endforeach()
target_sources(${PROJECT_NAME} PRIVATE ${MUJOCO_PLUGIN_SOURCES})
set_source_files_properties(src/MujocoPlugins.cpp PROPERTIES INCLUDE_DIRECTORIES ${mujoco_SOURCE_DIR})
if(NOT MSVC)
    set_source_files_properties(${MUJOCO_PLUGIN_SOURCES} PROPERTIES COMPILE_OPTIONS "-fvisibility=hidden;-w")
endif()

# get_version(), the title of the window and the About window of the GUI
# Also of the plugins (Plugin.h), which must be built with the version that loads them: only the last number can be different. So, a
# change of the public headers raises the second one (see tests/public_headers.cmake)
target_compile_definitions(${PROJECT_NAME} PUBLIC MUJOCO_STAGE_VERSION="${PROJECT_VERSION}")
target_link_libraries(${PROJECT_NAME} PRIVATE ${CMAKE_DL_LIBS})  # load_plugin()
if(NOT BUILD_SHARED_LIBS)
    target_compile_definitions(${PROJECT_NAME} PRIVATE MUJOCO_STAGE_IS_STATIC)
endif()
# The recordings (.mjrec) say which version wrote them, and its commit
set(MUJOCO_STAGE_COMMIT_DIR ${CMAKE_CURRENT_BINARY_DIR}/generated)
add_custom_target(mujoco_stage_commit
    COMMAND ${CMAKE_COMMAND} -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR} -DFILE=${MUJOCO_STAGE_COMMIT_DIR}/mujoco_stage_commit.h
            -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/GitCommit.cmake
    BYPRODUCTS ${MUJOCO_STAGE_COMMIT_DIR}/mujoco_stage_commit.h
    VERBATIM
)
add_dependencies(${PROJECT_NAME} mujoco_stage_commit)
target_include_directories(${PROJECT_NAME} PRIVATE $<BUILD_INTERFACE:${MUJOCO_STAGE_COMMIT_DIR}>)
if(MUJOCO_STAGE_HAS_EGL)
    target_compile_definitions(${PROJECT_NAME} PRIVATE MUJOCO_STAGE_HAS_EGL)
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

# The logo: the icon of the window, and in the About window of the GUI (see tools/logo/logo.py)
embed_as_array(${CMAKE_CURRENT_SOURCE_DIR}/resources/logo_192.rgba mujoco_stage_logo "resources/logo_192.rgba")
embed_as_array(${CMAKE_CURRENT_SOURCE_DIR}/resources/logo_96.rgba mujoco_stage_logo_small "resources/logo_96.rgba")
set(LOGO_SOURCES
    src/Logo.cpp
    ${CMAKE_CURRENT_BINARY_DIR}/generated/mujoco_stage_logo.cpp
    ${CMAKE_CURRENT_BINARY_DIR}/generated/mujoco_stage_logo_small.cpp
)
target_sources(${PROJECT_NAME} PRIVATE ${LOGO_SOURCES})
if(NOT WIN32)
    set_source_files_properties(${LOGO_SOURCES} PROPERTIES COMPILE_OPTIONS "-fvisibility=hidden")
endif()

# The letters of the texts of the 3D view, which do not need the GUI (see tools/text_font/text_font.py)
embed_as_array(${CMAKE_CURRENT_SOURCE_DIR}/resources/text_font.bin mujoco_stage_text_font "resources/text_font.bin")
target_sources(${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/generated/mujoco_stage_text_font.cpp)
if(NOT WIN32)
    set_source_files_properties(src/TextFont.cpp ${CMAKE_CURRENT_BINARY_DIR}/generated/mujoco_stage_text_font.cpp
                                PROPERTIES COMPILE_OPTIONS "-fvisibility=hidden")
endif()

# The fonts of the texts on the screen and of the callouts (Simulator::FONT), besides that of the GUI. See cmake/third_party/fonts/NOTICE
foreach(font IN ITEMS condensed:${CMAKE_CURRENT_SOURCE_DIR}/resources/fonts/RobotoCondensed-Bold.ttf
                      serif:${CMAKE_CURRENT_SOURCE_DIR}/resources/fonts/LiberationSerif-Bold.ttf
                      handwritten:${CMAKE_CURRENT_SOURCE_DIR}/resources/fonts/ComicNeue-Bold.otf
                      mono:${imgui_SOURCE_DIR}/misc/fonts/Cousine-Regular.ttf)
    string(REGEX MATCH "^([a-z]+):(.*)$" font "${font}")
    set(font_name mujoco_stage_font_${CMAKE_MATCH_1})
    set(font_file ${CMAKE_MATCH_2})
    get_filename_component(font_description ${font_file} NAME)
    embed_as_array(${font_file} ${font_name} ${font_description})
    target_sources(${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/generated/${font_name}.cpp)
    if(NOT WIN32)
        set_source_files_properties(${CMAKE_CURRENT_BINARY_DIR}/generated/${font_name}.cpp PROPERTIES COMPILE_OPTIONS "-fvisibility=hidden")
    endif()
endforeach()

# The objects of SceneBuilder::add_asset(): each one is an MJCF file of the folder assets, with a body named object.
# They are all embedded together, since they share their textures (made by tools/laboratory)
include(cmake/MujocoStageEmbedModel.cmake)
file(GLOB LIBRARY_ASSETS RELATIVE ${CMAKE_CURRENT_SOURCE_DIR}/assets CONFIGURE_DEPENDS assets/*.xml assets/files/*)
list(REMOVE_ITEM LIBRARY_ASSETS beaker.xml)
mujoco_stage_embed_model(${PROJECT_NAME}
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
# ImGui, ImGuizmo, ImOGuizmo and ImPlot states (mujoco_stage_imconfig.h, cmake/PatchThreadLocal.cmake).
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
    src/Gui.cpp
    src/OpenUrl.cpp
    ${CMAKE_CURRENT_BINARY_DIR}/generated/mujoco_stage_gui_font.cpp
    ${CMAKE_CURRENT_BINARY_DIR}/generated/mujoco_stage_assistant.cpp
)
# The font of the GUI (Roboto, in ImGui's sources)
embed_as_array(${imgui_SOURCE_DIR}/misc/fonts/Roboto-Medium.ttf mujoco_stage_gui_font "Roboto-Medium.ttf (Apache-2.0)")
# The assistant of the GUI (see tools/assistant/assistant.py)
embed_as_array(${CMAKE_CURRENT_SOURCE_DIR}/resources/assistant.rgba mujoco_stage_assistant "resources/assistant.rgba")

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
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
)
target_compile_definitions(${PROJECT_NAME} PRIVATE
    IMGUI_USER_CONFIG="mujoco_stage_imconfig.h"
    "IMPLOT_CUSTOM_NUMERIC_TYPES=(double)"  # the only type used here: it compiles faster
)

# Images rendered with Filament (set_image_renderer()). Without it, the public API is the same.
if(MUJOCO_STAGE_BUILD_FILAMENT)
    include(cmake/Filament.cmake)
    target_sources(${PROJECT_NAME} PRIVATE $<TARGET_OBJECTS:mujoco_stage_filament>)
    target_compile_definitions(${PROJECT_NAME} PRIVATE MUJOCO_STAGE_HAS_FILAMENT)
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
if(APPLE AND MUJOCO_STAGE_BUILD_FILAMENT)
    set_target_properties(${PROJECT_NAME} PROPERTIES INSTALL_RPATH "@loader_path;@loader_path/${FILAMENT_LIBRARY_DIR}")
elseif(APPLE)
    set_target_properties(${PROJECT_NAME} PROPERTIES INSTALL_RPATH "@loader_path")
elseif(MUJOCO_STAGE_BUILD_FILAMENT)
    set_target_properties(${PROJECT_NAME} PROPERTIES INSTALL_RPATH "$ORIGIN:$ORIGIN/${FILAMENT_LIBRARY_DIR}")
elseif(UNIX)
    set_target_properties(${PROJECT_NAME} PROPERTIES INSTALL_RPATH "$ORIGIN")
endif()

#---------------------------------------------------------------------------------------------------
# Install: provides find_package(mujoco_stage) and the target mujoco_stage::mujoco_stage
#---------------------------------------------------------------------------------------------------
include(CMakePackageConfigHelpers)
set(CONFIG_INSTALL_DIR ${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_all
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
# The capybaras (CC BY 4.0) of the logo and of the assistant of the GUI are embedded in the library
install(FILES docs/_static/capybaras/LICENSE.txt DESTINATION ${CMAKE_INSTALL_DOCDIR}/third_party/capybaras)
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
# The font of the texts and of the GUI (Roboto, from ImGui's sources) is embedded in the library
install(FILES cmake/third_party/roboto/NOTICE DESTINATION ${CMAKE_INSTALL_DOCDIR}/third_party/roboto)
install(FILES cmake/third_party/fonts/NOTICE DESTINATION ${CMAKE_INSTALL_DOCDIR}/third_party/fonts)

# The icon of the windows in the docks of Linux desktops
if(UNIX AND NOT APPLE)
    install(FILES resources/mujoco_stage.desktop DESTINATION ${CMAKE_INSTALL_DATADIR}/applications)
    install(FILES apps/linux/mujoco_stage.png DESTINATION ${CMAKE_INSTALL_DATADIR}/icons/hicolor/512x512/apps)
endif()

# Generic robots library: mujoco_stage::generic_robots (same export set), which is also in mujoco_stage::mujoco_stage
if(MUJOCO_STAGE_BUILD_ROBOTS)
    add_subdirectory(robots)
endif()

install(EXPORT ${PROJECT_NAME}Targets
    NAMESPACE mujoco_stage::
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
# The package also provides mujoco_stage_embed_model(), to embed models in other libraries (e.g., the
# robots of mujoco_stage_robots) and programs
install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}Config.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}ConfigVersion.cmake
    cmake/MujocoStageEmbedModel.cmake
    cmake/DQRoboticsMacOS.cmake
    cmake/DQRoboticsWindows.cmake
    DESTINATION ${CONFIG_INSTALL_DIR}
)

#---------------------------------------------------------------------------------------------------
# Examples and tests
#---------------------------------------------------------------------------------------------------
# The editor of models: mujoco_stage_editor [model.xml]
if(MUJOCO_STAGE_BUILD_EDITOR)
    add_executable(mujoco_stage_editor apps/mujoco_stage_editor.cpp)
    target_link_libraries(mujoco_stage_editor PRIVATE ${PROJECT_NAME})
    if(MUJOCO_STAGE_BUILD_ROBOTS)  # for its Library panel
        target_link_libraries(mujoco_stage_editor PRIVATE mujoco_stage::generic_robots)
        target_compile_definitions(mujoco_stage_editor PRIVATE HAS_GENERIC_ROBOTS)
    endif()
    # Finds the library when both are installed
    file(RELATIVE_PATH LIBRARY_FROM_BIN ${CMAKE_INSTALL_FULL_BINDIR} ${CMAKE_INSTALL_FULL_LIBDIR})
    if(APPLE)
        set_target_properties(mujoco_stage_editor PROPERTIES INSTALL_RPATH "@loader_path/${LIBRARY_FROM_BIN}")
    elseif(UNIX)
        set_target_properties(mujoco_stage_editor PROPERTIES INSTALL_RPATH "$ORIGIN/${LIBRARY_FROM_BIN}")
    endif()
    install(TARGETS mujoco_stage_editor RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
    include(cmake/EditorApplication.cmake)  # in the menu of applications
endif()

if(MUJOCO_STAGE_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

if(MUJOCO_STAGE_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
