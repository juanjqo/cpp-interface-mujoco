if(UNIX AND NOT APPLE)
    add_compile_options(-Wno-format-truncation)
endif()

include(FetchContent)

if(WIN32)
    # Windows looks for the DLL files in the folder of the program: all of them, and the programs, go to the same one
    if(NOT CMAKE_RUNTIME_OUTPUT_DIRECTORY)
        set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
    endif()
endif()

# Only the MuJoCo library is needed: skip its own tests, samples and simulate app
set(MUJOCO_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(MUJOCO_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(MUJOCO_BUILD_SIMULATE OFF CACHE BOOL "" FORCE)

set(MUJOCO_VERSION "4.2.0")

# Prevent MuJoCo from creating Eigen3::Eigen target
set(MUJOCO_TEST_PYTHON_UTIL OFF CACHE BOOL "Disable Python util to prevent Eigen3 target" FORCE)

FetchContent_Declare(
    mujoco
    URL https://github.com/google-deepmind/mujoco/archive/refs/tags/${MUJOCO_VERSION}.tar.gz
)

FetchContent_MakeAvailable(mujoco)

# MuJoCo links its dependencies (tinyxml2, qhull, ccd, ...) statically into libmujoco.so, and
# tinyxml2 marks its symbols visible: without this, libmujoco.so exports them, and the libraries of
# the same process that use their own tinyxml2 bind to MuJoCo's copy and crash (e.g., Fast DDS, in
# any ROS 2 node). --exclude-libs hides the symbols of the static libraries (those of MuJoCo itself
# are not in them, so they stay exported), but the linker ignores it for objects built with LTO,
# which MuJoCo enables: the dependencies are built without it (MuJoCo itself keeps it).
if(UNIX AND NOT APPLE AND TARGET mujoco)
    target_link_options(mujoco PRIVATE "LINKER:--exclude-libs,ALL")
    foreach(dependency IN ITEMS tinyxml2 qhullstatic_r ccd miniz tinyobjloader lodepng)
        if(TARGET ${dependency})
            set_property(TARGET ${dependency} PROPERTY INTERPROCEDURAL_OPTIMIZATION OFF)
        endif()
    endforeach()
endif()

# Dear ImGui (docking branch), for the GUI of the viewer. It is built into this library (see
# CMakeLists.txt) and not installed. It has no CMakeLists.txt, so FetchContent only downloads it.
if(MUJOCO_STAGE_BUILD_GUI)
    set(IMGUI_VERSION "1.93.0-docking")
    FetchContent_Declare(
        imgui
        URL https://github.com/ocornut/imgui/archive/refs/tags/v${IMGUI_VERSION}.tar.gz
    )
    FetchContent_MakeAvailable(imgui)

    # ImGuizmo, the gizmo of the GUI (handles to move and rotate bodies), built into this library
    # with ImGui. Its context is made per thread (cmake/PatchThreadLocal.cmake).
    set(IMGUIZMO_COMMIT "105e4fde45e4e74aae8973d98750820ef7aca7e2")
    FetchContent_Declare(
        imguizmo
        URL https://github.com/CedricGuillemet/ImGuizmo/archive/${IMGUIZMO_COMMIT}.tar.gz
        PATCH_COMMAND ${CMAKE_COMMAND} -DLIBRARY=ImGuizmo -DFILE=<SOURCE_DIR>/src/ImGuizmo.cpp
                      -P ${CMAKE_CURRENT_LIST_DIR}/cmake/PatchThreadLocal.cmake
        # Only its sources are used, not its CMakeLists.txt (other widgets and an example): a
        # SOURCE_SUBDIR without CMakeLists.txt makes FetchContent only download it
        SOURCE_SUBDIR none
    )
    FetchContent_MakeAvailable(imguizmo)

    # ImOGuizmo (header only), the navigation gizmo of the GUI: the axes of the world in a corner
    # of the 3D view, as in Blender, to turn the camera. Its state is made per thread too.
    set(IMOGUIZMO_COMMIT "a6028d0c1c8a6f067f3ff1c5d177f8f601dcc509")
    FetchContent_Declare(
        imoguizmo
        URL https://github.com/fknfilewalker/imoguizmo/archive/${IMOGUIZMO_COMMIT}.tar.gz
        PATCH_COMMAND ${CMAKE_COMMAND} -DLIBRARY=ImOGuizmo -DFILE=<SOURCE_DIR>/imoguizmo.hpp
                      -P ${CMAKE_CURRENT_LIST_DIR}/cmake/PatchThreadLocal.cmake
    )
    FetchContent_MakeAvailable(imoguizmo)

    # ImPlot, the charts of the Plots panel. It has no CMakeLists.txt. Its context is per thread, as that of ImGui
    # (mujoco_stage_imconfig.h).
    set(IMPLOT_VERSION "1.1")
    FetchContent_Declare(
        implot
        URL https://github.com/epezent/implot/archive/refs/tags/v${IMPLOT_VERSION}.tar.gz
    )
    FetchContent_MakeAvailable(implot)
endif()

set(MUJOCO_INCLUDE_DIR ${mujoco_SOURCE_DIR}/include)
set(MUJOCO_LIB_DIR ${mujoco_SOURCE_DIR}/lib)

if(UNIX AND NOT APPLE)
    find_package(OpenGL REQUIRED)
    find_package(Eigen3 REQUIRED)  # Find it here after MuJoCo to avoid conflict
    set(TOOL_LIBS
        glfw
        OpenGL::GL
        Eigen3::Eigen
    )
    # EGL renders the cameras in HEADLESS mode (no window). Without it, cameras need WINDOW mode.
    find_package(OpenGL COMPONENTS EGL)
    if(OpenGL_EGL_FOUND)
        list(APPEND TOOL_LIBS OpenGL::EGL)
        set(MUJOCO_STAGE_HAS_EGL ON)
        message(STATUS "EGL found: cameras can be rendered in HEADLESS mode")
    else()
        message(STATUS "EGL not found: cameras need WINDOW mode")
    endif()
    add_compile_options(-Wno-format-truncation
        -Werror=return-type -Wall -Wextra -Wmissing-declarations -Wredundant-decls -Woverloaded-virtual -fPIC)
endif()

if(APPLE)
    find_package(Eigen3 REQUIRED)  # Find it here after MuJoCo
    # SYSTEM: they are searched after the folders of this project. Otherwise, the headers of the version of this library that is
    # installed would be used instead of those of this one. The MuJoCo of the build is the first one for the same reason.
    include_directories(SYSTEM
        ${mujoco_SOURCE_DIR}/include
        /usr/local/include/
        /opt/homebrew/include
        /opt/homebrew/include/GLFW
        ${EIGEN3_INCLUDE_DIRS}
    )
    add_compile_options(-Werror=return-type -Wall -Wextra -Wmissing-declarations -Wredundant-decls -Woverloaded-virtual)
    link_directories(/usr/local/lib/ /opt/homebrew/lib)
    set(TOOL_LIBS
        "-framework Cocoa"
        "-framework IOKit"
        "-framework CoreVideo"
        "-framework CoreFoundation"
        "-framework OpenGL"
        objc  # see src/ContextUse.cpp
        glfw
        Eigen3::Eigen
    )
endif()

if(WIN32)
    find_package(OpenGL REQUIRED)
    find_package(Eigen3 REQUIRED)  # Find it here after MuJoCo to avoid conflict
    include(${CMAKE_CURRENT_LIST_DIR}/cmake/DQRoboticsWindows.cmake)
    # GLFW, unless it is installed (e.g., with vcpkg). It is a DLL, since a program that uses GLFW too has to share its state
    find_package(glfw3 CONFIG QUIET)
    if(NOT glfw3_FOUND)
        set(GLFW_LIBRARY_TYPE SHARED CACHE STRING "" FORCE)
        set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
        set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
        set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
        FetchContent_Declare(
            glfw
            URL https://github.com/glfw/glfw/archive/refs/tags/3.4.tar.gz
        )
        FetchContent_MakeAvailable(glfw)
    endif()
    set(TOOL_LIBS
        glfw
        OpenGL::GL
        Eigen3::Eigen
    )
    if(MSVC)
        # The sources are in UTF-8, and /MP compiles several files at the same time. Without the warnings about conversions of
        # numbers, which GCC and Clang do not give with -Wall -Wextra, and about the functions of C
        add_compile_options(/utf-8 /bigobj /MP /W3 /wd4244 /wd4267 /wd4305)
        add_compile_definitions(_CRT_SECURE_NO_WARNINGS)
    endif()
endif()

# sas (https://github.com/MarinhoLab/sas_cpp): the ThreadManager runs the physics and viewer threads.
# Use the installed package (libmarinholab-sas-core) if found, otherwise build it from source.
find_package(marinholab_sas_core QUIET)
if(NOT marinholab_sas_core_FOUND)
    message(STATUS "marinholab_sas_core not found: fetching sas_cpp")
    set(MARINHO_LAB_SAS_CORE_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(
        sas_cpp
        GIT_REPOSITORY https://github.com/MarinhoLab/sas_cpp.git
        # The first commit whose Clock keeps sampling times under 15.6 ms on Windows
        GIT_TAG 838f8883b58c0c14c9e94fcad77cbb46ebd51e3f
    )
    if(WIN32)
        # It does not export its symbols, so it cannot be a DLL
        set(SHARED_LIBS ${BUILD_SHARED_LIBS})
        set(BUILD_SHARED_LIBS OFF)
        FetchContent_MakeAvailable(sas_cpp)
        set(BUILD_SHARED_LIBS ${SHARED_LIBS})
    else()
        FetchContent_MakeAvailable(sas_cpp)
    endif()
endif()
