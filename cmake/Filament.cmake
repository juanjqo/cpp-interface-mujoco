# Filament (https://github.com/google/filament), the physically based renderer of MuJoCo, for the images
# of Simulator::set_image_renderer(). Included by CMakeLists.txt with MUJOCO_STAGE_BUILD_FILAMENT, which is ON by
# default on the platforms below.
#
# Its sources take long to download and to compile, so this uses the library of the official release of
# MuJoCo, which only needs the C API of the same version of MuJoCo. MuJoCo's own code that turns a model
# into a Filament scene (src/render/filament/support) is C++, and that library was built with another C++
# standard library: it is compiled here, with the math headers of Filament.
#
# It defines the target mujoco_stage_filament (objects of this library), and FILAMENT_LIBRARY and
# FILAMENT_ASSETS (its shaders), to be installed.

if(NOT CMAKE_SYSTEM_NAME MATCHES "^(Linux|Darwin)$" OR NOT BUILD_SHARED_LIBS)
    message(FATAL_ERROR "MUJOCO_STAGE_BUILD_FILAMENT is only available on Linux and macOS, with BUILD_SHARED_LIBS.")
endif()
if(APPLE)
    if(NOT CMAKE_SYSTEM_PROCESSOR STREQUAL "arm64")
        message(FATAL_ERROR "MUJOCO_STAGE_BUILD_FILAMENT: the release of MuJoCo for macOS is only for Apple silicon.")
    endif()
    set(FILAMENT_PLATFORM macos-arm64)
    set(FILAMENT_HASH 88957351b58ed052e06d1c905083f745796ea2b61119800ff3b32c311047f5bf)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64|AMD64)$")
    set(FILAMENT_PLATFORM linux-x86_64)
    set(FILAMENT_HASH dcee29be206ff8a6505e976c92276943eefc5b7dc74a5ff3cd2522ef03df3152)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
    set(FILAMENT_PLATFORM linux-aarch64)
    set(FILAMENT_HASH 0c4d33b02f9089bfa3b935b5801e53fedd5907aed27a776e8ace91b0f8c18db8)
else()
    message(FATAL_ERROR "MUJOCO_STAGE_BUILD_FILAMENT: MuJoCo has no release for ${CMAKE_SYSTEM_PROCESSOR}.")
endif()

# The hashes are those of this version: update them with it
if(NOT MUJOCO_VERSION STREQUAL "4.2.0")
    message(FATAL_ERROR "cmake/Filament.cmake must use the release of MuJoCo ${MUJOCO_VERSION}.")
endif()
# Before the downloads, whose errors do not tell it
message(STATUS "Building with Filament (it is downloaded the first time). To build without it: -DMUJOCO_STAGE_BUILD_FILAMENT=OFF")
set(FILAMENT_URL https://github.com/google-deepmind/mujoco/releases/download/4.2.0/mujoco-4.2.0-${FILAMENT_PLATFORM})
if(NOT APPLE)
    FetchContent_Declare(
        mujoco_release
        URL ${FILAMENT_URL}.tar.gz
        URL_HASH SHA256=${FILAMENT_HASH}
        SOURCE_SUBDIR none  # only download it
    )
    FetchContent_MakeAvailable(mujoco_release)
endif()

# The math headers, of the version of Filament that MuJoCo uses (cmake/third_party_deps/filament.cmake)
set(FILAMENT_COMMIT f39ed466a0ed281d933e92cd91fd615f7cb616ea)
set(FILAMENT_MATH_DIR ${CMAKE_BINARY_DIR}/_deps/filament_math-src)
set(FILAMENT_MATH_FILES  # <file> <hash>
    LICENSE 02d70b593dd8e9355dd8e1ca8d13c303bee5bcaf3065b66ff6e4f534e1e6a2c1
    libs/math/include/math/TMatHelpers.h 7d2feb3743c78d40efe1a109f9ea14cfbad62310214652d9985cc811b65b18ce
    libs/math/include/math/TQuatHelpers.h d72581393fcdd3e9d69122d02d2ce3e3e41626e1cbaab0387deb84f6b57371dc
    libs/math/include/math/TVecHelpers.h c5901cac739c8286b5bcab5e3b51c703bb5dca654895025fc9a89989206aa7d3
    libs/math/include/math/compiler.h 180de743a4f8f9a9899de9aae027541968f4d2643c1ef6bc942827dc5bed46b8
    libs/math/include/math/fast.h 7b173f368520d6ade187802e46300e69c12be2ae0dc13e2f833a553673393a24
    libs/math/include/math/half.h 7b9fc2ffc7ff1f8a9cc86d6ffa84d47bd65de2de27e56cc686c67f885bc41c5a
    libs/math/include/math/mat2.h f60ad7520e5285a7fd790098b75466b1361bffd531b6a823fff2c3844e69024b
    libs/math/include/math/mat3.h c58d8c43d857875a4cdb623004dce148e16be315eeccd33f79ba86a2ebe28d2c
    libs/math/include/math/mat4.h 61019b56652e6126347c271c44e86453ce2dbd6dea81ac3173e271687e28d801
    libs/math/include/math/mathfwd.h 9c4b0a39e8333376b41ff40d89cf655872058952094ebe68dbdcbf6f5a97cdff
    libs/math/include/math/norm.h 98e2e814f6c295189a5665c559999a5e72b77122515ea215652742c0b44e684c
    libs/math/include/math/quat.h d50bd4346a4815e87b65b6479147e37b75de965d2d5ccfa32f1c7bc8ca990fc5
    libs/math/include/math/scalar.h 83471ff397d8cce1d4c38def056104e979949b77dc56b0d3f0d5dbf6114a649e
    libs/math/include/math/vec2.h bdf35dcf110549fd40c40ecebe22298a63844209d474a8bf9991c7b41c009094
    libs/math/include/math/vec3.h 80a9b35e51bc05fa9346cfff978d882d9bd6e482df6d0f91a4698fdd87e0932c
    libs/math/include/math/vec4.h 936fea0c75274c430eab940b864f82a3206f240bd9d1c1a45ac6ae7757390e0c)
include(${CMAKE_CURRENT_LIST_DIR}/DownloadFile.cmake)
while(FILAMENT_MATH_FILES)
    list(POP_FRONT FILAMENT_MATH_FILES file hash)
    mujoco_stage_download_file(https://raw.githubusercontent.com/google/filament/${FILAMENT_COMMIT}/${file}
                               ${FILAMENT_MATH_DIR}/${file} ${hash})
endwhile()

# Next to MuJoCo's library, in a folder of its own with its shaders, where it looks for them
set(FILAMENT_LIBRARY_DIR ${PROJECT_NAME})  # from the folder of this library
set(FILAMENT_BUILD_DIR ${CMAKE_BINARY_DIR}/${CMAKE_INSTALL_LIBDIR}/${FILAMENT_LIBRARY_DIR})
if(APPLE)
    include(${CMAKE_CURRENT_LIST_DIR}/FilamentMacOS.cmake)
    set(FILAMENT_LIBRARY ${FILAMENT_BUILD_DIR}/libmujoco_filament.dylib)
    file(GLOB FILAMENT_ASSETS ${FILAMENT_RELEASE_DIR}/assets/*.filamat ${FILAMENT_RELEASE_DIR}/assets/ibl.ktx)
else()
    set(FILAMENT_RELEASE_DIR ${mujoco_release_SOURCE_DIR})
    file(GLOB FILAMENT_ASSETS ${FILAMENT_RELEASE_DIR}/bin/assets/*.filamat ${FILAMENT_RELEASE_DIR}/bin/assets/ibl.ktx)
    file(COPY ${FILAMENT_RELEASE_DIR}/lib/libmujoco_filament.so DESTINATION ${FILAMENT_BUILD_DIR})
    set(FILAMENT_LIBRARY ${FILAMENT_BUILD_DIR}/libmujoco_filament.so)
endif()
# The glass that refracts, in the place of a shader that src/Filament.cpp does not use for anything else
list(FILTER FILAMENT_ASSETS EXCLUDE REGEX "/pbr_packed_transparent\\.filamat$")
file(COPY ${FILAMENT_ASSETS} DESTINATION ${FILAMENT_BUILD_DIR}/assets)
set(FILAMENT_GLASS ${FILAMENT_BUILD_DIR}/assets/pbr_packed_transparent.filamat)
configure_file(${CMAKE_CURRENT_LIST_DIR}/../resources/filament/glass.filamat ${FILAMENT_GLASS} COPYONLY)
list(APPEND FILAMENT_ASSETS ${FILAMENT_GLASS})

set(FILAMENT_SUPPORT_DIR ${mujoco_SOURCE_DIR}/src/render/filament/support)
add_library(mujoco_stage_filament OBJECT
    src/Filament.cpp
    src/Relief.cpp
    src/StudioLight.cpp
    ${FILAMENT_SUPPORT_DIR}/filament_util.cc
    ${FILAMENT_SUPPORT_DIR}/mesh_util.cc
    ${FILAMENT_SUPPORT_DIR}/model_decorations.cc
    ${FILAMENT_SUPPORT_DIR}/model_lights.cc
    ${FILAMENT_SUPPORT_DIR}/model_renderables.cc
    ${FILAMENT_SUPPORT_DIR}/model_resources.cc
)
set_target_properties(mujoco_stage_filament PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(mujoco_stage_filament PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${mujoco_SOURCE_DIR}/include
    ${mujoco_SOURCE_DIR}/src
)
target_include_directories(mujoco_stage_filament SYSTEM PRIVATE ${FILAMENT_MATH_DIR}/libs/math/include)
# Their symbols are hidden (MJRF_STATIC removes the attributes that export them): libmujoco_filament.so has
# its own copy of these classes
target_compile_definitions(mujoco_stage_filament PRIVATE MJRF_STATIC MUJOCO_STAGE_HAS_FILAMENT)
target_compile_options(mujoco_stage_filament PRIVATE -fvisibility=hidden)
# Filament uses Vulkan on Linux and OpenGL on macOS, which has no Vulkan. This option is only to test on Linux what is
# done for macOS
option(MUJOCO_STAGE_FILAMENT_OPENGL "Use Filament with OpenGL also on Linux" OFF)
mark_as_advanced(MUJOCO_STAGE_FILAMENT_OPENGL)
if(APPLE OR MUJOCO_STAGE_FILAMENT_OPENGL)
    target_compile_definitions(mujoco_stage_filament PRIVATE MUJOCO_STAGE_FILAMENT_OPENGL)
endif()
file(GLOB FILAMENT_SUPPORT_SOURCES ${FILAMENT_SUPPORT_DIR}/*.cc)
set_source_files_properties(${FILAMENT_SUPPORT_SOURCES} PROPERTIES COMPILE_OPTIONS "-w")
