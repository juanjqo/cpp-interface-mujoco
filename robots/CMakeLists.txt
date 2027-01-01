# Built from the top-level CMakeLists.txt (MUJOCO_STAGE_BUILD_ROBOTS=ON)
#
# The generic robots library: generic robot models, built from primitive shapes and embedded in the
# library (no files needed at runtime), each with a description class (e.g.,
# GenericQuadrupedRobot::description()). The examples and the tests use them.
#
# The models of real robots are in mujoco_stage_robots (https://github.com/juanjqo/mujoco_stage_robots)
#
# Models of other real robots (e.g., the Unitree B1 and Z1) are in mujoco_stage_robots
# (https://github.com/juanjqo/mujoco_stage_robots), a package built on this library.
#
# To add a generic robot:
#   1. put its model in models/<robot>/ (main XML directly in that directory, assets below it)
#   2. embed it with mujoco_stage_embed_model() below
#   3. add include/.../robots/<Robot>Robot.h and src/<Robot>Robot.cpp, which fill the description

include(${PROJECT_SOURCE_DIR}/cmake/MujocoStageEmbedModel.cmake)

set(ROBOTS_TARGET ${PROJECT_NAME}_generic_robots)

add_library(${ROBOTS_TARGET}
    src/GenericManipulatorRobot.cpp
    src/GenericQuadrupedRobot.cpp
    src/GenericHumanoidRobot.cpp
    src/GenericDifferentialRobot.cpp
)
add_library(mujoco_stage::generic_robots ALIAS ${ROBOTS_TARGET})
set_target_properties(${ROBOTS_TARGET} PROPERTIES EXPORT_NAME generic_robots WINDOWS_EXPORT_ALL_SYMBOLS ON)

mujoco_stage_embed_model(${ROBOTS_TARGET}
    FUNCTION  generic_manipulator
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/models/generic_manipulator
    MAIN      generic_manipulator.xml
)
mujoco_stage_embed_model(${ROBOTS_TARGET}
    FUNCTION  generic_quadruped
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/models/generic_quadruped
    MAIN      generic_quadruped.xml
)
mujoco_stage_embed_model(${ROBOTS_TARGET}
    FUNCTION  generic_humanoid
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/models/generic_humanoid
    MAIN      generic_humanoid.xml
)
mujoco_stage_embed_model(${ROBOTS_TARGET}
    FUNCTION  generic_differential
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/models/generic_differential
    MAIN      generic_differential.xml
)

target_include_directories(${ROBOTS_TARGET} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
# Public: the descriptions are loaded with Simulator
target_link_libraries(${ROBOTS_TARGET} PUBLIC ${PROJECT_NAME})
target_link_libraries(${PROJECT_NAME}_all INTERFACE ${ROBOTS_TARGET})  # mujoco_stage::mujoco_stage

if(APPLE)
    set_target_properties(${ROBOTS_TARGET} PROPERTIES INSTALL_RPATH "@loader_path")
elseif(UNIX)
    set_target_properties(${ROBOTS_TARGET} PROPERTIES INSTALL_RPATH "$ORIGIN")
endif()

install(TARGETS ${ROBOTS_TARGET}
    EXPORT ${PROJECT_NAME}Targets
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
# The generic humanoid has the data (not the meshes) of the Unitree G1 model of unitree_mujoco
install(FILES ${PROJECT_SOURCE_DIR}/cmake/third_party/unitree_mujoco/LICENSE
        DESTINATION ${CMAKE_INSTALL_DOCDIR}/third_party/unitree_mujoco)
