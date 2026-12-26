# Built from the top-level CMakeLists.txt (DQ_MUJOCO_BUILD_ROBOTS=ON)
#
# The generic robots library: generic robot models, built from primitive shapes and embedded in the
# library (no files needed at runtime), each with a description class (e.g.,
# GenericQuadrupedRobot::description()). The examples and the tests use them.
#
# The UMIRobot is in its own library, at the end of this file, because its model is under the GPL.
#
# Models of other real robots (e.g., the Unitree B1 and Z1) are in cpp-interface-mujoco-robots
# (https://github.com/juanjqo/cpp-interface-mujoco-robots), a package built on this library.
#
# To add a generic robot:
#   1. put its model in models/<robot>/ (main XML directly in that directory, assets below it)
#   2. embed it with dq_mujoco_embed_model() below
#   3. add include/.../robots/<Robot>Robot.h and src/<Robot>Robot.cpp, which fill the description

include(${PROJECT_SOURCE_DIR}/cmake/DQMujocoEmbedModel.cmake)

set(ROBOTS_TARGET ${PROJECT_NAME}-generic-robots)

add_library(${ROBOTS_TARGET}
    src/GenericManipulatorRobot.cpp
    src/GenericQuadrupedRobot.cpp
    src/GenericHumanoidRobot.cpp
    src/GenericDifferentialRobot.cpp
)
add_library(dqrobotics_extensions::interface-mujoco-generic-robots ALIAS ${ROBOTS_TARGET})
set_target_properties(${ROBOTS_TARGET} PROPERTIES EXPORT_NAME interface-mujoco-generic-robots)

dq_mujoco_embed_model(${ROBOTS_TARGET}
    FUNCTION  generic_manipulator
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/models/generic_manipulator
    MAIN      generic_manipulator.xml
)
dq_mujoco_embed_model(${ROBOTS_TARGET}
    FUNCTION  generic_quadruped
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/models/generic_quadruped
    MAIN      generic_quadruped.xml
)
dq_mujoco_embed_model(${ROBOTS_TARGET}
    FUNCTION  generic_humanoid
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/models/generic_humanoid
    MAIN      generic_humanoid.xml
)
dq_mujoco_embed_model(${ROBOTS_TARGET}
    FUNCTION  generic_differential
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/models/generic_differential
    MAIN      generic_differential.xml
)

target_include_directories(${ROBOTS_TARGET} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
# Public: the descriptions are loaded with DQ_MujocoInterface
target_link_libraries(${ROBOTS_TARGET} PUBLIC ${PROJECT_NAME})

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
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR} PATTERN UMIRobot.h EXCLUDE)
# The generic humanoid has the data (not the meshes) of the Unitree G1 model of unitree_mujoco
install(FILES ${PROJECT_SOURCE_DIR}/cmake/third_party/unitree_mujoco/LICENSE
        DESTINATION ${CMAKE_INSTALL_DOCDIR}/third_party/unitree_mujoco)

#---------------------------------------------------------------------------------------------------
# The UMIRobot: dqrobotics_extensions::interface-mujoco-umirobot. Its model is under the
# GPL-3.0-or-later (models/umirobot/LICENSE), so it is not in the library of the generic robots:
# only the programs that link this one have to follow that license
#---------------------------------------------------------------------------------------------------
if(DQ_MUJOCO_BUILD_UMIROBOT)
    set(UMIROBOT_TARGET ${PROJECT_NAME}-umirobot)
    set(UMIROBOT_DIR ${CMAKE_CURRENT_SOURCE_DIR}/models/umirobot)
    add_library(${UMIROBOT_TARGET} src/UMIRobot.cpp)
    add_library(dqrobotics_extensions::interface-mujoco-umirobot ALIAS ${UMIROBOT_TARGET})
    set_target_properties(${UMIROBOT_TARGET} PROPERTIES EXPORT_NAME interface-mujoco-umirobot)
    file(GLOB umirobot_meshes RELATIVE ${UMIROBOT_DIR} CONFIGURE_DEPENDS ${UMIROBOT_DIR}/assets/*.obj)
    dq_mujoco_embed_model(${UMIROBOT_TARGET}
        FUNCTION  umirobot
        DIRECTORY ${UMIROBOT_DIR}
        MAIN      umirobot.xml
        ASSETS    umirobot_metal.xml umirobot_robot.xml ${umirobot_meshes}
    )
    target_include_directories(${UMIROBOT_TARGET} PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    )
    target_link_libraries(${UMIROBOT_TARGET} PUBLIC ${PROJECT_NAME})
    if(APPLE)
        set_target_properties(${UMIROBOT_TARGET} PROPERTIES INSTALL_RPATH "@loader_path")
    elseif(UNIX)
        set_target_properties(${UMIROBOT_TARGET} PROPERTIES INSTALL_RPATH "$ORIGIN")
    endif()
    install(TARGETS ${UMIROBOT_TARGET}
        EXPORT ${PROJECT_NAME}Targets
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    )
    install(FILES include/dqrobotics_extensions/interfaces/mujoco/robots/UMIRobot.h
            DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/dqrobotics_extensions/interfaces/mujoco/robots)
    # The files too, with their license, for the programs that load a scene from a file (e.g., sas_robot_driver_mujoco)
    install(DIRECTORY ${UMIROBOT_DIR} DESTINATION ${CMAKE_INSTALL_DATADIR}/${PROJECT_NAME}/models)
endif()
