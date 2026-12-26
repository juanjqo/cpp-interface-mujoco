# Used by debian/rules. Adds DEBIAN_SOVERSION to the names of the libraries (e.g. .so.1.10).
# The targets do not exist yet when this file is read, so this runs at the end of CMakeLists.txt.
cmake_language(DEFER CALL set_target_properties
    dqrobotics-interface-mujoco
    dqrobotics-interface-mujoco-generic-robots
    dqrobotics-interface-mujoco-umirobot
    PROPERTIES SOVERSION ${DEBIAN_SOVERSION})
