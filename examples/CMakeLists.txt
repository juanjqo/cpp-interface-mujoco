# Built from the top-level CMakeLists.txt (MUJOCO_STAGE_BUILD_EXAMPLES=ON)

# Copy the models next to the executables, so the examples can be run from the build directory
set(EXAMPLES_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})
if(WIN32)
    set(EXAMPLES_DIRECTORY $<TARGET_FILE_DIR:twist_open_loop>)  # any of them
endif()
add_custom_target(copy_example_models
    COMMAND ${CMAKE_COMMAND} -E copy_directory ${CMAKE_CURRENT_SOURCE_DIR}/models ${EXAMPLES_DIRECTORY}
)

set(EXAMPLES
    twist_open_loop
    sun_earth_moon
    solar_system
    tennis_racket
)
# Examples that use the robots library (MUJOCO_STAGE_BUILD_ROBOTS=ON)
set(ROBOT_EXAMPLES
    joint_control
    site_poses
    reference_frames
    floating_base
    scene_builder
    sensors
    force_sensor
    save_signals
    record_and_replay
    dodge_ball
    flying_kick
    cameras
    mobile_manipulator
    demo
    stress_demo
    christmas
    realistic_images
)
if(MUJOCO_STAGE_BUILD_GUI)
    list(APPEND ROBOT_EXAMPLES gui)
endif()
if(MUJOCO_STAGE_BUILD_ROBOTS)
    list(APPEND EXAMPLES ${ROBOT_EXAMPLES})
endif()

# With the UMIRobot (MUJOCO_STAGE_BUILD_UMIROBOT=ON), whose model is under the GPL
if(TARGET mujoco_stage::umirobot)
    list(APPEND EXAMPLES laboratory)
endif()

foreach(example IN LISTS EXAMPLES)
    add_executable(${example} ${example}.cpp)
    if(example IN_LIST ROBOT_EXAMPLES)
        target_link_libraries(${example} PRIVATE mujoco_stage::generic_robots)
    else()
        target_link_libraries(${example} PRIVATE mujoco_stage::mujoco_stage)
    endif()
    if(example STREQUAL "laboratory")
        target_link_libraries(${example} PRIVATE mujoco_stage::umirobot)
    endif()
    # The examples pace their loops with a sas Clock
    target_link_libraries(${example} PRIVATE marinholab::sas::core)
    # Building a single example (e.g., from an IDE) must also copy the models
    add_dependencies(${example} copy_example_models)
endforeach()
