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
    free_flying_robot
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
    welding
    candles
    laser_cutting
    marker
    slicing
    realistic_images
    gui
)
if(MUJOCO_STAGE_BUILD_ROBOTS)
    list(APPEND EXAMPLES ${ROBOT_EXAMPLES})
endif()

# With the UMIRobot (MUJOCO_STAGE_BUILD_UMIROBOT=ON), whose model is under the GPL
if(TARGET mujoco_stage::umirobot)
    list(APPEND EXAMPLES laboratory)
endif()

# The solver of quadratic programs of free_flying_robot: qpOASES, with the C++ interface of the Marinho Lab. The installed package
# (libmarinholab-solver-qpoases) is used if found, otherwise it is built from source. Only the example uses it: it is not installed
find_package(marinholab_solver_qpoases QUIET)
if(NOT marinholab_solver_qpoases_FOUND)
    message(STATUS "marinholab_solver_qpoases not found: fetching solver-qpoases")
    FetchContent_Declare(
        solver_qpoases
        GIT_REPOSITORY https://github.com/MarinhoLab/solver-qpoases.git
        GIT_TAG 3ebf31e1327b36a433410a94d6199262d0d9affd
        GIT_SUBMODULES qpOASES  # without pybind11, which is for Python
        SOURCE_SUBDIR none      # only download it: it is added below, without its installation
    )
    FetchContent_MakeAvailable(solver_qpoases)
    set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)  # it does not export its symbols
    add_subdirectory(${solver_qpoases_SOURCE_DIR} ${solver_qpoases_BINARY_DIR} EXCLUDE_FROM_ALL)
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
    if(example STREQUAL "free_flying_robot")
        target_link_libraries(${example} PRIVATE marinholab::solvers::qpoases)
    endif()
    # Building a single example (e.g., from an IDE) must also copy the models
    add_dependencies(${example} copy_example_models)
endforeach()

# The basic examples of the web page (docs/basic_examples.rst), which shows these files: basic_scene, basic_pendulum, ...
set(BASIC_EXAMPLES scene pendulum sensor camera step_by_step edit_scene record)
if(MUJOCO_STAGE_BUILD_ROBOTS)
    list(APPEND BASIC_EXAMPLES robot_arm read_state draw)
endif()
foreach(example IN LISTS BASIC_EXAMPLES)
    add_executable(basic_${example} basics/${example}.cpp)
    target_link_libraries(basic_${example} PRIVATE mujoco_stage::mujoco_stage)
    if(MUJOCO_STAGE_BUILD_ROBOTS)
        target_link_libraries(basic_${example} PRIVATE mujoco_stage::generic_robots)
    endif()
endforeach()
