# Built from the top-level CMakeLists.txt (MUJOCO_STAGE_BUILD_TESTS=ON)

# The tests run inside a copy of the models, so files that MuJoCo writes (e.g., MUJOCO_LOG.TXT)
# stay in the build directory
add_custom_target(copy_test_models
    COMMAND ${CMAKE_COMMAND} -E copy_directory ${CMAKE_CURRENT_SOURCE_DIR}/models ${CMAKE_CURRENT_BINARY_DIR}/models
)

if(NOT MUJOCO_STAGE_BUILD_ROBOTS)
    message(FATAL_ERROR "The tests need the generic robots library: configure with -DMUJOCO_STAGE_BUILD_ROBOTS=ON")
endif()

add_executable(test_interface test_interface.cpp)
# The tests are in C++17, to check that the programs that use the library can be
set_target_properties(test_interface PROPERTIES CXX_STANDARD 17)
# GLFW is linked directly because one test checks the GLFW error state
target_link_libraries(test_interface PRIVATE mujoco_stage::generic_robots glfw mujoco::mujoco)
if(APPLE)
    target_link_libraries(test_interface PRIVATE "-framework CoreFoundation")  # screens_change_in_window
endif()
add_dependencies(test_interface copy_test_models)
# Some internal classes are tested too (those of the plots and of the preview environment, which uses MuJoCo)
target_include_directories(test_interface PRIVATE ${PROJECT_SOURCE_DIR}/src)
target_compile_definitions(test_interface PRIVATE EXPECTED_VERSION="${PROJECT_VERSION}"
                           RECORDINGS_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/recordings"
                           TEST_FONT="${imgui_SOURCE_DIR}/misc/fonts/Cousine-Regular.ttf")

# The plugins of the tests of load_plugin(), which needs the shared library
if(BUILD_SHARED_LIBS)
    foreach(plugin IN ITEMS good_plugin not_a_plugin old_plugin minor_plugin patch_plugin)
        if(plugin MATCHES "^(old|minor|patch)_plugin$")
            add_library(${plugin} MODULE plugins/old_plugin.cpp)
        else()
            add_library(${plugin} MODULE plugins/${plugin}.cpp)
        endif()
        set_target_properties(${plugin} PROPERTIES CXX_STANDARD 17)
        target_link_libraries(${plugin} PRIVATE mujoco_stage::mujoco_stage)
        add_dependencies(test_interface ${plugin})
        string(TOUPPER ${plugin} PLUGIN_FILE)
        target_compile_definitions(test_interface PRIVATE ${PLUGIN_FILE}="$<TARGET_FILE:${plugin}>")
    endforeach()
    # Of other versions: only the last one is loaded
    set(DEBUG_BUILD "$<$<AND:$<CXX_COMPILER_ID:MSVC>,$<CONFIG:Debug>>: (Debug)>")
    math(EXPR NEXT_MINOR "${PROJECT_VERSION_MINOR} + 1")
    target_compile_definitions(old_plugin PRIVATE "OTHER_VERSION=\"1.2.3\"")
    target_compile_definitions(minor_plugin PRIVATE "OTHER_VERSION=\"${PROJECT_VERSION_MAJOR}.${NEXT_MINOR}.${PROJECT_VERSION_PATCH}${DEBUG_BUILD}\"")
    target_compile_definitions(patch_plugin PRIVATE "OTHER_VERSION=\"${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}.999${DEBUG_BUILD}\"")
endif()

# A library with a plugin of MuJoCo, and that of MuJoCo itself, for the tests of load_mujoco_plugins()
add_library(push_plugin MODULE plugins/push_plugin.cpp)
target_link_libraries(push_plugin PRIVATE mujoco::mujoco)
add_dependencies(test_interface push_plugin)
target_compile_definitions(test_interface PRIVATE PUSH_PLUGIN="$<TARGET_FILE:push_plugin>")
if(NOT MSVC)
    set_target_properties(push_plugin PROPERTIES COMPILE_OPTIONS "-w")  # the macro of MuJoCo
endif()
if(TARGET actuator)
    add_dependencies(test_interface actuator)
    target_compile_definitions(test_interface PRIVATE ACTUATOR_PLUGIN="$<TARGET_FILE:actuator>")
endif()

# Embeds tests/models/embedded, to test mujoco_stage_embed_model (MUJOCO_STAGE_BUILD_ROBOTS includes it)
mujoco_stage_embed_model(test_interface
    FUNCTION  embedded_test_scene
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/models/embedded
    MAIN      scene.xml
    ASSETS    parts/arm.xml meshes/tetra.obj data/blob.bin
)
# A robot with files (a mesh, textures, an include file), to test robots with files in scenes
mujoco_stage_embed_model(test_interface
    FUNCTION  meshed_robot
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/models/meshed_robot
    MAIN      meshed_robot.xml
    ASSETS    parts/arm.xml meshes/link.obj textures/checker.png textures/sky.png
)

# Each test runs in its own process, so a crash in one does not hide the others
set(TESTS
    joint_positions_readable_after_set
    size_mismatch_throws
    site_follows_moving_body
    set_site_pose_on_worldbody_persists
    set_site_pose_on_moving_body
    joint_force_with_free_joint
    actuator_lookup_ignores_tendon_actuators
    load_error_includes_mujoco_message
    reset_restores_joints_and_sites
    load_model_twice
    destroy_without_loading
    two_interfaces_at_once
    headless_mode_needs_no_display
    reference_frames_api
    reference_frames_more_than_scene_capacity
    trajectories_api
    trail_buffer
    trails_follow_their_sources
    trails_after_edits_and_loads
    trajectories_in_window
    air_trails_in_window
    smoke_and_sparks
    smoke_and_sparks_in_window
    world_axes_in_window
    smoke_and_sparks_in_cameras
    smoke_and_sparks_in_recordings
    confetti
    confetti_in_recordings
    flames
    flames_in_window
    lasers
    pens
    cut_objects
    cut_objects_in_recordings
    cut_shapes
    arrows
    texts
    callouts
    callouts_in_window
    measurement_scopes
    measurements
    measurements_in_cameras
    steady_measurements
    zones
    ghosts
    point_clouds
    layers
    layer_changes
    layers_in_window
    layers_panel_in_window
    body_layers
    scene_eyes
    body_visibility
    local_view_in_window
    body_layers_in_file
    drawings_in_file
    view_in_file
    camera_layers
    light_layers
    shape_of_lights
    shape_of_cameras
    camera_with_the_view
    cameras_in_window
    lights_in_window
    shape_of_sensors
    shape_of_joints
    sensor_layers
    sensors_in_window
    joint_axes_in_window
    body_layer_changes
    body_layers_in_cameras
    body_layers_in_window
    orthographic_camera_depth
    center_of_mass
    center_of_mass_sizes
    center_of_mass_after_edits_and_loads
    center_of_mass_in_window
    orthographic_view_in_window
    contacts
    contacts_of_robots
    distance_scopes
    distances
    distances_of_robots
    support_polygon
    support_polygon_of_a_quadruped
    support_polygon_after_edits_and_loads
    support_polygon_in_window
    base_pose_set_and_get
    base_twist_matches_motion
    base_twist_reference_frames
    base_falls_under_gravity
    joint_methods_reject_free_and_ball_joints
    joint_and_floating_base_names
    reset_to_keyframe
    camera_tracking
    scene_builder_build
    scene_builder_exact_numbers
    scene_builder_options_and_errors
    edit_scene_while_running
    robot_used_in_threads_while_editing
    robot_used_in_threads_while_loading
    plugins_start_and_stop
    plugins_know_that_the_model_changes
    plugins_that_fail
    plugins_update
    plugins_in_window
    load_plugins
    recent_plugins
    mujoco_plugins
    mujoco_plugins_in_a_library
    mujoco_plugins_of_the_program
    plugin_values
    plugin_items
    plugin_settings
    plugin_settings_in_the_scene
    plugin_settings_and_steps
    plugins_panel_in_window
    plugin_with_a_thread
    plugin_before_step
    plugin_before_step_in_real_time
    plugin_before_step_in_window
    plugin_before_step_refuses_the_main_thread
    plugin_before_step_that_fails
    plugin_before_step_with_changes
    edit_scene_of_a_model_file
    edit_scene_with_window
    kinematic_body
    kinematic_body_while_running
    scene_builder_collisions
    scene_builder_objects_on_bodies
    scene_builder_joints
    actuator_gains_of_the_scene
    links_of_a_robot
    geometries_of_a_link
    closed_chains
    save_robot
    edit_scene_joints
    edit_scene_joints_of_a_file
    scene_builder_object_on_a_body_with_a_class
    scene_builder_friction
    scene_builder_materials
    scene_builder_colors
    scene_builder_planes
    scene_builder_terrain
    scene_builder_meshes
    edit_scene_meshes
    scene_builder_textures
    scene_builder_maps
    scene_builder_sky
    sky_images
    edit_scene_textures
    edit_scene_floor
    weld_grasp_and_release
    weld_while_running
    weld_after_edits
    weld_of_a_model
    control_period
    run_loop
    run_loop_in_window
    control_loop_in_real_time
    real_time_simulation
    commands_and_teleports_while_running
    joint_actuators
    motor_commands
    motor_commands_while_running
    joint_commands_are_complete
    joint_commands_are_complete_while_running
    edit_scene_keeps_commands
    joint_gravity_forces
    joint_dynamics
    pose_conventions
    harness
    harness_swing
    harness_with_unstable_simulation
    harness_while_running
    viewer_draws_in_both_modes
    load_model_from_memory
    load_model_from_memory_errors
    embedded_model_with_assets
    generic_quadruped_description
    generic_manipulator_description
    generic_manipulator_kinematics
    generic_quadruped_kinematics
    generic_humanoid_description
    generic_humanoid_kinematics
    generic_differential_description
    generic_differential_kinematics
    scene_builder_mounted_robot
    scene_builder_assets
    scene_builder_environments
    sensors_of_a_model
    scene_builder_sensors
    edit_scene_sensors_while_running
    sites_on_bodies
    sensors_on_other_bodies
    lights_on_bodies
    cameras_headless
    cameras_while_running
    camera_in_window_mode
    cameras_after_replacing_assets
    camera_after_a_failed_edit
    scene_builder_robot_with_meshes
    save_model
    save_model_from_memory
    saved_files_in_mujoco
    failed_edits_keep_the_simulation
    scene_builder_robot_from_file
    scene_builder_robot_from_file_with_several
    scene_builder_model_from_file
    edit_scene_robot_with_meshes
    remove_and_add_again
    performance_warnings
    version
    gui_api
    gui_in_window_mode
    camera_windows
    view_layouts
    help_window
    window_screenshots
    ktx_textures_warning
    realistic_light
    realistic_added_lights
    camera_renderer
    glass
    realistic_relief
    image_renderer
    image_renderer_in_window
    realistic_view
    window_recording
    plot_samples
    plot_history
    plots_in_a_file
    plots_api
    size_of_the_frames_in_window
    plots_in_window
    shadows_and_reflections
    shadows_and_reflections_in_window_mode
    view_modes
    dynamic_mode_options
    view_modes_in_window
    view_options
    preview_environment
    world_axes
    camera_view
    orthographic_view
    trajectory_styles
    harness_values
    external_wrench
    contact_wrench
    state_repeats_the_motion
    state_after_edits
    state_while_running
    record_and_replay
    recordings_of_files
    recordings_of_the_program
    layers_in_recordings
    recordings_of_other_versions
    recordings_say_their_version
    replay_in_real_time
    recent_files
    library_folders
    folder_to_save
    library_robots
    camera_cursors
    camera_drags
    object_drags
    near_plane_of_view
    fit_view
    scene_expansion
    selection_box
    scale_objects
    size_of_the_site_frames
    fit_distance_to_points
    place_dropped_objects
    shape_of_move_guide
    turn_in_steps
    trails_of_a_replay
    recording_from_several_threads
    replay_in_window
    initial_poses
    element_properties
    light_intensity
    integrators
    timesteps
    messages
    change_objects
    duplicate_several_objects
    large_scene_in_window
    window_functions_without_window
    gui_functions_in_window
    library_has_collection
    assistant_tips
    assistant_explains_errors
    maximized_window
    library_panel_in_window
    assistant_in_window
    open_file_in_window
    physics_panel_in_window
    library_folders_in_window
    library_robots_in_window
)
if(NOT MUJOCO_STAGE_HAS_EGL)
    # Cameras in HEADLESS mode need EGL, which macOS does not have
    list(REMOVE_ITEM TESTS
        smoke_and_sparks_in_cameras
        smoke_and_sparks_in_recordings
        confetti
        confetti_in_recordings
        flames
        lasers
        pens
        arrows
        texts
        measurements_in_cameras
        zones
        ghosts
        point_clouds
        layers
        body_layers_in_cameras
        orthographic_camera_depth
        cameras_headless
        cameras_while_running
        cameras_after_replacing_assets
        camera_after_a_failed_edit
    )
endif()
if(APPLE)
    list(APPEND TESTS screens_change_in_window)
endif()
foreach(test_name IN LISTS TESTS)
    add_test(NAME ${test_name}
             COMMAND test_interface ${test_name}
             WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/models)
endforeach()

# The public headers only change with the first two numbers of the version, since the plugins depend on it
add_test(NAME public_headers COMMAND ${CMAKE_COMMAND} -P ${CMAKE_CURRENT_SOURCE_DIR}/public_headers.cmake)

# The tests that open a window, to leave them out where there is no display or OpenGL: ctest -LE window
set_tests_properties(
    load_model_twice
    two_interfaces_at_once
    reference_frames_more_than_scene_capacity
    trajectories_in_window
    callouts_in_window
    air_trails_in_window
    smoke_and_sparks_in_window
    cameras_in_window
    lights_in_window
    sensors_in_window
    joint_axes_in_window
    world_axes_in_window
    flames_in_window
    layers_in_window
    layers_panel_in_window
    local_view_in_window
    body_layers_in_window
    center_of_mass_in_window
    orthographic_view_in_window
    support_polygon_in_window
    camera_tracking
    edit_scene_with_window
    viewer_draws_in_both_modes
    camera_in_window_mode
    gui_in_window_mode
    camera_windows
    view_layouts
    help_window
    window_screenshots
    # On macOS, where the cameras need a window
    camera_renderer
    glass
    image_renderer
    sky_images
    ktx_textures_warning
    image_renderer_in_window
    realistic_view
    window_recording
    size_of_the_frames_in_window
    plots_in_window
    shadows_and_reflections_in_window_mode
    view_modes_in_window
    replay_in_window
    large_scene_in_window
    gui_functions_in_window
    plugins_panel_in_window
    plugins_in_window
    plugin_before_step_in_window
    maximized_window
    library_panel_in_window
    assistant_in_window
    open_file_in_window
    physics_panel_in_window
    library_folders_in_window
    library_robots_in_window
    run_loop_in_window
    PROPERTIES LABELS window
)

if(APPLE)
    set_tests_properties(screens_change_in_window PROPERTIES LABELS window)
endif()

# The tests that compare the simulation with the clock. They fail if the computer wakes up the threads more than 50 ms late, as
# some virtual machines do: the simulation does not recover that time.
set_tests_properties(
    edit_scene_while_running
    kinematic_body_while_running
    control_loop_in_real_time
    real_time_simulation
    harness_while_running
    replay_in_real_time
    PROPERTIES LABELS real_time
)

# Prove that HEADLESS mode never touches the display
set_tests_properties(headless_mode_needs_no_display PROPERTIES
    ENVIRONMENT_MODIFICATION "DISPLAY=unset:;WAYLAND_DISPLAY=unset:"
)

# Without a display, stopping Filament breaks the OpenGL context of the cameras with the driver of NVIDIA
if(NOT APPLE)
    add_test(NAME image_renderer_without_display
             COMMAND test_interface image_renderer
             WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/models)
    set_tests_properties(image_renderer_without_display PROPERTIES
        ENVIRONMENT_MODIFICATION "DISPLAY=unset:;WAYLAND_DISPLAY=unset:"
    )
endif()

# Undefined behavior in the destructor does not always crash, so also check it with valgrind
find_program(VALGRIND valgrind)
if(VALGRIND)
    add_test(NAME destroy_without_loading_valgrind
             COMMAND ${VALGRIND} -q --error-exitcode=1 $<TARGET_FILE:test_interface> destroy_without_loading
             WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/models)
endif()

# Only a broken benchmark fails. Timings are advisory and run without competing CTest jobs.
add_executable(test_performance performance.cpp)
set_target_properties(test_performance PROPERTIES CXX_STANDARD 17)
target_link_libraries(test_performance PRIVATE mujoco_stage::generic_robots mujoco::mujoco)
target_compile_definitions(test_performance PRIVATE
    PERFORMANCE_CONFIG="v1-${CMAKE_SYSTEM_NAME}-${CMAKE_SYSTEM_PROCESSOR}-${CMAKE_CXX_COMPILER_ID}-${CMAKE_CXX_COMPILER_VERSION}-$<CONFIG>")
add_test(NAME performance COMMAND test_performance)
set_tests_properties(performance PROPERTIES LABELS performance RUN_SERIAL TRUE)
add_custom_target(performance COMMAND test_performance DEPENDS test_performance USES_TERMINAL)
