# API summary

The documentation of each class and method, with all its details, is at
[juanjqo.github.io/mujoco_stage/api](https://juanjqo.github.io/mujoco_stage/api/).

| Method | Description |
|---|---|
| `Simulator(rendering, title, width, height)` | All arguments are optional (default: a 1280x920 window titled with the model name and the version of the library) |
| `load_model(xml)` | Load an MJCF file and open the viewer window (unless headless). Can be called again to switch models |
| `load_model(model)` | Same, from a `Model` held in memory (e.g., `GenericQuadrupedRobot::description().model` or `SceneBuilder::build()`) |
| `cut_object(name, plane)` / `cut_object(name, plane, inside_rgba)` | [Cut an object](scene_builder.md#cutting-an-object) in two with a plane, also while the simulation runs. It returns the name of the new piece |
| `edit_scene(edit)` | Edit the loaded scene with a `SceneBuilder` (add/remove objects, lights, sites, robots), also while it runs; the state is kept |
| `save_model(file)` | Save the loaded scene, with its changes, in an MJCF file, and its meshes and textures next to it (see [Editor](gui.md#editor)) |
| `save_robot(body, file)` | Save only a robot, or an object, of the scene, to add it to others: its root body, with all that it carries. See [Saving a robot](scene_builder.md#saving-a-robot) |
| `open_file(file)` | In an editor, open a model or a recording as **File > Open** does: it asks before it loses changes that are not saved |
| `get_recent_files()` / `clear_recent_files()`, `set_favorite_folder(folder, flag)` / `get_favorite_folders()`, `set_file_history(file)` | The files opened or saved last, and the favorite folders, of the [File menu](gui.md#editor) / keep them in a file for the next time |
| `add_library_folder(folder)`, `remove_library_folder(folder)`, `get_library_folders()` | The folders with models of the [Library panel](gui.md#your-folders) |
| `add_library_robot(name, robot, description)`, `remove_library_robot(name)`, `get_library_robots()` | The [robots](gui.md#robots) of the Library panel |
| `start_simulation()` / `stop_simulation()` / `is_simulation_running()` | Run the simulation in real time in a physics thread / stop it (the state is kept) / whether it runs |
| `get_real_time_factor()` | Simulated time per wall-clock time over the last 0.5 s (0 when not running) |
| `trigger_next_simulation_step()` | Advance the simulation by one timestep (`mj_step`), when it is not running in real time |
| `run(frequency_hz, callback)` | Run the simulation in real time and [call a function at a frequency](simulation.md#the-rate-of-your-loop), until the window is closed or the function calls `stop_simulation()` |
| `set_control_period(period)` / `get_control_period()` | [The period of your loop](simulation.md#the-rate-of-your-loop), in seconds. By default, it is the timestep of the model |
| `wait_for_next_cycle()` | At the end of each cycle of your loop, wait until the next one |
| `get_version()` | (static) Version of the library (major.minor.patch), defined in `CMakeLists.txt` |
| `get_simulation_time()` | Simulation time in seconds |
| `set_integrator(integrator)` / `get_integrator()` | [How MuJoCo computes each step](simulation.md#integrator): `SceneBuilder::INTEGRATOR::EULER`, `RK4`, `IMPLICIT` or `IMPLICITFAST` |
| `set_timestep(dt)` / `get_timestep()` | [The simulated time of each step](simulation.md#timestep), in seconds |
| `should_close_window()` | Process the window events and check whether the window was closed (`false` when headless). It updates the [plugins](plugins.md) too |
| `set_window_maximized(flag)` | Maximize the window, or give it its previous size back. Before `load_model()`, it opens maximized (by default it does not) |
| `close_window()` | Close the window, as its close button |
| `undo()` / `redo()` | Undo or redo the last change of the scene made in the GUI; `false` if there is none (see [Undo and redo](gui.md#undo-and-redo)) |
| `reset_simulation()` / `reset_simulation(keyframe)` | Reset the state to the model's initial configuration or to a keyframe |
| `get_state()` / `set_state(state)` | Get the state of the simulation / go back to it, e.g., to [repeat an experiment](simulation.md#save-and-restore-the-state) |
| `start_state_recording(file)` / `stop_state_recording()` / `is_state_recording()` | [Record the simulation](simulation.md#record-and-replay-a-simulation), its state at each step, in a `.mjrec` file / complete it / whether it is being recorded |
| `load_state_recording(file)` / `is_replaying()` / `end_replay()` | Replay a recording as if it was being simulated / whether it is replayed / simulate from the instant shown |
| `set_/get_replay_time(seconds)`, `get_replay_duration()`, `set_/get_replay_speed(speed)` | The instant of the recording / its duration / the speed (negative: backwards) |
| `export_state_recording(recording, file, signals)` | (static) Write the joints, sensors, bodies, sites and plots of a recording in a `.csv` file |
| `get_joint_names(only_single_dof)` | Names of all joints in the model, or only of the named hinge and slide joints |
| `get_joint_actuator(name)` | What the actuator of a joint takes: `FORCE`, `POSITION`, `VELOCITY`, `OTHER`, or `NONE` if it has none |
| `get_joint_positions/velocities/forces(names)` | Joint state and actuator forces (`qfrc_actuator`) |
| `get_mass_matrix(names)` / `get_joint_bias_forces(names)` / `get_joint_gravity_forces(names)` | [Dynamics](simulation.md#dynamics-of-the-joints) of the joints: `M(q)` / `C(q, q_dot)*q_dot + g(q)` / `g(q)` |
| `set_joint_positions(names, q)` | Teleport joints (no dynamics) |
| `set_joint_target_positions/velocities/forces(names, u)` | Actuator commands |
| `get_site_pose(name)` / `set_site_pose(name, x)` | Site pose as a unit dual quaternion |
| `get_sensor_names()` / `get_sensor_data(name)` | Names of the sensors / values of any sensor, by name |
| `get_imu_orientation/angular_velocity/linear_acceleration(site)` | An IMU, by its site: unit quaternion, and angular velocity and linear acceleration in its frame |
| `get_camera_names()` | Names of the cameras of the model |
| `start_camera(name, rate, with_depth, quality)` / `stop_camera(name)` | Render a camera offscreen, at its rate (also in HEADLESS mode) / stop it |
| `get_camera_image(name)` | The latest image: RGB (and depth), rows from top to bottom, with its simulation time and count |
| `get_camera_point_cloud(name, stride)` | The points in the world that a camera with depth sees, and their colors, with a pixel of every `stride` rows and columns |
| `set_camera_renderer(name, renderer)` / `get_camera_renderer(name)` | Render one camera as the window (`CLASSIC`) or with [Filament](gui.md#realistic-images) (`FILAMENT`), instead of with the renderer of `set_image_renderer()` |
| `set_camera_window(name, flag, show_depth, show_controls)` | Show or hide a floating window of the GUI with the images of a camera (colors or depth), with its controls or without them |
| `set_view_layout(layout, cameras)` / `get_view_layout()` / `get_view_layout_cameras()` | Divide the 3D view of the GUI to show also what some cameras see (see [Several views](gui.md#several-views)) / how it is divided / the cameras |
| `set_camera_window_resolution(name, width, height)` | The resolution of the images of that window (0 and 0: that of the camera), without changing the camera |
| `get_wrench(site)` / `get_touch(site)` / `get_range(site)` | A force/torque sensor (`f + E_*tau`, in its frame), a touch sensor (N), a rangefinder (m, -1: nothing) |
| `get_body_pose(name)` / `set_body_pose(name, x)` | Body pose as a unit dual quaternion / move a `KINEMATIC` body (a MuJoCo mocap body) |
| `set_initial_pose(body, x)` | Where a body of the world starts, also after a reset and in `save_model()`. A `FIXED` one (e.g., the base of an arm) moves at once, and also a link of a robot, with its joints where they are |
| `set_external_wrench(body, w)` / `get_external_wrench(body)` | Apply a [wrench](simulation.md#wrenches-of-the-bodies) (`f + E_*tau`, expressed in the body frame, about its origin) until it is `DQ(0)` or the simulation is reset / the one that is applied |
| `get_contact_wrench(body)` | The wrench of all the contacts of a body and what is attached below it, expressed in the body frame, about its origin |
| `get_/set_site_properties(name)`, `get_/set_camera_properties(name)`, `get_/set_light_properties(name)` | The pose, shape, color, etc. of a site, a camera or a light. They change at once, without recompiling the scene, and are kept by `reset_simulation()`, `edit_scene()` and `save_model()` |
| `get_/set_light_intensity(name)`, `get_/set_headlight_intensity()` | How bright a light is, or the light that moves with the camera, from 0 to 1 (see [Lights](visualization.md#lights)) |
| `get_floating_base_names()` | Bodies with a free joint |
| `get_base_pose(body)` / `set_base_pose(body, x)` | Floating-base pose as a unit dual quaternion (set: teleport) |
| `get_base_twist(body, frame)` / `set_base_twist(body, xi, frame)` | Floating-base twist in `WORLD_FRAME` (default, reference point at the world origin) or `BODY_FRAME` (reference point at the body origin) (set: teleport) |
| `set_camera_view(view)` / `get_camera_view()` | The point of view of the window: target, distance, azimuth and elevation |
| `fit_view(name, transition_time, type)` | Move the camera to see a body whole, with what hangs from it, or a site, a camera or a light. Empty name: the whole scene |
| `set_camera_tracking(body)` / `get_camera_tracking()` | Make the view follow a body (empty name: free view) / the body it follows |
| `set_view_camera(name)` / `get_view_camera()` | Look from a camera of the model (empty name: free view) / that camera |
| `set_orthographic_view(flag)` / `is_orthographic_view()` | Draw the window with an orthographic projection, instead of in perspective |
| `set_body_visible(body, flag, with_children)` / `is_body_visible(body)` / `show_all_bodies()` | Hide a body in the window or show it again, as its eye in the Scene panel / whether the window shows it / open all the eyes |
| `set_isolated_body(body)` / `get_isolated_body()` | Show only a robot, an object or a link (empty name: the others too) / the one that is isolated |
| `set_local_view(body)` / `get_local_view()` | Show only a body and what hangs from it, seen from near (empty name: go back to the view from before) / that body |
| `set_floor_mode(mode)` / `get_floor_mode()` | The [floor of the window](visualization.md#models-without-a-light-or-a-floor): that of the model (`MUJOCO`), a metric grid (`GRID`) or no preview floor (`OFF`) |
| `add_reference_frame(name, length, width, opacity, label)` / `remove_reference_frame(name)` | Create or remove a frame that is only drawn (no XML needed) |
| `set_reference_frame_pose(name, x)` / `get_reference_frame_pose(name)` | Pose of a reference frame as a unit dual quaternion |
| `add_trajectory(name, points, rgba, line_width)` | Draw a line through fixed points (pure quaternions, in the world) |
| `add_trail_trajectory(name, source_name, source, max_points, min_distance, rgba, line_width)` | Draw the trail of a `BODY`, a `SITE` or a `REFERENCE_FRAME`, with its last `max_points` points |
| `get_trajectory(name)` / `clear_trajectory(name)` / `remove_trajectory(name)` | Points of a trajectory or a trail / remove its points / remove it |
| `get_trajectory_names()` / `set_trajectory_style(name, rgba, line_width)` | Names of the trajectories and trails / their color and width |
| `set_trajectory_visible(name, flag)` / `is_trajectory_visible(name)` / `set_trajectories_visible(flag)` | Show or hide one / whether it is shown / show or hide all of them |
| `set_trail_length(name, max_points, min_distance)` / `clear_trails()` | How many points a trail keeps, and their distance / start all the trails again |
| `set_trail_style(name, style, radius, duration)` | Draw a trail as a `LINE`, or as the `AIR` behind a bullet in slow motion |
| `add_smoke(name, source_name, source, intensity, size, duration, rgb)` / `remove_smoke(name)` | [Smoke](visualization.md#smoke-and-sparks) that comes out of a `BODY`, a `SITE` or a `REFERENCE_FRAME`, only drawn / remove it |
| `get_/set_smoke_intensity(name)` / `set_smoke_enabled(name, flag)` / `is_smoke_enabled(name)` / `get_smoke_names()` | How dense the smoke is, from 0 to 1 / whether it comes out / the names of all |
| `emit_sparks(position, direction, intensity, speed)` | Make sparks jump from a point, only drawn |
| `emit_confetti(position, direction, intensity, speed, size)` | Throw [confetti](visualization.md#confetti) from a point, only drawn |
| `add_flame(name, source_name, source, intensity, size, rgb)` / `remove_flame(name)` | A [flame](visualization.md#flames) that rises from a `BODY`, a `SITE` or a `REFERENCE_FRAME`, only drawn / remove it |
| `get_/set_flame_intensity(name)` / `set_flame_enabled(name, flag)` / `is_flame_enabled(name)` / `get_flame_names()` | How high a flame is, from 0 to 1 / light it or put it out / whether it is lit / the names of all |
| `add_laser(name, source_name, source, intensity, rgb, width, range)` / `remove_laser(name)` | A [laser](visualization.md#lasers) along the z axis of a `BODY`, a `SITE` or a `REFERENCE_FRAME`, only drawn / remove it |
| `get_/set_laser_intensity(name)` / `set_laser_enabled(name, flag)` / `is_laser_enabled(name)` / `get_laser_names()` | How bright a laser is, from 0 to 1 / turn it on or off / whether it is on / the names of all |
| `get_laser_point(name)` / `get_laser_distance(name)` | Where a laser ends, in the world (a pure quaternion) / the distance to what it hits (m, -1: nothing) |
| `add_pen(name, source_name, source, rgba, width, range)` / `remove_pen(name)` | A [pen](visualization.md#pens) that draws on the surface that it touches, along the z axis of a `BODY`, a `SITE` or a `REFERENCE_FRAME` / remove it, with what it drew |
| `set_pen_enabled(name, flag)` / `is_pen_enabled(name)` / `is_pen_drawing(name)` / `set_pen_color(name, rgba)` / `get_pen_names()` | Whether a pen draws / whether it touches something now / the color of what it draws next / the names of all |
| `get_pen_strokes(name)` / `clear_pen(name)` | The points of what a pen drew, in the world (pure quaternions) / remove it |
| `add_arrow(name, source_name, source, vector, scale, rgba, width)` / `remove_arrow(name)` | An [arrow](visualization.md#arrows), e.g., a force, that starts at a `BODY`, a `SITE` or a `REFERENCE_FRAME`, only drawn / remove it |
| `set_arrow(name, vector)` / `get_arrow(name)` / `get_arrow_names()` | The vector of an arrow, in the world (a pure quaternion) / the names of all |
| `set_arrow_visible(name, flag)` / `is_arrow_visible(name)` | Show or hide an arrow / whether it is shown |
| `add_text(name, source_name, source, text, offset, size, rgba)` / `remove_text(name)` | A [text](visualization.md#texts) next to a `BODY`, a `SITE` or a `REFERENCE_FRAME`, that faces the camera, only drawn / remove it |
| `set_text(name, text)` / `get_text(name)` / `get_text_names()` | What a text says / the names of all |
| `set_text_visible(name, flag)` / `is_text_visible(name)` | Show or hide a text / whether it is shown |
| `add_callout(name, source_name, source, text, position, font_size, rgba)` / `remove_callout(name)` | A [callout](visualization.md#callouts): a text on the screen with a line to a `BODY`, a `SITE` or a `REFERENCE_FRAME`, which has a frame around it / remove it |
| `set_callout_text(name, text)` / `get_callout_text(name)` / `get_callout_names()` | What a callout says / the names of all |
| `set_callout_position(name, position)` / `set_callout_color(name, rgba)` / `set_callout_font_size(name, font_size)` / `set_callout_font(name, font)` | Its place in the 3D view, from `(0, 0)` to `(1, 1)` / its color / the size of its font / its [font](visualization.md#fonts): one of the library (`FONT::SANS`, `CONDENSED`, `SERIF`, `MONO`, `HANDWRITTEN`), or a `.ttf` or `.otf` file. Each one has its `get_`, and `get_callout_font_type(name)` is the font of the library, or `CUSTOM` |
| `set_callout_style(name, style)` / `get_callout_style(name)` | Its [style](visualization.md#styles-of-the-callouts): `CALLOUT_STYLE::FRAME`, `CARD`, `UNDERLINE` or `LABEL` |
| `set_callout_line_color(name, rgba)` / `set_callout_text_color(name, rgba)` / `reset_callout_colors(name)` | The color of its line, with its frame or its ring / that of its text / those of the style again. Each one has its `get_` |
| `set_callout_with_children(name, flag)` / `is_callout_with_children(name)` | Whether its frame is also around what hangs from the body, e.g., a whole robot |
| `set_callout_visible(name, flag)` / `is_callout_visible(name)` | Show or hide a callout / whether it is shown |
| `add_screen_text(name, text, position, font_size, rgba)` / `remove_screen_text(name)` | A [text on the screen](visualization.md#texts-on-the-screen), e.g., a title / remove it |
| `set_screen_text(name, text)` / `get_screen_text(name)` / `get_screen_text_names()` | What it says / the names of all |
| `set_screen_text_position()`, `_color()`, `_font_size()`, `_font()`, `_visible()` | The same as those of a callout |
| `add_measurement(name, body, other_body, type, rgba)` / `remove_measurement(name)` | A [line with the distance](visualization.md#measurements) between two bodies, between their `SURFACES` or their `ORIGINS`, only drawn / remove it |
| `get_measurement(name)` / `get_measurement_names()` | What it measures now, as `get_distance()` / the names of all |
| `add_measurement(name, body, other_body, type, from, to, rgba)` | Choose `BODY_SCOPE::BODY` or `BODY_SCOPE::BRANCH` independently for each end. Color is optional |
| `set_measurement_scopes(name, from, to)` / `get_measurement_scopes(name)` | Change both ends together or get their choices as `MeasurementScopes` |
| `set_measurement_type(name, type)` / `get_measurement_type(name)` | Between what it measures |
| `set_measurement_color(name, rgba)` / `get_measurement_color(name)` | The color and the opacity of a measurement |
| `set_measurement_visible(name, flag)` / `is_measurement_visible(name)` | Show or hide a measurement / whether it is shown |
| `add_zone(name, source_name, source, shape, size, rgba, pose)` / `remove_zone(name)` | A [zone](visualization.md#zones): a transparent `SPHERE`, `BOX`, `CYLINDER` or `PLANE` that moves with a `BODY`, a `SITE` or a `REFERENCE_FRAME`, only drawn / remove it |
| `set_zone_size(name, size)` / `get_zone_size(name)` / `get_zone_names()` | The size of a zone, which depends on its shape / the names of all |
| `set_zone_color(name, rgba)` / `get_zone_color(name)` | The color and the opacity of a zone |
| `set_zone_visible(name, flag)` / `is_zone_visible(name)` | Show or hide a zone / whether it is shown |
| `set_zone_listed(name, flag)` / `is_zone_listed(name)` | Whether the panels list a zone (the default). It is drawn anyway |
| `add_ghost(name, bodyname, rgba)` / `remove_ghost(name)` | A [ghost](visualization.md#ghosts): a transparent copy of a robot with other joint positions, e.g., the desired ones, only drawn / remove it |
| `set_ghost_joint_positions(name, jointnames, positions)` / `get_ghost_joint_positions(name, jointnames)` | The positions of its joints: those that were not set are those of the robot |
| `set_ghost_base_pose(name, pose)` / `get_ghost_body_pose(name, bodyname)` | Set where the base of a ghost is, e.g., of a humanoid / where one of its bodies is |
| `set_ghost_color(name, rgba)` / `get_ghost_color(name)` | The color and the opacity of a ghost |
| `set_ghost_visible(name, flag)` / `is_ghost_visible(name)` / `get_ghost_names()` | Show or hide a ghost / whether it is shown / the names of all |
| `add_point_cloud(name, source_name, source, points, point_size, rgba, pose)` / `remove_point_cloud(name)` | A [point cloud](visualization.md#point-clouds) that moves with a `BODY`, a `SITE` or a `REFERENCE_FRAME`, only drawn / remove it |
| `set_point_cloud(name, points, colors)` / `get_point_cloud(name)` / `get_point_cloud_names()` | Its points, and their colors if they have their own ones / the names of all |
| `set_point_cloud_visible(name, flag)` / `is_point_cloud_visible(name)` | Show or hide a point cloud / whether it is shown |
| `set_layer(type, name, layer)` / `get_layer(type, name)` | Move an element, e.g., a zone, a body, a camera or a light, to a [layer](visualization.md#layers), which is created if it does not exist / its layer (`"default"` at first) |
| `set_layer_visible(layer, flag)` / `is_layer_visible(layer)` | Show or hide everything in a layer at once / whether it is shown |
| `add_layer(layer)` / `remove_layer(layer)` / `get_layer_names()` | Add an empty layer (`set_layer()` also creates them) / remove a layer: what it has goes to `"default"` / the names of all |
| `set_annotations_in_cameras(flag)` / `are_annotations_in_cameras()` | Whether the images of the cameras have the arrows, the texts, the measurements, the zones, the ghosts and the point clouds (the default) |
| `set_particles_in_cameras(flag)` / `are_particles_in_cameras()` | Whether the images of the cameras have the smoke, the flames, the sparks, the confetti, the lasers and the ink of the pens (the default) |
| `get_center_of_mass(body)` | Center of mass of a body and everything attached below it, in the world (a pure quaternion) |
| `add_center_of_mass(body, radius, opacity, project_on_ground, projection_radius)` / `remove_center_of_mass(body)` | Draw it, with its projection onto the ground / stop drawing it |
| `get_contacts(body)` | Contact points of a body and everything attached below it: the other body, the point, the normal, the force and the distance |
| `get_distance(body, other_body)` | Shortest distance between two bodies and everything attached below them, and their closest points |
| `get_distance(body, other_body, from, to)` | Choose `BODY_SCOPE::BODY` or `BODY_SCOPE::BRANCH` independently for each end of the [distance](visualization.md#distances) |
| `get_support_polygon(body)` | Support polygon of a robot, given its floating base: its vertices in the world (pure quaternions) |
| `get_stability_margin(body)` | Horizontal distance from the center of mass to the border of the support polygon, negative outside |
| `add_support_polygon(body, opacity)` / `remove_support_polygon(body)` | Draw it / stop drawing it |
| `get_harness_names()` / `get_harness(body)` / `set_harness(body, harness)` | The bodies with a [harness](simulation.md) / all the values of one / change them |
| `set_weld_enabled(name, flag)` / `is_weld_enabled(name)` / `get_weld_names()` | Hold the bodies of a weld as they are now, or release them / whether they are held / names of the welds |
| `add_plugin(name, plugin)` / `remove_plugin(name)` / `get_plugin_names()` | Add an object that adds something to the simulator, e.g., the connection to a robot driver, or a controller that runs before each step (see [Plugins](plugins.md)) / stop it and remove it / names of the plugins |
| `load_plugin(name, file)` | Load a plugin from its own library and add it (see [Plugins in a library](plugins.md#plugins-in-a-library)). It runs the code of that file |
| `load_mujoco_plugins(path)` | Load the [plugins of MuJoCo](plugins.md#the-plugins-of-mujoco) of a library, or of a folder, for the models that need them. Those that come with MuJoCo do not need it |
| `set_plugin_setting(plugin, setting, value)` / `get_plugin_setting(plugin, setting)` / `get_plugin_settings(plugin)` | Change a setting of a plugin, which is saved with the scene (see [Settings](plugins.md#settings)) / its value / all of them, with their descriptions and limits |
| `press_plugin_button(plugin, button)` / `get_plugin_items(plugin)` | Press a button of a plugin / its buttons, and the values and the drawings that it shows (see [Buttons, values and drawings](plugins.md#buttons-values-and-drawings)) |
| `get_recent_plugins()` / `clear_recent_plugins()` | The files of the plugins that were loaded last / forget them |
| `set_view_mode(mode)` / `get_view_mode()` | How the window draws the scene: `WIREFRAME`, `NORMAL`, `DYNAMIC`, `COLLISION` or `REALISTIC` (see [View modes](visualization.md#view-modes)) / the current mode, also if it was chosen in the GUI |
| `set_view_option(option, flag)` / `get_view_option(option)` | Show or hide shadows, joints, contact points, lights, ... (see [What is shown](visualization.md#what-is-shown)) / whether it is shown |
| `set_view_frames(frames)`, `set_view_labels(labels)`, `set_view_group(type, group, flag)`, and their `get_` | The elements whose frames are drawn / whose names are written / the groups of geometries, sites and joints that are shown |
| `set_center_of_mass_size(mode, value)` / `get_center_of_mass_size()` | [Sphere size](visualization.md#center-of-mass) for all robots, as a scale or a radius in meters |
| `set_ground_projection_size(mode, value)` / `get_ground_projection_size()` | Independent size of the ground projection discs |
| `set_wireframe_view`, `set_joint_view`, `set_contact_view`, `set_center_of_mass_view`, `set_support_polygon_view`, `set_site_frame_view` | Shorthands of the most common ones |
| `set_gui_enabled(flag)` / `is_gui_enabled()` / `is_gui_available()` | Show or hide the [GUI](gui.md) of the viewer (shown by default) / whether it is shown / (static) always `true`, kept for older programs |
| `set_editor_enabled(flag)` / `is_editor_enabled()` | Make the GUI an [editor](gui.md#editor) of models, as `mujoco_stage_editor` (off by default) / whether it is one |
| `set_panel_visible(panel, flag)` / `is_panel_visible(panel)` / `reset_panels()` | Show or hide a panel of the GUI / whether it is shown / put them in their places |
| `show_help(topic)` / `get_help()` | Open the [help window](gui.md#adding-and-changing-objects) of a submenu of the Add menu (`HELP::NONE` closes it) / what it explains |
| `set_large_tools_enabled(flag)` / `is_large_tools_enabled()` | Make the buttons of the [bars of the 3D view](gui.md#the-bars-of-the-3d-view) large (by default, they are small) / whether they are |
| `show_assistant_message(text, type)` / `show_assistant_message(text, type, cappy)` | Make [Cappy](gui.md#cappy-the-assistant), the assistant of the GUI, say something / with the capybara that you choose. It is also in the Messages panel |
| `show_assistant_tip()` / `close_assistant_tip()` / `get_assistant_tip()` | Ask Cappy for a tip / close it / what it says now |
| `log_message(text, type)` / `get_messages()` / `clear_messages()` | Write a message in the Messages panel of the GUI / those of the program, the window and MuJoCo (see [Messages](gui.md#messages)) / forget them |
| `select(name, type)` / `get_selected_body()` | Select a body, a site, a camera, a light or a joint in the GUI (empty name: nothing) / the selected body |
| `plot(name, value)` | Plot a number or a vector of the program in the [Plots](gui.md#plots) panel of the GUI |
| `plot_joint(name, signal)` / `plot_sensor(name)` | Plot the position, the velocity or the force of a joint / a sensor, at every step |
| `remove_plot(name)` / `remove_plots()` / `set_plot_time(seconds)` / `set_plots_frozen(flag)` / `save_plots(file)` | Remove plots / the time that they show / freeze them / save them in a `.csv` file |
| `save_screenshot(file, area)` | Save an image of the window, or only of the 3D view (`.png`) |
| `set_image_renderer(renderer)` / `get_image_renderer()` | Render the screenshots, the videos and all the cameras as the window (`CLASSIC`) or with [Filament](gui.md#realistic-images) (`FILAMENT`) |
| `is_renderer_available(renderer)` | (static) Whether the library and the computer have it |
| `start_recording(file, fps, area)` / `stop_recording()` / `is_recording()` | Record the window in a video (`.mp4` or `.gif`, with ffmpeg) / complete it / whether it is being recorded |

`SceneBuilder`:

| Method | Description |
|---|---|
| `SceneBuilder(name)` | An empty scene with a sky and a headlight (timestep 0.002 s, `IMPLICITFAST` integrator) |
| `set_timestep(dt)` / `set_integrator(integrator)` / `set_gravity(g)` | Physics options of the scene. The gravity is a pure quaternion (default: `-9.81*k_`), and `DQ(0)` removes it |
| `add_floor(name)` | An infinite checkered floor at z = 0 |
| `set_sky(images)` | The sky: six PNG images around the scene, instead of the blue gradient |
| `add_light(name, position, direction, directional, parent)` | A spot or directional light, on a body (or in the world) |
| `add_box/sphere/cylinder/capsule(name, x, sizes..., body, rgba, mass, parent)` | A primitive object, `FIXED`, `KINEMATIC` or `FREE`, or `FIXED` to the body `parent` |
| `add_mesh(name, x, file, body, rgba, mass, scale, parent, origin)` | An object from an STL, OBJ or MSH file, stored in the scene (it collides as its convex hull). `origin` is the point of the file placed at `x` |
| `add_plane(name, x, half_sizes, body, rgba)` | A plane, `FIXED` or `KINEMATIC`, with its normal along the z axis of `x` (its contacts are infinite) |
| `add_terrain(name, x, heights, resolution, rgba)` | An uneven terrain, from a matrix with its heights on a grid centered at `x` |
| `attach_body(name, x, parent)` | Move an object or a robot, with everything on it, to another body. See [Making a robot](scene_builder.md#making-a-robot) |
| `add_joint(name, body, type, position, axis)` | A joint (`HINGE`, `SLIDE` or `BALL`) between a body and the one that carries it |
| `set_joint_axis(name, position, axis)` / `set_joint_limits(name, min, max)` | Where its axis is, in the frame of its body / between which positions it moves (rad or m) |
| `set_joint_damping/friction/armature(name, value)` | Its damping / its dry friction / the inertia of its motor |
| `add_actuator(name, joint, type, gain, damping)` | What moves a joint: a `MOTOR`, or an actuator of `POSITION` or `VELOCITY` |
| `set_actuator_gains(name, gain, damping)` | Change the gains of an actuator, also of one of a robot |
| `set_home_positions(joints, q)` | Where the joints are at the "home" keyframe, held there by their actuators of `POSITION` |
| `add_geometry(body, shape, size, pose, rgba, mass)` | One more shape for a body, which moves with it. It returns its number in the body |
| `set_geometry_shape(body, geometry, shape, size)` / `set_geometry_pose(body, geometry, pose)` | Change one of the geometries of a body, by its number / place it, in the frame of the body |
| `remove_geometry(body, geometry)` | Remove one of the geometries of a body, but not its only one |
| `add_connection(name, site, other_site)` | Keep two sites at the same point, to [close a kinematic chain](scene_builder.md#closed-chains) |
| `add_weld(name, body, other_body)` | A weld between two bodies, disabled at first (see `set_weld_enabled()`) |
| `set_friction(body, friction)` | Sliding friction of the contacts of a body, or of the floor |
| `set_color(name, rgba, geometry)` | The color of an object, a body of a robot or a geometry (e.g., the floor). `geometry` is the number of only one of the geometries of the body |
| `set_material(name, metallic, roughness)` | What a body, a geometry (e.g., the floor) or a site looks made of in the [images of Filament](gui.md#realistic-images) |
| `set_material(name, material)` | The same, with one of a list: `POLISHED_METAL`, `BRUSHED_METAL`, `METALLIC_PAINT`, `GLOSSY_PLASTIC`, `MATTE_PLASTIC`, `RUBBER`, `CRYSTAL` (transparent) or `GOLD` (with its color) |
| `set_texture(name, file, repeat)` | A PNG image on a body, a geometry (e.g., the floor) or a site, repeated along each side. An empty file removes it |
| `set_texture_repeat(name, repeat)` | How many times its image, and the maps below, are repeated |
| `set_normal_map(name, file)` | Its relief in the [images of Filament](gui.md#realistic-images): a normal map (PNG, of the OpenGL kind) |
| `set_roughness_map(name, file)` | How rough it is in each point of those images: a PNG image, from black (polished) to white (matte) |
| `add_site(name, x, size, rgba, parent)` | A site (a frame without physics), on a body (or in the world), shown as a sphere |
| `add_site(name, x, shape, size, rgba, parent)` | A site shown as a capsule, a cylinder, an ellipsoid or a box |
| `attach_site(name, x, parent)` / `attach_camera(name, x, parent)` | Move a site, with its sensors, or a camera to another body |
| `attach_light(name, position, direction, parent)` | Move a light to another body |
| `add_imu(name, x, parent)` / `add_rangefinder(name, x, parent)` | An IMU / a rangefinder (along its z axis), on a body (or in the world) |
| `add_force_torque_sensor(name, x, body)` | A force/torque sensor on a body, which measures the wrench from its parent body |
| `add_camera(name, x, parent, fovy, width, height)` | A camera on a body (or in the world), looking along the -z axis of its pose |
| `look_at(position, target, up)` | (static) The pose of a camera at `position` that looks at `target` |
| `add_touch_sensor(name, x, half_sizes, parent)` | A touch sensor: the normal force of the contacts inside a box, on a body (or in the world) |
| `add_robot(robot, prefix, x, parent)` | A robot (e.g., of the robots library), placed at `x` in the world, or mounted at `x` on the body `parent`; returns its description in the scene |
| `add_robot_from_file(file, prefix, x, parent, root_body)` | A robot from an MJCF file, with its meshes and textures. `root_body` chooses it if the file has more bodies attached to its world |
| `add_model_from_file(file, prefix, x)` | All the bodies of an MJCF file, e.g., a robot or a table with objects, with its world frame at `x`; returns the names of those attached to the world |
| `remove(name, type)` | Remove an object, site, sensor (by its site), camera, light, weld, the floor, a robot (by its prefixed root body), a joint or an actuator |
| `rename(name, new_name, type)` | Rename a body, a site, a camera, a light, a joint or an actuator, wherever the scene uses it |
| `duplicate(name, x, type)` | Add a copy of an object, a robot, a site, a camera or a light at `x`; returns its name |
| `scale(name, factors)` / `scale(name, factor)` | Make an object, also with meshes, or a site larger or smaller, with the same density: not a robot, a floor or an environment |
| `set_shape(name, shape, size)` / `set_mass(name, mass)` / `set_body(name, body)` | Change an object: its shape and size / its mass, also with several geometries / whether it is `FIXED`, `KINEMATIC` or `FREE` |
| `build()` | The scene as a `Model`, with a "home" keyframe |
