/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/


#pragma once
#include <dqrobotics/DQ.h>
#include <mujoco_stage/Model.h>
#include <mujoco_stage/PluginItem.h>
#include <mujoco_stage/PluginSetting.h>
#include <mujoco_stage/SceneBuilder.h>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace mujoco_stage
{

class Plugin;

/**
 * @brief Loads a MuJoCo model, simulates it (in real time or step by step) and draws it in a window,
 *        with the poses, twists and wrenches given as DQ Robotics types.
 *
 * Example:
 * @code
 * const RobotDescription robot = GenericManipulatorRobot::description();
 * Simulator sim;
 * sim.load_model(robot.model);  // or, for your own model file: sim.load_model("my_robot.xml")
 * sim.reset_simulation(robot.home_keyframe);
 * sim.start_simulation();       // the physics runs in real time in its own thread
 * sim.set_control_period(0.002);  // your control loop: 500 Hz
 * while (!sim.should_close_window())
 * {
 *     DQ x = sim.get_site_pose(robot.end_effector_sites.at(0));
 *     sim.set_joint_target_positions(robot.joint_names, controller(x));
 *     sim.wait_for_next_cycle();
 * }
 * sim.stop_simulation();
 * @endcode
 */
class Simulator
{
public:
    /**
     * @brief Whether the simulation has a window.
     *
     * - WINDOW: load_model() opens a window, which a viewer thread draws at 60 Hz.
     * - HEADLESS: no window is opened. Use it to run simulations without a display (e.g.,
     *   automated tests, CI, or batch experiments).
     */
    enum class DISPLAY
    {
        WINDOW,
        HEADLESS
    };
    using RENDERING = DISPLAY;  ///< Its old name, for the programs that use it

    /**
     * @brief Frame in which a twist is expressed (see get_base_twist() and set_base_twist()).
     *
     * - WORLD_FRAME: world frame, reference point at the world origin (x_dot = 0.5*xi*x).
     * - BODY_FRAME: body frame, reference point at the body origin (x_dot = 0.5*x*xi).
     */
    enum class REFERENCE_FRAME
    {
        BODY_FRAME,
        WORLD_FRAME
    };

    /**
     * @brief How a camera renders its images (see start_camera()).
     *
     * - FULL: as the viewer, with shadows, reflections and the skybox.
     * - FAST: without them: about 2 times faster on a GPU, and 3 times faster with software rendering.
     */
    enum class CAMERA_QUALITY
    {
        FULL,
        FAST
    };

    /**
     * @brief What is saved in a screenshot or a video (see save_screenshot() and start_recording()).
     *
     * - WINDOW: the whole window, as it is shown.
     * - VIEW_3D: only the 3D view, without the panels of the GUI, the gizmos and the text of the profiler.
     */
    enum class CAPTURE_AREA
    {
        WINDOW,
        VIEW_3D
    };

    /**
     * @brief What renders the images: screenshots, videos and cameras (see set_image_renderer()).
     *
     * - CLASSIC: as the window.
     * - FILAMENT: physically based, with materials that look like metal, plastic, etc., and softer shadows. It needs a
     *   library built with it (see is_renderer_available()).
     */
    enum class RENDERER
    {
        CLASSIC,
        FILAMENT
    };

    /**
     * @brief How the 3D view is divided to show also what some cameras see (see set_view_layout()).
     *
     * - SINGLE: it is not divided.
     * - SIDE_BY_SIDE: a camera on the right.
     * - STACKED: a camera below.
     * - ONE_AND_TWO: two cameras on the right, one over the other.
     * - FOUR: three cameras, in a grid with the 3D view.
     */
    enum class LAYOUT
    {
        SINGLE,
        SIDE_BY_SIDE,
        STACKED,
        ONE_AND_TWO,
        FOUR
    };

    /**
     * @brief What the help window of the GUI explains: a submenu of its Add menu (see show_help()).
     */
    enum class HELP
    {
        NONE,  ///< the window is closed
        OBJECT,
        JOINT,
        ACTUATOR,
        GEOMETRY,  ///< the shapes of a body
        CONNECTION,
        SITE,
        SENSOR,
        LIGHT,
        TEXT  ///< the callouts and the texts on the screen
    };

    /**
     * @brief The font of a text on the screen or of a callout (see set_callout_font()). They are in the library.
     */
    enum class FONT
    {
        SANS,         ///< the default: Roboto
        CONDENSED,    ///< narrow and bold, e.g., for a title: Roboto Condensed
        SERIF,        ///< as that of a book: Liberation Serif
        MONO,         ///< all its letters have the same width, e.g., for a number that changes: Cousine
        HANDWRITTEN,  ///< as written by hand: Comic Neue
        CUSTOM        ///< that of a file. Only returned: give the file instead
    };

    /**
     * @brief How the window draws the scene (see set_view_mode()).
     *
     * - WIREFRAME: the edges of the geometries.
     * - NORMAL: as the model defines it.
     * - DYNAMIC: each body with the color of how it moves: by the physics (green), by the program
     *   (kinematic, purple), or not at all (fixed, gray and translucent; the ground, darker). It shows the
     *   centers of mass and the support polygons of the robots, which can be hidden with set_view_option().
     * - COLLISION: only the geometries that can collide, also if the model hides them. The meshes are
     *   drawn as MuJoCo uses them: their convex hulls.
     * - REALISTIC: as NORMAL, but drawn with RENDERER::FILAMENT. It needs a library built with it (see
     *   is_renderer_available()).
     */
    enum class VIEW_MODE
    {
        WIREFRAME,
        NORMAL,
        DYNAMIC,
        COLLISION,
        REALISTIC
    };

    /// How to size the markers drawn by set_center_of_mass_view().
    enum class MARKER_SIZE_MODE
    {
        MODEL,  ///< use the scene scale shared by all robots (library default)
        AUTO,   ///< scale each robot by its own mean link size
        MANUAL  ///< use a fixed radius in meters
    };

    /// Size of the center of mass sphere or its ground projection disc.
    struct MarkerSize
    {
        MARKER_SIZE_MODE mode = MARKER_SIZE_MODE::MODEL;  ///< how to interpret value
        double value = 1.0;  ///< positive scale for MODEL or AUTO, radius in meters for MANUAL
    };

    /// The floor of the 3D view, without changing the model or its collisions (see set_floor_mode()).
    enum class FLOOR_MODE
    {
        MUJOCO,  ///< the model floor, or preview tiles when the model has no plane or height field
        GRID,    ///< a metric grid at z = 0 on a gray background
        OFF      ///< only the floor of the model, if any
    };

    /**
     * @brief What the window can draw (see set_view_option()), as the checkboxes of the Visualization panel of the GUI.
     *
     * - SHADOWS, REFLECTIONS, SKYBOX, HAZE, FOG: effects of the rendering.
     * - JOINTS, ACTUATORS, INERTIAS, CONTACT_POINTS, CONTACT_FORCES, TENDONS, RANGEFINDERS, CONSTRAINTS:
     *   the elements of the model with that name.
     * - CAMERAS: those of the model, as pyramids with the shape of what they see, and a triangle that points up. They are only drawn.
     * - LIGHTS: those of the model: a cone with the angle of a spotlight, a sun with a line towards where a directional light shines, or a
     *   circle with rays. They are only drawn too. A light that is an image around the scene is nowhere, so it is not drawn.
     * - SENSORS: those on the sites of the model, by what they measure: an IMU is a chip; a force-torque sensor, a flange with an arrow; a
     *   rangefinder, waves; a touch sensor, a target; and any other one, a crosshair. They are seen through the bodies, since most of them are inside
     *   one. To turn it off hides their sites too, with their frames and rays.
     * - JOINT_AXES: the hinge, slide and ball joints, with an arrow around or along their axes. They are seen through the bodies, and not JOINTS,
     *   which are the cylinders of MuJoCo.
     * - TRANSPARENT: the moving bodies are translucent.
     * - CONVEX_HULLS: the meshes that collide are drawn as their convex hulls.
     * - STATIC_BODIES: the bodies that are fixed to the world.
     * - TEXTURES: of the materials.
     * - PERTURBED_BODY, PERTURBATION_FORCES: the body dragged with the mouse, and the force on it.
     * - CENTERS_OF_MASS: that of each robot (see set_center_of_mass_view()), and GROUND_PROJECTIONS, their projections.
     * - SUPPORT_POLYGONS: that of each robot with a floating base (see set_support_polygon_view()).
     * - PREVIEW_ENVIRONMENT: a light, a floor and a background, each one only if the model does not have it, as most files
     *   of robots. They are only drawn: they are not saved in the model, and nothing collides with that floor.
     *   set_floor_mode() chooses the floor independently.
     * - WORLD_AXES: the X axis (red) and the Y axis (green) of the world, which cross at its origin, as in Blender. They are only
     *   drawn too.
     * - MOVE_GUIDE: while something is dragged with Move in the GUI, a vertical dashed line from it to the first surface below, with a circle
     *   there and the position of its origin in the world.
     */
    enum class VIEW_OPTION
    {
        SHADOWS,
        REFLECTIONS,
        SKYBOX,
        HAZE,
        FOG,
        JOINTS,
        ACTUATORS,
        INERTIAS,
        CONTACT_POINTS,
        CONTACT_FORCES,
        TRANSPARENT,
        CONVEX_HULLS,
        CAMERAS,
        LIGHTS,
        TENDONS,
        RANGEFINDERS,
        CONSTRAINTS,
        STATIC_BODIES,
        TEXTURES,
        PERTURBED_BODY,
        PERTURBATION_FORCES,
        CENTERS_OF_MASS,
        GROUND_PROJECTIONS,
        SUPPORT_POLYGONS,
        PREVIEW_ENVIRONMENT,
        WORLD_AXES,
        SENSORS,
        JOINT_AXES,
        MOVE_GUIDE
    };

    /**
     * @brief The elements whose frames are drawn (see set_view_frames()).
     */
    enum class VIEW_FRAMES
    {
        NONE,
        BODIES,
        GEOMETRIES,
        SITES,
        CAMERAS,
        LIGHTS,
        CONTACTS,
        WORLD
    };

    /**
     * @brief The elements whose names, or values, are written in the view (see set_view_labels()).
     */
    enum class VIEW_LABELS
    {
        NONE,
        BODIES,
        JOINTS,
        GEOMETRIES,
        SITES,
        CAMERAS,
        LIGHTS,
        TENDONS,
        ACTUATORS,
        CONSTRAINTS,
        FLEXES,
        SKINS,
        SELECTION,
        SELECTION_POINT,
        CONTACTS,
        CONTACT_FORCES,
        ISLANDS
    };

    /**
     * @brief The elements that MuJoCo has in groups, from 0 to 5, to show or hide them (see set_view_group()).
     */
    enum class VIEW_GROUP
    {
        GEOMETRIES,
        SITES,
        JOINTS
    };

    /**
     * @brief What can be in a layer (see set_layer()): the bodies, the cameras, the lights and the sensors of the model, and the elements that are only drawn.
     */
    enum class LAYER_ELEMENT
    {
        REFERENCE_FRAME,
        TRAJECTORY,  ///< also the trails
        ARROW,
        TEXT,
        ZONE,
        GHOST,
        POINT_CLOUD,
        BODY,        ///< an object or a robot: the body and what hangs from it
        CAMERA,      ///< of the model. Only its drawing is hidden (see VIEW_OPTION::CAMERAS): it has the same images
        LIGHT,       ///< of the model. Only its drawing is hidden (see VIEW_OPTION::LIGHTS): it shines the same
        SENSOR,      ///< of the model: a site with sensors, by the name of the site. Only its drawing is hidden: it measures the same
        MEASUREMENT,  ///< a distance of add_measurement()
        SCREEN_TEXT,
        CALLOUT
    };

    /**
     * @brief How a callout looks (see set_callout_style()). "Its color" is that of set_callout_color(). The line to the object and the text can
     *        have others: see set_callout_line_color() and set_callout_text_color().
     */
    enum class CALLOUT_STYLE
    {
        FRAME,      ///< the corners of a frame around the object, and all the text with its color: the default
        CARD,       ///< the text on a dark card, with a bar of its color at a side
        UNDERLINE,  ///< the text with a thick line of its color, without a card
        LABEL       ///< the first line of the text on a dark card, and the others on a label of its color
    };

    /**
     * @brief Between what the distance of two bodies is measured (see add_measurement()).
     */
    enum class MEASUREMENT
    {
        SURFACES,  ///< the closest points of the bodies, as get_distance(): the free space between them
        ORIGINS    ///< the origins of their frames, e.g., the center of a box
    };

    /// Which surfaces to consider at one end of get_distance() or add_measurement().
    enum class BODY_SCOPE
    {
        BODY,    ///< Only this body's own geometries.
        BRANCH   ///< Include descendants unless the other end belongs to this branch.
    };

    /// The choices for SURFACES, kept even when measuring ORIGINS.
    struct MeasurementScopes
    {
        BODY_SCOPE from = BODY_SCOPE::BRANCH;  ///< First body of add_measurement().
        BODY_SCOPE to = BODY_SCOPE::BRANCH;    ///< Second body of add_measurement().
    };

    /**
     * @brief The point of view of the window (see set_camera_view()): it looks at a point from a distance.
     */
    struct CameraView
    {
        DQ_robotics::DQ target{0};  ///< the point it looks at: a pure quaternion, in meters, in the world
        double distance = 2;        ///< from the target, in meters
        double azimuth = 90;        ///< of the direction it looks along, in degrees: 0 along the x axis, 90 along y
        double elevation = -45;     ///< of that direction, in degrees: negative to look down, -90 from above
    };

    /**
     * @brief The panels of the GUI, its bars, and its gizmo to turn the view (see set_panel_visible()).
     */
    enum class PANEL
    {
        SCENE,
        PROPERTIES,
        JOINTS,
        SENSORS,
        VISUALIZATION,
        PROFILER,
        PLOTS,
        NAVIGATION_GIZMO,  ///< the axes that turn the view, with the buttons below them that zoom, move and rotate it
        MESSAGES,
        LIBRARY,  ///< the objects of SceneBuilder::add_asset() the models of add_library_folder() and the robots of
                  ///< add_library_robot(), with an image. Only an editor shows it at first
        PHYSICS,  ///< the integrator and the timestep of the model. Only an editor has it (see set_editor_enabled())
        ASSISTANT,  ///< Cappy, a capybara over the 3D view that gives tips and explains errors. Only an editor shows it at first
        LAYERS,  ///< the layers of set_layer(), to show and hide them. It is not shown at first
        PLUGINS,  ///< the settings of the plugins. It is only there while a plugin has some
        TOOLS,  ///< the bar on the left of the 3D view, to select, move, rotate, scale and measure the objects
        VIEW_MODES,  ///< the bar above the 3D view, to choose how it is drawn (see set_view_mode())
        MENU_BAR,  ///< the menus, and the buttons that start and stop the simulation, etc. The window has no control to show it again
        STATUS_BAR  ///< the time, the speed, etc., below the panels
    };

    /**
     * @brief How important a message is (see log_message()).
     */
    enum class MESSAGE
    {
        INFO,
        WARNING,
        FAILURE
    };

    /**
     * @brief The capybaras of Cappy, the assistant of the GUI (see show_assistant_message()).
     */
    enum class CAPPY
    {
        COFFEE,   ///< with glasses, and a coffee on its head: when it says nothing
        TIPS,     ///< with a sign that says TIPS
        NOTES,    ///< with a notebook
        WARNING,  ///< with a warning sign
        NEWTON,   ///< dressed as Isaac Newton: about physics
        CELEBRATING,  ///< with its arms up, and confetti: for good news
        GAUSS,        ///< dressed as Carl Friedrich Gauss: about mathematics
        MOZART,       ///< dressed as Wolfgang Amadeus Mozart: about music
        BEETHOVEN     ///< dressed as Ludwig van Beethoven, with a musical note
    };

    /**
     * @brief A message of the Messages panel (see get_messages()).
     */
    struct LogMessage
    {
        MESSAGE type = MESSAGE::INFO;
        std::string text;
        std::string details;  ///< e.g., the reason of a failure
        double time = 0;      ///< of the simulation, in seconds, the first time
        int count = 1;        ///< how many times in a row it was repeated
    };

    /**
     * @brief What is plotted of a joint (see plot_joint()): its position or its velocity, with the ones that its actuator
     *        moves it to, or the force of the actuator.
     */
    enum class JOINT_SIGNAL
    {
        POSITION,
        VELOCITY,
        FORCE
    };

    /**
     * @brief What the actuator of a joint takes as its command (see get_joint_actuator()).
     *
     * - NONE: the joint has no actuator.
     * - FORCE: a force or a torque, as a `<motor>`. See set_joint_target_forces().
     * - POSITION: as a `<position>`. See set_joint_target_positions().
     * - VELOCITY: as a `<velocity>` or an `<intvelocity>`. See set_joint_target_velocities().
     * - OTHER: e.g., a muscle, or one of a plugin of MuJoCo.
     */
    enum class JOINT_ACTUATOR
    {
        NONE,
        FORCE,
        POSITION,
        VELOCITY,
        OTHER
    };

    /**
     * @brief How a harness pulls its body (see add_harness()).
     *
     * - ROPE: only when it is taut (longer than its length), and it never pushes.
     * - SPRING: towards its length, also pushing (as the elastic band of unitree_mujoco).
     */
    enum class HARNESS_TYPE
    {
        ROPE,
        SPRING
    };

    /**
     * @brief The values of a harness (see add_harness(), get_harness() and set_harness()).
     */
    struct Harness
    {
        DQ_robotics::DQ anchor{0};      ///< the point of the world it hangs from: a pure quaternion, in meters
        double length = 0;              ///< in meters
        double stiffness = 200;         ///< in N/m
        double damping = 100;           ///< in N s/m
        HARNESS_TYPE type = HARNESS_TYPE::ROPE;
        DQ_robotics::DQ attachment{0};  ///< where it holds the body: a pure quaternion, in the frame of the body
        double swing_damping = 0.5;     ///< in 1/s
        bool enabled = true;            ///< false: the body is released
    };

    /**
     * @brief The values of a site (see get_site_properties() and set_site_properties()).
     */
    struct SiteProperties
    {
        DQ_robotics::DQ pose{1};  ///< in the frame of its body
        SceneBuilder::SITE_SHAPE shape = SceneBuilder::SITE_SHAPE::SPHERE;
        Eigen::Vector3d size{0.02, 0.02, 0.02};  ///< in meters, as SITE_SHAPE describes
        Eigen::Vector4d rgba{1, 0, 0, 0.5};
    };

    /**
     * @brief The values of a camera of the model (see get_camera_properties() and set_camera_properties()).
     */
    struct CameraProperties
    {
        DQ_robotics::DQ pose{1};  ///< in the frame of its body. It looks along the -z axis
        double fovy = 45;         ///< its vertical field of view, in degrees
    };

    /**
     * @brief The values of a light (see get_light_properties() and set_light_properties()).
     */
    struct LightProperties
    {
        DQ_robotics::DQ position{0};                ///< in the frame of its body, in meters
        DQ_robotics::DQ direction{0, 0, 0, -1};     ///< in the frame of its body
        bool directional = false;                   ///< as the sun, instead of a spot light
        bool enabled = true;
        bool shadows = true;
        double cutoff = 45;                         ///< of a spot light: half of the angle of its cone, in degrees
        Eigen::Vector3d color{0.7, 0.7, 0.7};
    };

    /**
     * @brief The shape of a zone (see add_zone()), and what its size is, in meters:
     *
     * - SPHERE: the radius.
     * - BOX: half of its size along x, y and z.
     * - CYLINDER: the radius, and half of its length, along z.
     * - PLANE: a rectangle, with its normal along z: half of its size along x and y.
     */
    enum class ZONE
    {
        SPHERE,
        BOX,
        CYLINDER,
        PLANE
    };

    /**
     * @brief What a trail follows (see add_trail_trajectory()): the origin of a body, a site, or a reference
     *        frame (see add_reference_frame()).
     */
    enum class TRAIL_SOURCE
    {
        BODY,
        SITE,
        REFERENCE_FRAME
    };

    /**
     * @brief How a trail is drawn (see set_trail_style()).
     */
    enum class TRAIL_STYLE
    {
        LINE,  ///< a line, whose width is in pixels
        AIR    ///< the air that it moved, as that behind a bullet in slow motion: transparent rings that bend what is behind them
    };

    /**
     * @brief An image of a camera (see get_camera_image()).
     *
     * The layout is that of a ROS sensor_msgs/Image with encoding "rgb8" (and "32FC1" for the depth):
     * rows from top to bottom, pixels from left to right.
     */
    struct CameraImage
    {
        int width = 0;                  ///< in pixels
        int height = 0;                 ///< in pixels
        std::vector<std::uint8_t> rgb;  ///< 3*width*height bytes: R, G, B of each pixel
        std::vector<float> depth;       ///< width*height distances in meters along the optical axis
                                        ///< (empty if the camera was started without depth)
        double time = 0;                ///< simulation time of the state in the image, in seconds
        std::uint64_t count = 0;        ///< images rendered by the camera so far (a new image has a new count)
    };

    /**
     * @brief The points that a camera sees (see get_camera_point_cloud()).
     */
    struct PointCloud
    {
        Eigen::Matrix3Xd points;  ///< a point per column, in meters, in the world
        Eigen::Matrix3Xd colors;  ///< red, green and blue of each point, from 0 to 1
        double time = 0;          ///< simulation time of the image, in seconds
    };

    /**
     * @brief What export_state_recording() writes, by name. If all the lists are empty: all the joints, the sensors and the
     *        signals of plot().
     */
    struct RecordedSignals
    {
        std::vector<std::string> joints;   ///< position, velocity, command and force
        std::vector<std::string> sensors;
        std::vector<std::string> bodies;   ///< pose
        std::vector<std::string> sites;    ///< pose
        std::vector<std::string> plots;    ///< the names given to plot()
        int every = 1;                     ///< steps between rows
    };

    /**
     * @brief The state of the simulation at an instant (see get_state() and set_state()). Its copies are cheap.
     */
    class SimulationState
    {
    public:
        bool empty() const { return !data_; }  ///< true if it is not from get_state()
        double time() const { return time_; }  ///< the simulation time, in seconds

    private:
        friend class Simulator;
        struct Data;
        std::shared_ptr<const Data> data_;
        double time_ = 0;
    };

    /**
     * @brief A contact point between two bodies (see get_contacts()). The vectors are pure quaternions, in the
     *        world.
     */
    struct Contact
    {
        std::string body;            ///< the body, or one attached below it, that is touched
        std::string other_body;      ///< the one that touches it ("world" for the floor)
        DQ_robotics::DQ point;       ///< in meters
        DQ_robotics::DQ normal;      ///< unit vector, from other_body towards body
        DQ_robotics::DQ force;       ///< force of other_body on body, with the friction, in N
        double distance = 0;         ///< between their surfaces, in meters (negative: penetration)
    };

    /**
     * @brief The shortest distance between two bodies (see get_distance()). The points are pure quaternions, in
     *        the world.
     */
    struct Distance
    {
        double distance = 0;               ///< in meters (negative: penetration)
        DQ_robotics::DQ point;             ///< the closest point of the first body
        DQ_robotics::DQ other_point;       ///< the closest point of the other one
        std::string body;                  ///< the first body, or the one attached below it, that has the point
        std::string other_body;            ///< the same for the other one
    };

    /**
     * @brief Create the simulator. load_model() then loads a model, and opens the window (if any).
     * @param display WINDOW (default) or HEADLESS.
     * @param window_title Title of the window. If empty, the name of the model and the version of
     *        this library are used.
     * @param window_width Width of the window in screen coordinates.
     * @param window_height Height of the window in screen coordinates.
     */
    explicit Simulator(const DISPLAY& display = DISPLAY::WINDOW,
                       const std::string& window_title = "",
                       const int& window_width = 1280,
                       const int& window_height = 920);
    Simulator(const Simulator&) = delete;
    Simulator& operator= (const Simulator&) = delete;

    static std::string get_version();  // of this library, defined in CMakeLists.txt

    void load_model(const std::string& xml_model);
    void load_model(const Model& model);
    // Edit the loaded scene (add/remove objects, robots, ...), also while it runs; the state is kept.
    // Each edit stalls the simulation while it is recompiled (longer with meshes): prefer building
    // the scene before the control loop starts.
    void edit_scene(const std::function<void(SceneBuilder&)>& edit);
    // Cut an object in two with a plane, also while the simulation runs. The part where its normal points is a new object, whose name it
    // returns ("" if the plane does not cross the object); the rest keeps the name. reset_simulation() makes the object whole again.
    std::string cut_object(const std::string& objectname, const DQ_robotics::DQ& plane);
    std::string cut_object(const std::string& objectname, const DQ_robotics::DQ& plane, const Eigen::Vector4d& inside_rgba);
    // Undo and redo the changes of the scene made in the GUI, as its Edit menu. False if there is nothing to undo or redo
    bool undo();
    bool redo();
    // Save the scene in a file, with its meshes and textures next to it, to load it later with load_model()
    void save_model(const std::string& file);
    // Only a robot (or an object), without the rest of the scene, to add it to others: with SceneBuilder::add_robot_from_file(), or
    // from the library. body is its root, in the world
    void save_robot(const std::string& body, const std::string& file);


    // Two ways to run the simulation (the window, if any, is drawn by a viewer thread in both):
    //  - Real time: start_simulation() starts a physics thread that keeps the simulation in real
    //    time, like a real robot; the program reads the state and sends commands at its own rate.
    //  - Stepped: trigger_next_simulation_step() advances one timestep (when not running).
    void start_simulation();
    void stop_simulation();
    bool is_simulation_running() const;
    double get_real_time_factor() const;

    void trigger_next_simulation_step();
    double get_simulation_time() const;

    // The rate of the loop of the program, in both ways: wait_for_next_cycle(), at the end of each cycle, waits until the next one.
    // The period is in seconds of the clock, and is the timestep of the model unless it is set
    void set_control_period(const double& period);
    double get_control_period() const;
    void wait_for_next_cycle();
    // All of it in one call: run the simulation in real time, and call a function at a frequency (at least 1 Hz) until the window is closed, or
    // until the function calls stop_simulation()
    void run(const double& frequency_hz, const std::function<void()>& callback);

    // How MuJoCo computes each step. RK4 is the most accurate one for bodies that turn freely, e.g., in space
    void set_integrator(const SceneBuilder::INTEGRATOR& integrator);
    SceneBuilder::INTEGRATOR get_integrator() const;
    // The simulated time of each step, in seconds. It ends the recording of the simulation, if there is one
    void set_timestep(const double& timestep);
    double get_timestep() const;

    // Processes the window events: call it regularly from the main thread (e.g., as the loop condition)
    bool should_close_window() const;
    void set_window_maximized(const bool& flag);  // before load_model(): it opens maximized
    void close_window();  // as its close button: should_close_window() is then true

    //Visualization tools
    // How the window draws the scene, as the buttons of the GUI. It can be set before load_model().
    void set_view_mode(const VIEW_MODE& mode);
    VIEW_MODE get_view_mode() const;
    void set_floor_mode(const FLOOR_MODE& mode);
    FLOOR_MODE get_floor_mode() const;
    // What it draws, as the checkboxes of the Visualization panel of the GUI
    void set_view_option(const VIEW_OPTION& option, const bool& flag);
    bool get_view_option(const VIEW_OPTION& option) const;
    void set_view_frames(const VIEW_FRAMES& frames);
    VIEW_FRAMES get_view_frames() const;
    void set_view_labels(const VIEW_LABELS& labels);
    VIEW_LABELS get_view_labels() const;
    void set_view_group(const VIEW_GROUP& type, const int& group, const bool& flag);
    bool get_view_group(const VIEW_GROUP& type, const int& group) const;
    // Shorthands of the most common ones
    void set_wireframe_view(const bool& flag);
    void set_joint_view(const bool& flag);
    void set_contact_view(const bool &flag);
    void set_center_of_mass_view(const bool& flag);
    void set_center_of_mass_size(const MARKER_SIZE_MODE& mode, const double& value = 1.0);
    MarkerSize get_center_of_mass_size() const;
    void set_ground_projection_size(const MARKER_SIZE_MODE& mode, const double& value = 1.0);
    MarkerSize get_ground_projection_size() const;
    void set_support_polygon_view(const bool& flag);
    void set_site_frame_view(const bool& flag);
    // The point of view: free (it can be moved with the mouse), following a body, or that of a camera of the model
    void set_camera_view(const CameraView& view);
    CameraView get_camera_view() const;
    void fit_view(const std::string& name = "",  // empty: the whole scene
                  const double& transition_time = 0,
                  const SceneBuilder::ELEMENT& type = SceneBuilder::ELEMENT::ANY);
    void set_camera_tracking(const std::string& bodyname);
    std::string get_camera_tracking() const;
    void set_view_camera(const std::string& cameraname);  // empty: free again
    std::string get_view_camera() const;
    void set_orthographic_view(const bool& flag);  // instead of in perspective
    bool is_orthographic_view() const;
    // What it shows of the scene, as the eyes of the Scene panel. They do not change the layers, the collisions nor the images of the cameras
    void set_body_visible(const std::string& bodyname, const bool& flag, const bool& with_children = false);
    bool is_body_visible(const std::string& bodyname) const;
    void show_all_bodies();
    void set_isolated_body(const std::string& bodyname);  // empty: none
    std::string get_isolated_body() const;
    void set_local_view(const std::string& bodyname);  // only a body and what hangs from it, seen from near. Empty: the whole scene again
    std::string get_local_view() const;
    // Shadows and reflections of the window, as the checkboxes of the GUI. Turning them off makes the
    // rendering faster, e.g. without a GPU. They can be set before load_model().
    void set_shadows_enabled(const bool& flag);
    bool is_shadows_enabled() const;
    void set_reflections_enabled(const bool& flag);
    bool is_reflections_enabled() const;

    // GUI of the viewer (WINDOW mode): docked panels around the 3D view (scene tree, properties,
    // joints, sensors, visualization options, profiler) and the simulation controls. Shown by
    // default.
    static bool is_gui_available();
    void set_gui_enabled(const bool& flag);
    bool is_gui_enabled() const;
    // The GUI as an editor of models (as the program mujoco_stage_editor), which can also open other ones
    void set_editor_enabled(const bool& flag);
    bool is_editor_enabled() const;
    // The files opened or saved last, and the favorite folders, of its File menu
    std::vector<std::string> get_recent_files() const;
    void clear_recent_files();
    void set_favorite_folder(const std::string& folder, const bool& flag);
    std::vector<std::string> get_favorite_folders() const;
    // The folders with models (e.g., MuJoCo Menagerie) of its Library panel
    void add_library_folder(const std::string& folder);
    void remove_library_folder(const std::string& folder);
    std::vector<std::string> get_library_folders() const;
    void open_file(const std::string& file);  // in an editor, as File > Open
    void set_file_history(const std::string& file);  // keeps all of them between programs
    // The robots of that panel, e.g., those of the robots library
    void add_library_robot(const std::string& name, const RobotDescription& robot, const std::string& description = "");
    void remove_library_robot(const std::string& name);
    std::vector<std::string> get_library_robots() const;
    // The panels, as its View menu, and what is selected
    void set_panel_visible(const PANEL& panel, const bool& flag);
    bool is_panel_visible(const PANEL& panel) const;
    void reset_panels();  // to their places
    void show_help(const HELP& topic);  // HELP::NONE closes it
    HELP get_help() const;
    void set_large_tools_enabled(const bool& flag);  // the buttons of the bars of the 3D view. By default, small
    bool is_large_tools_enabled() const;
    // What Cappy says (see PANEL::ASSISTANT)
    void show_assistant_message(const std::string& text, const MESSAGE& type = MESSAGE::INFO);  // of the program, from any thread
    void show_assistant_message(const std::string& text, const MESSAGE& type, const CAPPY& cappy);
    void show_assistant_tip();  // another one, as a click on it
    void close_assistant_tip();
    std::string get_assistant_tip() const;  // empty: nothing
    void select(const std::string& name,  // empty: nothing
                const SceneBuilder::ELEMENT& type = SceneBuilder::ELEMENT::ANY);
    std::string get_selected_body() const;

    // The messages of the program, the window and MuJoCo, in the Messages panel of the GUI. From any thread, also before
    // load_model() and in HEADLESS mode
    void log_message(const std::string& text, const MESSAGE& type = MESSAGE::INFO);
    std::vector<LogMessage> get_messages() const;
    void clear_messages();

    // Signals of the program (e.g., the error of the controller) in the Plots panel of the GUI, which can also show the
    // joints and the sensors
    void plot(const std::string& name, const double& value);
    void plot(const std::string& name, const VectorXd& values);
    void plot_joint(const std::string& jointname, const JOINT_SIGNAL& signal = JOINT_SIGNAL::POSITION);
    void plot_sensor(const std::string& sensorname);
    void remove_plot(const std::string& name);  // those of a joint, a sensor or a signal
    void remove_plots();
    void set_plot_time(const int& seconds);     // shown in the plots
    void set_plots_frozen(const bool& flag);
    void save_plots(const std::string& file);   // the times shown, in a .csv file

    // Screenshots (.png) and videos (.mp4 or .gif, with ffmpeg) of the window
    void save_screenshot(const std::string& file, const CAPTURE_AREA& area = CAPTURE_AREA::WINDOW);
    void start_recording(const std::string& file, const double& fps = 30,
                         const CAPTURE_AREA& area = CAPTURE_AREA::WINDOW);
    void stop_recording();
    bool is_recording() const;
    // What renders them, and the images of the cameras: as the window, or with Filament, more realistic
    void set_image_renderer(const RENDERER& renderer);
    RENDERER get_image_renderer() const;
    static bool is_renderer_available(const RENDERER& renderer);


    void reset_simulation();
    void reset_simulation(const std::string& keyframe);
    // Go back to an instant of the simulation, e.g., to repeat an experiment from there. Both work also while it runs
    SimulationState get_state() const;
    void            set_state(const SimulationState& state);

    // Record the simulation in a file (.mjrec), with its model. For a video, see start_recording().
    void start_state_recording(const std::string& file);
    void stop_state_recording();
    bool is_state_recording() const;
    // Replay it as if it was being simulated: start_simulation() and trigger_next_simulation_step() go through the
    // recording, and the getters return what happened. The commands have no effect until end_replay(), which
    // simulates again from the instant shown.
    void load_state_recording(const std::string& file);
    bool is_replaying() const;
    void end_replay();
    void   set_replay_time(const double& seconds);  // from the beginning of the recording
    double get_replay_time() const;
    double get_replay_duration() const;
    void   set_replay_speed(const double& speed);   // of start_simulation(). Negative: backwards
    double get_replay_speed() const;
    // Write the signals of a recording in a .csv file
    static void export_state_recording(const std::string& recording, const std::string& file,
                                       const RecordedSignals& signals);
    static void export_state_recording(const std::string& recording, const std::string& file)
    {
        export_state_recording(recording, file, RecordedSignals());
    }




    std::vector<std::string> get_joint_names(const bool& only_single_dof = false) const;
    JOINT_ACTUATOR get_joint_actuator(const std::string& jointname) const;

    // Joint space methods
    Eigen::VectorXd get_joint_positions(const std::vector<std::string>& jointnames) const;
    void            set_joint_positions(const std::vector<std::string>& jointnames, const Eigen::VectorXd& angles_rad);
    void            set_joint_target_positions(const std::vector<std::string>& jointnames, const Eigen::VectorXd& angles_rad);
    void            set_joint_target_velocities(const std::vector<std::string>& jointnames,const Eigen::VectorXd& velocities_rad_per_sec);
    Eigen::VectorXd get_joint_velocities(const std::vector<std::string>& jointnames) const;
    void            set_joint_target_forces(const std::vector<std::string>& jointnames, const Eigen::VectorXd& forces);
    // Motor actuators only: before each step, force = forces + kp*(positions - q) + kd*(velocities - q_dot)
    void            set_joint_motor_commands(const std::vector<std::string>& jointnames,
                                             const Eigen::VectorXd& positions,
                                             const Eigen::VectorXd& velocities,
                                             const Eigen::VectorXd& forces,
                                             const Eigen::VectorXd& kp,
                                             const Eigen::VectorXd& kd);
    Eigen::VectorXd get_joint_forces(const std::vector<std::string>& jointnames) const;
    // g(q): the forces that hold the current positions against gravity, with zero velocities
    Eigen::VectorXd get_joint_gravity_forces(const std::vector<std::string>& jointnames) const;
    // The dynamics of the joints, M(q)*q_dot_dot + h(q, q_dot) = tau: h = C(q, q_dot)*q_dot + g(q), and M
    Eigen::VectorXd get_joint_bias_forces(const std::vector<std::string>& jointnames) const;
    Eigen::MatrixXd get_mass_matrix(const std::vector<std::string>& jointnames) const;

    // Floating bases (humanoids, quadrupeds, free objects), addressed by the body that owns the free joint
    std::vector<std::string> get_floating_base_names() const;
    DQ_robotics::DQ get_base_pose(const std::string& bodyname) const;
    void            set_base_pose(const std::string& bodyname, const DQ_robotics::DQ& pose);
    // WORLD_FRAME: xi = w + E_*(p_dot + cross(p, w)), all in the world frame (x_dot = 0.5*xi*x)
    // BODY_FRAME:  xi_body = Ad(conj(x), xi), velocities of the body origin in the body frame (x_dot = 0.5*x*xi_body)
    DQ_robotics::DQ get_base_twist(const std::string& bodyname,
                                   const REFERENCE_FRAME& reference_frame = REFERENCE_FRAME::WORLD_FRAME) const;
    void            set_base_twist(const std::string& bodyname,
                                   const DQ_robotics::DQ& twist,
                                   const REFERENCE_FRAME& reference_frame = REFERENCE_FRAME::WORLD_FRAME);

    DQ_robotics::DQ get_body_pose(const std::string& bodyname) const;
    // Moves a KINEMATIC body (a MuJoCo mocap body), also while the simulation runs
    void            set_body_pose(const std::string& bodyname, const DQ_robotics::DQ& pose);
    // Where a body starts, also after a reset and in save_model(), as the gizmo of the GUI before the simulation
    // starts. A FIXED body of the world (e.g., the base of an arm) moves at once
    void            set_initial_pose(const std::string& bodyname, const DQ_robotics::DQ& pose);
    // The wrenches of the bodies are f + E_*tau, expressed in the BODY FRAME (not in the world), with the torque about
    // the origin of the body. With xi_body, that of get_base_twist() in BODY_FRAME, the power is
    // dot(f, xi_body.D()) + dot(tau, xi_body.P())
    // One that acts on a body from now on, turning with it, until it is DQ(0) or the simulation is reset
    void            set_external_wrench(const std::string& bodyname, const DQ_robotics::DQ& wrench);
    DQ_robotics::DQ get_external_wrench(const std::string& bodyname) const;  // that of set_external_wrench(), or DQ(0)
    // The sum of the contacts of a body and everything attached below it with the rest of the scene
    DQ_robotics::DQ get_contact_wrench(const std::string& bodyname) const;

    DQ_robotics::DQ get_site_pose(const std::string& objectname) const;
    void set_site_pose(const std::string& objectname, const DQ_robotics::DQ& pose);

    // The values of the sites, the cameras and the lights, as the Properties panel of the GUI. They change at once,
    // without recompiling the scene, and they are kept by reset_simulation(), edit_scene() and save_model()
    SiteProperties get_site_properties(const std::string& sitename) const;
    void set_site_properties(const std::string& sitename, const SiteProperties& properties);
    CameraProperties get_camera_properties(const std::string& cameraname) const;
    void set_camera_properties(const std::string& cameraname, const CameraProperties& properties);
    LightProperties get_light_properties(const std::string& lightname) const;
    void set_light_properties(const std::string& lightname, const LightProperties& properties);
    double get_light_intensity(const std::string& lightname) const;
    void set_light_intensity(const std::string& lightname, const double& intensity);
    double get_headlight_intensity() const;  // of the light that moves with the camera
    void set_headlight_intensity(const double& intensity);

    // Sensors (MuJoCo <sensor> elements, or added with SceneBuilder::add_imu(), ...), also
    // while the simulation runs. Any sensor by its name, or the common ones by their site:
    std::vector<std::string> get_sensor_names() const;
    Eigen::VectorXd get_sensor_data(const std::string& sensorname) const;
    DQ_robotics::DQ get_imu_orientation(const std::string& sitename) const;          // unit quaternion
    DQ_robotics::DQ get_imu_angular_velocity(const std::string& sitename) const;     // in the IMU frame
    DQ_robotics::DQ get_imu_linear_acceleration(const std::string& sitename) const;  // in the IMU frame
    DQ_robotics::DQ get_wrench(const std::string& sitename) const;                   // f + E_*tau
    double          get_touch(const std::string& sitename) const;                    // normal force
    double          get_range(const std::string& sitename) const;                    // distance, -1: none

    // Cameras (MuJoCo <camera> elements, or added with SceneBuilder::add_camera()): rendered
    // offscreen by a camera thread, each at its own rate, in WINDOW and HEADLESS mode. Start and stop
    // them from the main thread; read their images from any thread.
    std::vector<std::string> get_camera_names() const;
    void start_camera(const std::string& cameraname,
                      const double& rate_hz = 30.0,
                      const bool& with_depth = false,
                      const CAMERA_QUALITY& quality = CAMERA_QUALITY::FULL);
    void stop_camera(const std::string& cameraname);
    CameraImage get_camera_image(const std::string& cameraname) const;
    // The points in the world that a camera started with depth sees, one of every stride rows and columns
    PointCloud      get_camera_point_cloud(const std::string& cameraname, const int& stride = 1) const;
    // Shows the images of a camera in a floating window of the GUI (it does not need start_camera())
    void set_camera_window(const std::string& cameraname, const bool& flag, const bool& show_depth = false, const bool& show_controls = true);
    void set_camera_window_resolution(const std::string& cameraname, const int& width, const int& height);  // 0 and 0: that of the camera
    // Divides the 3D view of the GUI, to show also what some cameras see (without names: those of the model, in order)
    void set_view_layout(const LAYOUT& layout, const std::vector<std::string>& cameranames = {});
    LAYOUT get_view_layout() const;
    std::vector<std::string> get_view_layout_cameras() const;
    // The renderer of one camera, which is that of set_image_renderer() by default
    void set_camera_renderer(const std::string& cameraname, const RENDERER& renderer);
    RENDERER get_camera_renderer(const std::string& cameraname) const;

    // Reference frames: created at runtime and only drawn in the viewer (no XML, no physics)
    void add_reference_frame(const std::string& name,
                             const double& axis_length = 0.1,
                             const double& axis_width = 0.005,
                             const double& opacity = 1.0,
                             const bool& show_label = true);
    void set_reference_frame_pose(const std::string& name, const DQ_robotics::DQ& pose);
    DQ_robotics::DQ get_reference_frame_pose(const std::string& name) const;
    void remove_reference_frame(const std::string& name);

    // Trajectories: lines that are only drawn in the viewer (no XML, no physics), through fixed points
    // (pure quaternions, in the world), or a trail left by a body, a site or a reference frame as it
    // moves. A trail keeps the last max_points points, at least min_distance (m) apart.
    // The line width is in pixels.
    void add_trajectory(const std::string& name,
                        const std::vector<DQ_robotics::DQ>& points,
                        const Eigen::Vector4d& rgba = Eigen::Vector4d(1.0, 0.5, 0.0, 1.0),
                        const double& line_width = 3.0);
    void add_trail_trajectory(const std::string& name,
                              const std::string& source_name,
                              const TRAIL_SOURCE& source,
                              const int& max_points = 500,
                              const double& min_distance = 0.002,
                              const Eigen::Vector4d& rgba = Eigen::Vector4d(1.0, 0.5, 0.0, 1.0),
                              const double& line_width = 3.0);
    // These work with both, trajectories and trails:
    std::vector<DQ_robotics::DQ> get_trajectory(const std::string& name) const;
    void clear_trajectory(const std::string& name);  // removes its points: a trail starts again
    void remove_trajectory(const std::string& name);
    std::vector<std::string> get_trajectory_names() const;
    void set_trajectory_style(const std::string& name, const Eigen::Vector4d& rgba, const double& line_width = 3.0);
    void set_trajectory_visible(const std::string& name, const bool& flag);
    bool is_trajectory_visible(const std::string& name) const;
    void set_trajectories_visible(const bool& flag);  // all of them
    // Only trails: how many points they keep, and their distance. And to start all of them again
    void set_trail_length(const std::string& name, const int& max_points, const double& min_distance = 0.002);
    void clear_trails();
    // And how they are drawn. With AIR: about the radius of what moves (m), and the seconds of simulation until the air is still again
    void set_trail_style(const std::string& name, const TRAIL_STYLE& style, const double& radius = 0.03, const double& duration = 0.5);

    // Smoke, flames, sparks and confetti: only drawn, in the viewer and in the images of the cameras. They push nothing, and no
    // sensor detects them. They move with the time of the simulation.
    // The intensity goes from 0 (nothing) to 1 (the most).
    // Smoke comes out of a body, a site or a reference frame until it is disabled. The size (up to 1 m) is that of
    // the smoke where it comes out, and the duration (up to 10 s), how long it takes to vanish
    void add_smoke(const std::string& name,
                   const std::string& source_name,
                   const TRAIL_SOURCE& source,
                   const double& intensity = 0.4,
                   const double& size = 0.04,
                   const double& duration = 2.5,
                   const Eigen::Vector3d& rgb = Eigen::Vector3d(0.75, 0.75, 0.78));
    void set_smoke_intensity(const std::string& name, const double& intensity);
    double get_smoke_intensity(const std::string& name) const;
    void set_smoke_enabled(const std::string& name, const bool& flag);
    bool is_smoke_enabled(const std::string& name) const;
    void remove_smoke(const std::string& name);
    std::vector<std::string> get_smoke_names() const;
    // A flame rises from a body, a site or a reference frame until it is disabled. The size (up to 1 m) is its width, and
    // the intensity, how high it is: up to four times as much
    void add_flame(const std::string& name,
                   const std::string& source_name,
                   const TRAIL_SOURCE& source,
                   const double& intensity = 0.6,
                   const double& size = 0.1,
                   const Eigen::Vector3d& rgb = Eigen::Vector3d(1.0, 0.45, 0.1));
    void set_flame_intensity(const std::string& name, const double& intensity);
    double get_flame_intensity(const std::string& name) const;
    void set_flame_enabled(const std::string& name, const bool& flag);
    bool is_flame_enabled(const std::string& name) const;
    void remove_flame(const std::string& name);
    std::vector<std::string> get_flame_names() const;
    // Sparks that jump from a point around a direction (pure quaternions, in the world), up to a speed
    // (at most 20 m/s).
    // They fall, bounce on the objects and go out in less than a second
    void emit_sparks(const DQ_robotics::DQ& position,
                     const DQ_robotics::DQ& direction,
                     const double& intensity = 0.4,
                     const double& speed = 2.5);
    // Confetti, thrown from a point as the sparks. Its pieces fall slowly, lie on what they find, and vanish after some seconds
    void emit_confetti(const DQ_robotics::DQ& position,
                       const DQ_robotics::DQ& direction,
                       const double& intensity = 0.5,
                       const double& speed = 5,
                       const double& size = 0.02);
    // Lasers: a ray along the z axis of a body, a site or a reference frame, up to the first object. Only drawn, as the
    // smoke, which shines where they cross it
    void add_laser(const std::string& name,
                   const std::string& source_name,
                   const TRAIL_SOURCE& source,
                   const double& intensity = 0.5,
                   const Eigen::Vector3d& rgb = Eigen::Vector3d(1.0, 0.05, 0.05),
                   const double& width = 0.003,
                   const double& range = 100.0);
    void set_laser_intensity(const std::string& name, const double& intensity);
    double get_laser_intensity(const std::string& name) const;
    void set_laser_enabled(const std::string& name, const bool& flag);
    bool is_laser_enabled(const std::string& name) const;
    void remove_laser(const std::string& name);
    std::vector<std::string> get_laser_names() const;
    // Where it ends now, in the world (a pure quaternion), and the distance to what it hits (-1: nothing)
    DQ_robotics::DQ get_laser_point(const std::string& name) const;
    double get_laser_distance(const std::string& name) const;
    // Pens: they draw on the surface that they touch along the z axis of a body, a site or a reference frame, as a marker or, with a long
    // range, the cut of a laser. What they draw stays on that body, and moves with it. Only drawn: they push nothing
    void add_pen(const std::string& name,
                 const std::string& source_name,
                 const TRAIL_SOURCE& source,
                 const Eigen::Vector4d& rgba = Eigen::Vector4d(0.03, 0.03, 0.03, 1),
                 const double& width = 0.004,
                 const double& range = 0.01);
    void set_pen_enabled(const std::string& name, const bool& flag);  // whether it draws
    bool is_pen_enabled(const std::string& name) const;
    void set_pen_color(const std::string& name, const Eigen::Vector4d& rgba);  // of what it draws next
    bool is_pen_drawing(const std::string& name) const;  // it touches something now
    std::vector<std::vector<DQ_robotics::DQ>> get_pen_strokes(const std::string& name) const;  // their points, in the world
    void clear_pen(const std::string& name);  // removes what it drew
    void remove_pen(const std::string& name);
    std::vector<std::string> get_pen_names() const;
    // Arrows: a vector that starts at a body, a site or a reference frame, e.g., a force. Only drawn. The vector is a
    // pure quaternion, in the world, and the scale, the meters per unit of the vector
    void add_arrow(const std::string& name,
                   const std::string& source_name,
                   const TRAIL_SOURCE& source,
                   const DQ_robotics::DQ& vector = DQ_robotics::DQ(0),
                   const double& scale = 1.0,
                   const Eigen::Vector4d& rgba = Eigen::Vector4d(1.0, 0.55, 0.1, 1.0),
                   const double& width = 0.01);
    void set_arrow(const std::string& name, const DQ_robotics::DQ& vector);
    DQ_robotics::DQ get_arrow(const std::string& name) const;
    void set_arrow_visible(const std::string& name, const bool& flag);
    bool is_arrow_visible(const std::string& name) const;
    void remove_arrow(const std::string& name);
    std::vector<std::string> get_arrow_names() const;
    // Texts that follow a body, a site or a reference frame, and face the camera, e.g., a name or a value. Only drawn.
    // The offset is a pure quaternion, in the world, and the size, the height of the capital letters
    void add_text(const std::string& name,
                  const std::string& source_name,
                  const TRAIL_SOURCE& source,
                  const std::string& text,
                  const DQ_robotics::DQ& offset = 0.1*DQ_robotics::k_,
                  const double& size = 0.04,
                  const Eigen::Vector4d& rgba = Eigen::Vector4d(1.0, 1.0, 1.0, 1.0));
    void set_text(const std::string& name, const std::string& text);
    std::string get_text(const std::string& name) const;
    void set_text_visible(const std::string& name, const bool& flag);
    bool is_text_visible(const std::string& name) const;
    void remove_text(const std::string& name);
    std::vector<std::string> get_text_names() const;
    // Measurements: a line between two bodies with the distance between them, which follows them. Only drawn, over everything
    void add_measurement(const std::string& name,
                         const std::string& bodyname,
                         const std::string& other_bodyname,
                         const MEASUREMENT& type = MEASUREMENT::SURFACES,
                         const Eigen::Vector4d& rgba = Eigen::Vector4d(0.35, 0.85, 1.0, 1.0));
    void add_measurement(const std::string& name,
                         const std::string& bodyname,
                         const std::string& other_bodyname,
                         const MEASUREMENT& type,
                         const BODY_SCOPE& from,
                         const BODY_SCOPE& to,
                         const Eigen::Vector4d& rgba = Eigen::Vector4d(0.35, 0.85, 1.0, 1.0));
    void set_measurement_scopes(const std::string& name, const BODY_SCOPE& from, const BODY_SCOPE& to);
    MeasurementScopes get_measurement_scopes(const std::string& name) const;
    void set_measurement_type(const std::string& name, const MEASUREMENT& type);
    MEASUREMENT get_measurement_type(const std::string& name) const;
    // What it measures now, also if it is hidden
    Distance get_measurement(const std::string& name) const;
    void set_measurement_color(const std::string& name, const Eigen::Vector4d& rgba);
    Eigen::Vector4d get_measurement_color(const std::string& name) const;
    void set_measurement_visible(const std::string& name, const bool& flag);
    bool is_measurement_visible(const std::string& name) const;
    void remove_measurement(const std::string& name);
    std::vector<std::string> get_measurement_names() const;
    // Texts on the screen, over the 3D view, e.g., a title. The position is that of the middle of the text, from the top left corner of the view
    // (0, 0) to the bottom right one (1, 1). The size of the font is in pixels of a view with a height of 1080: it follows that of the view
    void add_screen_text(const std::string& name,
                         const std::string& text,
                         const Eigen::Vector2d& position,
                         const double& font_size = 32,
                         const Eigen::Vector4d& rgba = Eigen::Vector4d(1.0, 1.0, 1.0, 1.0));
    void set_screen_text(const std::string& name, const std::string& text);
    std::string get_screen_text(const std::string& name) const;
    void set_screen_text_position(const std::string& name, const Eigen::Vector2d& position);
    Eigen::Vector2d get_screen_text_position(const std::string& name) const;
    void set_screen_text_color(const std::string& name, const Eigen::Vector4d& rgba);
    Eigen::Vector4d get_screen_text_color(const std::string& name) const;
    void set_screen_text_font_size(const std::string& name, const double& font_size);
    double get_screen_text_font_size(const std::string& name) const;
    void set_screen_text_font(const std::string& name, const FONT& font);
    void set_screen_text_font(const std::string& name, const std::string& file);  // a TrueType or OpenType file. "": the default, SANS
    FONT get_screen_text_font_type(const std::string& name) const;
    std::string get_screen_text_font(const std::string& name) const;  // its file, or "" if it is one of the library
    void set_screen_text_visible(const std::string& name, const bool& flag);
    bool is_screen_text_visible(const std::string& name) const;
    void remove_screen_text(const std::string& name);
    std::vector<std::string> get_screen_text_names() const;
    // Callouts: a text on the screen, with a line to a body, a site or a reference frame, which has the corners of a frame around it and is
    // followed, e.g., to explain a demo
    void add_callout(const std::string& name,
                     const std::string& source_name,
                     const TRAIL_SOURCE& source,
                     const std::string& text,
                     const Eigen::Vector2d& position,
                     const double& font_size = 32,
                     const Eigen::Vector4d& rgba = Eigen::Vector4d(1.0, 1.0, 1.0, 1.0));
    void set_callout_text(const std::string& name, const std::string& text);
    std::string get_callout_text(const std::string& name) const;
    void set_callout_position(const std::string& name, const Eigen::Vector2d& position);
    Eigen::Vector2d get_callout_position(const std::string& name) const;
    void set_callout_color(const std::string& name, const Eigen::Vector4d& rgba);  // see CALLOUT_STYLE
    Eigen::Vector4d get_callout_color(const std::string& name) const;
    void set_callout_line_color(const std::string& name, const Eigen::Vector4d& rgba);  // and of its frame or its ring
    Eigen::Vector4d get_callout_line_color(const std::string& name) const;
    void set_callout_text_color(const std::string& name, const Eigen::Vector4d& rgba);
    Eigen::Vector4d get_callout_text_color(const std::string& name) const;
    void reset_callout_colors(const std::string& name);  // the line and the text have those of the style again
    void set_callout_font_size(const std::string& name, const double& font_size);
    double get_callout_font_size(const std::string& name) const;
    void set_callout_font(const std::string& name, const FONT& font);
    void set_callout_font(const std::string& name, const std::string& file);  // as set_screen_text_font()
    FONT get_callout_font_type(const std::string& name) const;
    std::string get_callout_font(const std::string& name) const;
    void set_callout_style(const std::string& name, const CALLOUT_STYLE& style);
    CALLOUT_STYLE get_callout_style(const std::string& name) const;
    void set_callout_with_children(const std::string& name, const bool& flag);  // whether its frame also has what hangs from the body, e.g., a robot
    bool is_callout_with_children(const std::string& name) const;
    void set_callout_visible(const std::string& name, const bool& flag);
    bool is_callout_visible(const std::string& name) const;
    void remove_callout(const std::string& name);
    std::vector<std::string> get_callout_names() const;
    // Zones: transparent shapes that move and turn with a body, a site or a reference frame, e.g., a workspace or a safe
    // distance. Only drawn. The size depends on the shape (see ZONE), and the pose is in the frame of the source
    void add_zone(const std::string& name,
                  const std::string& source_name,
                  const TRAIL_SOURCE& source,
                  const ZONE& shape,
                  const Eigen::Vector3d& size,
                  const Eigen::Vector4d& rgba = Eigen::Vector4d(1.0, 0.25, 0.15, 0.2),
                  const DQ_robotics::DQ& pose = DQ_robotics::DQ(1));
    void set_zone_size(const std::string& name, const Eigen::Vector3d& size);
    Eigen::Vector3d get_zone_size(const std::string& name) const;
    void set_zone_color(const std::string& name, const Eigen::Vector4d& rgba);
    Eigen::Vector4d get_zone_color(const std::string& name) const;
    void set_zone_visible(const std::string& name, const bool& flag);
    bool is_zone_visible(const std::string& name) const;
    // Whether the panels list it (the default). It is drawn anyway
    void set_zone_listed(const std::string& name, const bool& flag);
    bool is_zone_listed(const std::string& name) const;
    void remove_zone(const std::string& name);
    std::vector<std::string> get_zone_names() const;
    // Ghosts: a transparent copy of a body and of everything attached below it (the base: all the robot), with other joint
    // positions, e.g., the desired ones. Only drawn. It is where the robot is until its joints or its base are set
    void add_ghost(const std::string& name, const std::string& bodyname,
                   const Eigen::Vector4d& rgba = Eigen::Vector4d(0.2, 0.75, 1.0, 0.5));
    void set_ghost_joint_positions(const std::string& name, const std::vector<std::string>& jointnames,
                                   const Eigen::VectorXd& positions);
    Eigen::VectorXd get_ghost_joint_positions(const std::string& name, const std::vector<std::string>& jointnames) const;
    void set_ghost_base_pose(const std::string& name, const DQ_robotics::DQ& pose);
    DQ_robotics::DQ get_ghost_body_pose(const std::string& name, const std::string& bodyname) const;
    void set_ghost_color(const std::string& name, const Eigen::Vector4d& rgba);
    Eigen::Vector4d get_ghost_color(const std::string& name) const;
    void set_ghost_visible(const std::string& name, const bool& flag);
    bool is_ghost_visible(const std::string& name) const;
    void remove_ghost(const std::string& name);
    std::vector<std::string> get_ghost_names() const;
    // Point clouds, e.g., what a depth camera sees: get_camera_point_cloud(). Only drawn. The points (one per column) are in the frame
    // of a body, a site or a reference frame, with a pose: in the world, that of the body "world". They have a color, or one each
    void add_point_cloud(const std::string& name,
                         const std::string& source_name,
                         const TRAIL_SOURCE& source,
                         const Eigen::Matrix3Xd& points = Eigen::Matrix3Xd(3, 0),
                         const double& point_size = 0.01,
                         const Eigen::Vector4d& rgba = Eigen::Vector4d(1.0, 0.8, 0.1, 1.0),
                         const DQ_robotics::DQ& pose = DQ_robotics::DQ(1));
    void set_point_cloud(const std::string& name, const Eigen::Matrix3Xd& points,
                         const Eigen::Matrix3Xd& colors = Eigen::Matrix3Xd(3, 0));
    Eigen::Matrix3Xd get_point_cloud(const std::string& name) const;
    void set_point_cloud_visible(const std::string& name, const bool& flag);
    bool is_point_cloud_visible(const std::string& name) const;
    void remove_point_cloud(const std::string& name);
    std::vector<std::string> get_point_cloud_names() const;
    // Layers: to show or hide many elements at once, e.g., all the zones that show the constraints, or all the obstacles. Each
    // element is in one layer: "default", until set_layer() moves it to another one, which is created if it does not exist. They only
    // change the view: a hidden body still collides. save_model() writes those of the bodies
    void set_layer(const LAYER_ELEMENT& type, const std::string& name, const std::string& layer);
    std::string get_layer(const LAYER_ELEMENT& type, const std::string& name) const;
    void add_layer(const std::string& layer);  // an empty one: it is not necessary before set_layer()
    void set_layer_visible(const std::string& layer, const bool& flag);
    bool is_layer_visible(const std::string& layer) const;
    void remove_layer(const std::string& layer);  // what it has goes to "default"
    std::vector<std::string> get_layer_names() const;
    // Whether the images of the cameras have the arrows, the texts, the measurements, the zones, the ghosts and the point clouds (the default). The
    // depth never does
    void set_annotations_in_cameras(const bool& flag);
    bool are_annotations_in_cameras() const;
    // Whether the images of the cameras have the smoke, the flames, the sparks, the confetti, the lasers and the ink of the pens (the default). The depth never does
    void set_particles_in_cameras(const bool& flag);
    bool are_particles_in_cameras() const;

    // Center of mass of a body and everything attached below it (e.g., the floating base: the whole
    // robot), in the world (a pure quaternion), also while the simulation runs
    DQ_robotics::DQ get_center_of_mass(const std::string& bodyname) const;
    // Draws it in the viewer: a sphere with a chess pattern, also seen through the robot, and its
    // projection onto the ground: a line and a disc (projection_radius: 0 for 0.6*radius)
    void add_center_of_mass(const std::string& bodyname,
                            const double& radius = 0.05,
                            const double& opacity = 0.6,
                            const bool& project_on_ground = true,
                            const double& projection_radius = 0.0);
    void remove_center_of_mass(const std::string& bodyname);

    // Contacts of a body and everything attached below it (e.g., the base: the whole robot), in the last step:
    // what touches it, where, and with which force
    std::vector<Contact> get_contacts(const std::string& bodyname) const;

    // Shortest distance between two bodies, each one with everything attached below it (e.g., the base: the
    // whole robot), and their closest points. If one is below the other (e.g., "world"), the upper one alone
    Distance get_distance(const std::string& bodyname, const std::string& other_bodyname) const;
    // Choose independently whether each body includes its descendants.
    Distance get_distance(const std::string& bodyname, const std::string& other_bodyname,
                          const BODY_SCOPE& from, const BODY_SCOPE& to) const;

    // Support polygon of a robot, given its floating base: the convex hull, seen from above, of its contacts
    // with the environment (pure quaternions in the world, counterclockwise; empty in the air)
    std::vector<DQ_robotics::DQ> get_support_polygon(const std::string& bodyname) const;
    // Horizontal distance from the center of mass to the border of the polygon, negative outside
    double get_stability_margin(const std::string& bodyname) const;
    // Draws the polygon in the viewer: green if the center of mass is above it, and red otherwise
    void add_support_polygon(const std::string& bodyname, const double& opacity = 0.35);
    void remove_support_polygon(const std::string& bodyname);

    // Harnesses: hold a body (from a point in its frame, by default its origin) towards an anchor
    // point in the world, as the one a robot hangs from, with
    // force = stiffness*(distance - length) - damping*(velocity towards the anchor)
    // The swing decays as exp(-swing_damping*t/2) (1/s)
    void add_harness(const std::string& bodyname,
                     const DQ_robotics::DQ& anchor,
                     const double& length = 0.0,
                     const double& stiffness = 200.0,
                     const double& damping = 100.0,
                     const HARNESS_TYPE& type = HARNESS_TYPE::ROPE,
                     const DQ_robotics::DQ& attachment = DQ_robotics::DQ(0),
                     const double& swing_damping = 0.5);
    void set_harness_length(const std::string& bodyname, const double& length);
    void set_harness_enabled(const std::string& bodyname, const bool& flag);
    void remove_harness(const std::string& bodyname);
    std::vector<std::string> get_harness_names() const;  // the bodies that have one
    Harness get_harness(const std::string& bodyname) const;
    void set_harness(const std::string& bodyname, const Harness& harness);  // all its values

    // Welds (added with SceneBuilder::add_weld(), or MuJoCo <weld> elements), also while the
    // simulation runs: while a weld is enabled, its bodies keep the relative pose they had when it was
    // enabled, e.g., to grasp and release an object. A reset puts them as they start
    std::vector<std::string> get_weld_names() const;
    void set_weld_enabled(const std::string& weldname, const bool& flag);
    bool is_weld_enabled(const std::string& weldname) const;

    // Plugins (see Plugin.h): objects that add something to this simulator, e.g., a connection to a robot driver
    void add_plugin(const std::string& name, const std::shared_ptr<Plugin>& plugin);
    void load_plugin(const std::string& name, const std::string& file);  // from its library. It runs its code
    void remove_plugin(const std::string& name);
    // The plugins of MuJoCo are others: actuators, sensors, shapes and forces that the models use
    std::vector<std::string> load_mujoco_plugins(const std::string& path);
    std::vector<std::string> get_plugin_names() const;
    // Their settings (see Plugin::add_setting()), which are saved with the scene
    void set_plugin_setting(const std::string& plugin, const std::string& setting, const PluginValue& value);
    PluginValue get_plugin_setting(const std::string& plugin, const std::string& setting) const;
    std::vector<PluginSetting> get_plugin_settings(const std::string& plugin) const;
    // The buttons, the values and the drawings that they have in the Plugins panel (see Plugin::add_button())
    void press_plugin_button(const std::string& plugin, const std::string& button);
    std::vector<PluginItem> get_plugin_items(const std::string& plugin) const;
    std::vector<std::string> get_recent_plugins() const;  // the files loaded last
    void clear_recent_plugins();


    virtual ~Simulator();
private:
    class Impl;
    std::unique_ptr<Impl> impl_;
    const std::string error_msg_layout_ = "Bad call in Simulator::";
    void _check_model() const;


};

}
