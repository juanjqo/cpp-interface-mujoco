/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/


#pragma once
#include <dqrobotics/DQ.h>
#include <dqrobotics_extensions/interfaces/mujoco/DQ_MujocoModel.h>
#include <dqrobotics_extensions/interfaces/mujoco/DQ_MujocoSceneBuilder.h>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace DQ_robotics_extensions
{

/**
 * @brief Loads a MuJoCo model, simulates it (in real time or step by step) and draws it in a window,
 *        with the poses, twists and wrenches given as DQ Robotics types.
 *
 * Example:
 * @code
 * const DQ_MujocoRobotDescription robot = GenericManipulatorRobot::description();
 * DQ_MujocoInterface mi;
 * mi.load_model(robot.model);  // or, for your own model file: mi.load_model("my_robot.xml")
 * mi.reset_simulation(robot.home_keyframe);
 * mi.start_simulation();       // the physics runs in real time in its own thread
 * while (!mi.should_close_window())
 * {
 *     DQ x = mi.get_site_pose(robot.end_effector_sites.at(0));
 *     mi.set_joint_target_positions(robot.joint_names, controller(x));
 *     clock.update_and_sleep();  // the control rate, e.g., with a sas Clock
 * }
 * mi.stop_simulation();
 * @endcode
 */
class DQ_MujocoInterface
{
public:
    /**
     * @brief How the simulation is visualized.
     *
     * - WINDOW: load_model() opens a window, which a viewer thread draws at 60 Hz.
     * - HEADLESS: no window is opened. Use it to run simulations without a display (e.g.,
     *   automated tests, CI, or batch experiments).
     */
    enum class RENDERING
    {
        WINDOW,
        HEADLESS
    };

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
     * @brief How the window draws the scene (see set_view_mode()).
     *
     * - WIREFRAME: the edges of the geometries.
     * - NORMAL: as the model defines it.
     * - DYNAMIC: each body with the color of how it moves: by the physics (green), by the program
     *   (kinematic, purple), or not at all (fixed, gray and translucent; the ground, darker).
     * - COLLISION: only the geometries that can collide, also if the model hides them. The meshes are
     *   drawn as MuJoCo uses them: their convex hulls.
     */
    enum class VIEW_MODE
    {
        WIREFRAME,
        NORMAL,
        DYNAMIC,
        COLLISION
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
     * @brief Create the interface. load_model() then loads a model, and opens the window (if any).
     * @param rendering WINDOW (default) or HEADLESS.
     * @param window_title Title of the window. If empty, the name of the model and the version of
     *        this library are used.
     * @param window_width Width of the window in screen coordinates.
     * @param window_height Height of the window in screen coordinates.
     */
    explicit DQ_MujocoInterface(const RENDERING& rendering = RENDERING::WINDOW,
                                const std::string& window_title = "",
                                const int& window_width = 1280,
                                const int& window_height = 920);
    DQ_MujocoInterface(const DQ_MujocoInterface&) = delete;
    DQ_MujocoInterface& operator= (const DQ_MujocoInterface&) = delete;

    static std::string get_version();  // of this library, defined in CMakeLists.txt

    void load_model(const std::string& xml_model);
    void load_model(const DQ_MujocoModel& model);
    // Edit the loaded scene (add/remove objects, robots, ...), also while it runs; the state is kept.
    // Each edit stalls the simulation while it is recompiled (longer with meshes): prefer building
    // the scene before the control loop starts.
    void edit_scene(const std::function<void(DQ_MujocoSceneBuilder&)>& edit);
    // Save the scene in a file, with its meshes and textures next to it, to load it later with load_model()
    void save_model(const std::string& file);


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

    // Processes the window events: call it regularly from the main thread (e.g., as the loop condition)
    bool should_close_window() const;

    //Visualization tools
    // How the window draws the scene, as the buttons of the GUI. It can be set before load_model().
    void set_view_mode(const VIEW_MODE& mode);
    VIEW_MODE get_view_mode() const;
    void set_wireframe_view(const bool& flag);
    void set_joint_view(const bool& flag);
    void set_contact_view(const bool &flag);
    void set_center_of_mass_view(const bool& flag);
    void set_support_polygon_view(const bool& flag);
    void set_site_frame_view(const bool& flag);
    void set_camera_tracking(const std::string& bodyname);
    // Shadows and reflections of the window, as the checkboxes of the GUI. Turning them off makes the
    // rendering faster, e.g. without a GPU. They can be set before load_model().
    void set_shadows_enabled(const bool& flag);
    bool is_shadows_enabled() const;
    void set_reflections_enabled(const bool& flag);
    bool is_reflections_enabled() const;

    // GUI of the viewer (WINDOW mode): docked panels around the 3D view (scene tree, properties,
    // joints, sensors, visualization options, profiler) and the simulation controls. Shown by
    // default, if the library has it.
    static bool is_gui_available();
    void set_gui_enabled(const bool& flag);
    bool is_gui_enabled() const;
    // The GUI as an editor of models (as the program mujoco_editor), which can also open other ones
    void set_editor_enabled(const bool& flag);
    bool is_editor_enabled() const;

    // Signals of the program (e.g., the error of the controller) in the Plots panel of the GUI, which can also show the
    // joints and the sensors
    void plot(const std::string& name, const double& value);
    void plot(const std::string& name, const VectorXd& values);

    // Screenshots (.png) and videos (.mp4 or .gif, with ffmpeg) of the window
    void save_screenshot(const std::string& file, const CAPTURE_AREA& area = CAPTURE_AREA::WINDOW);
    void start_recording(const std::string& file, const double& fps = 30,
                         const CAPTURE_AREA& area = CAPTURE_AREA::WINDOW);
    void stop_recording();
    bool is_recording() const;


    void reset_simulation();
    void reset_simulation(const std::string& keyframe);




    std::vector<std::string> get_joint_names(const bool& only_single_dof = false) const;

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

    DQ_robotics::DQ get_site_pose(const std::string& objectname) const;
    void set_site_pose(const std::string& objectname, const DQ_robotics::DQ& pose);

    // Sensors (MuJoCo <sensor> elements, or added with DQ_MujocoSceneBuilder::add_imu(), ...), also
    // while the simulation runs. Any sensor by its name, or the common ones by their site:
    std::vector<std::string> get_sensor_names() const;
    Eigen::VectorXd get_sensor_data(const std::string& sensorname) const;
    DQ_robotics::DQ get_imu_orientation(const std::string& sitename) const;          // unit quaternion
    DQ_robotics::DQ get_imu_angular_velocity(const std::string& sitename) const;     // in the IMU frame
    DQ_robotics::DQ get_imu_linear_acceleration(const std::string& sitename) const;  // in the IMU frame
    DQ_robotics::DQ get_wrench(const std::string& sitename) const;                   // f + E_*tau
    double          get_touch(const std::string& sitename) const;                    // normal force
    double          get_range(const std::string& sitename) const;                    // distance, -1: none

    // Cameras (MuJoCo <camera> elements, or added with DQ_MujocoSceneBuilder::add_camera()): rendered
    // offscreen by a camera thread, each at its own rate, in WINDOW and HEADLESS mode. Start and stop
    // them from the main thread; read their images from any thread.
    std::vector<std::string> get_camera_names() const;
    void start_camera(const std::string& cameraname,
                      const double& rate_hz = 30.0,
                      const bool& with_depth = false,
                      const CAMERA_QUALITY& quality = CAMERA_QUALITY::FULL);
    void stop_camera(const std::string& cameraname);
    CameraImage get_camera_image(const std::string& cameraname) const;
    // Shows the images of a camera in a floating window of the GUI (it does not need start_camera())
    void set_camera_window(const std::string& cameraname, const bool& flag);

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

    // Welds (added with DQ_MujocoSceneBuilder::add_weld(), or MuJoCo <weld> elements), also while the
    // simulation runs: while a weld is enabled, its bodies keep the relative pose they had when it was
    // enabled, e.g., to grasp and release an object. A reset puts them as they start
    std::vector<std::string> get_weld_names() const;
    void set_weld_enabled(const std::string& weldname, const bool& flag);
    bool is_weld_enabled(const std::string& weldname) const;


    virtual ~DQ_MujocoInterface();
private:
    class Impl;
    std::unique_ptr<Impl> impl_;
    const std::string error_msg_layout_ = "Bad call in DQ_MujocoInterface::";
    void _check_model() const;


};

}
