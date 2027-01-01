/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/


#pragma once
#include <dqrobotics/DQ.h>
#include <mujoco_stage/Model.h>
#include <mujoco_stage/RobotDescription.h>
#include <initializer_list>
#include <memory>
#include <optional>
#include <string>

namespace mujoco_stage
{

/**
 * @brief Builds a MuJoCo scene in code: a floor, lights, primitive objects, sites and robots (of the
 *        robots library, or from MJCF files), posed with unit dual quaternions.
 *
 * build() returns a Model, which Simulator::load_model() loads. The same class
 * edits a loaded scene while it runs, with Simulator::edit_scene().
 *
 * Example:
 * @code
 * SceneBuilder scene("pick and place");
 * scene.add_floor();
 * scene.add_box("table", x_table, {0.4, 0.3, 0.02});
 * scene.add_sphere("ball", x_ball, 0.03, SceneBuilder::BODY::FREE, {1, 0, 0, 1}, 0.1);
 * const auto arm = scene.add_robot(GenericManipulatorRobot::description(), "arm_", x_arm);
 *
 * Simulator sim;
 * sim.load_model(scene.build());
 * sim.reset_simulation("home");   // every robot at its home configuration, where it was placed
 * @endcode
 *
 * The scene has a "home" keyframe: each robot added with add_robot() at its own home keyframe
 * (moved to where the robot was placed), and everything else at its initial pose.
 */
class SceneBuilder
{
public:
    /**
     * @brief How an object moves.
     *
     * - FIXED: welded to the world, where it never moves, or to the body that carries it.
     * - KINEMATIC: moved by the program, not by the physics: Simulator::set_body_pose()
     *   sets its pose (also while the simulation runs). Gravity and contacts do not move
     *   it, but it collides with and pushes FREE objects and robots (a MuJoCo mocap body).
     *   E.g., a moving obstacle, a platform or a target that collides.
     * - FREE: has a free joint, so it falls, collides and can be pushed. It is a floating base:
     *   use get_base_pose(), set_base_twist(), etc. with its name.
     */
    enum class BODY
    {
        FIXED,
        KINEMATIC,
        FREE
    };

    /**
     * @brief The numerical integrator (MuJoCo's `<option integrator>`). IMPLICITFAST, the default of
     *        the builder, is stable with stiff actuators and damping.
     */
    enum class INTEGRATOR
    {
        EULER,
        RK4,
        IMPLICIT,
        IMPLICITFAST
    };

    /**
     * @brief The shape of a site (add_site()). The size of each one, in meters, is
     *
     * - SPHERE: {radius, -, -} (the values "-" are not used).
     * - CAPSULE and CYLINDER, along the z axis: {radius, half length, -}. The half length of a capsule is without
     *   its round ends.
     * - ELLIPSOID and BOX: half of the size along the x, y and z axes.
     */
    enum class SITE_SHAPE
    {
        SPHERE,
        CAPSULE,
        CYLINDER,
        ELLIPSOID,
        BOX
    };

    /**
     * @brief The type of an element of the scene, for the methods that find it by its name. ANY is the first one with that
     *        name, in this order: a body (an object or a robot), a site, a camera, a light, a joint and an actuator. It is only
     *        needed if two elements of different types have the same name. CONSTRAINT is a weld or a connection, for remove().
     */
    enum class ELEMENT
    {
        ANY,
        BODY,
        SITE,
        CAMERA,
        LIGHT,
        JOINT,
        ACTUATOR,
        CONSTRAINT
    };

    /**
     * @brief How a joint lets its body move with respect to the body that carries it (add_joint()).
     *
     * - HINGE: it turns about an axis. Its position is an angle, in radians.
     * - SLIDE: it moves along an axis. Its position is a distance, in meters.
     * - BALL: it turns in any direction about a point.
     */
    enum class JOINT
    {
        HINGE,
        SLIDE,
        BALL
    };

    /**
     * @brief What an actuator does with its command (add_actuator()). q is the position of its joint.
     *
     * - MOTOR: applies it, as a torque (or a force, in a SLIDE joint): gain*command. See Simulator::set_joint_target_forces().
     * - POSITION: takes the joint to it: gain*(command - q) - damping*dq/dt. See Simulator::set_joint_target_positions().
     * - VELOCITY: moves the joint at it: gain*(command - dq/dt). See Simulator::set_joint_target_velocities().
     */
    enum class ACTUATOR
    {
        MOTOR,
        POSITION,
        VELOCITY
    };

    /**
     * @brief Some materials for set_material(), with their values of metallic and roughness. They do not change the color,
     *        except GOLD, and CRYSTAL its transparency.
     *
     * - POLISHED_METAL: 1 and 0.1 (it reflects almost as a mirror).
     * - BRUSHED_METAL: 1 and 0.4 (e.g., machined aluminium).
     * - METALLIC_PAINT: 0.5 and 0.3 (e.g., that of a car).
     * - GLOSSY_PLASTIC: 0 and 0.2.
     * - MATTE_PLASTIC: 0 and 0.5.
     * - RUBBER: 0 and 0.9 (also for fabric or cardboard).
     * - CRYSTAL: 0 and 0.05, and transparent (e.g., glass or clear acrylic).
     * - GOLD: 1 and 0.2, and the color of gold, which stays if another material is set afterwards.
     */
    enum class MATERIAL
    {
        POLISHED_METAL,
        BRUSHED_METAL,
        METALLIC_PAINT,
        GLOSSY_PLASTIC,
        MATTE_PLASTIC,
        RUBBER,
        CRYSTAL,
        GOLD
    };

    /**
     * @brief The files (.png) of the sides of a sky, for set_sky(): square images of the same size, seen from the center.
     */
    struct SkyImages
    {
        std::string right;  ///< Towards -x
        std::string left;   ///< Towards +x
        std::string up;     ///< Towards +z
        std::string down;   ///< Towards -z
        std::string front;  ///< Towards -y
        std::string back;   ///< Towards +y
    };

    explicit SceneBuilder(const std::string& name = "scene");
    ~SceneBuilder();
    SceneBuilder(const SceneBuilder&) = delete;
    SceneBuilder& operator=(const SceneBuilder&) = delete;
    SceneBuilder(SceneBuilder&&) noexcept;
    SceneBuilder& operator=(SceneBuilder&&) noexcept;

    // Physics options of the scene (the options of the robots are not used)
    void set_timestep(const double& timestep);
    void set_integrator(const INTEGRATOR& integrator);
    // As a pure quaternion, in m/s^2. DQ(0): without gravity
    void set_gravity(const DQ_robotics::DQ& gravity = -9.81*DQ_robotics::k_);
    void set_gravity(const Eigen::Vector3d& gravity);
    // {x, y, z}: without this one, the braces would also be the first coefficients of a DQ
    void set_gravity(std::initializer_list<double> gravity);

    // Environment
    void add_floor(const std::string& name = "floor");
    // The images around the scene (a sky box), instead of the blue gradient
    void set_sky(const SkyImages& images);
    void add_light(const std::string& name,
                   const DQ_robotics::DQ& position,
                   const DQ_robotics::DQ& direction = DQ_robotics::DQ(0, 0, 0, -1),
                   const bool& directional = false,
                   const std::string& parent_body = "");
    // Moves a light to another body (the world if it is empty)
    void attach_light(const std::string& name, const DQ_robotics::DQ& position, const DQ_robotics::DQ& direction,
                      const std::string& parent_body = "");

    // Objects: a body with a single geometry, named name (the body and the geometry), in the world, or
    // FIXED to a body of the scene that carries it (e.g., a tool on a robot, or an object made of
    // several shapes)
    void add_box(const std::string& name, const DQ_robotics::DQ& pose,
                 const Eigen::Vector3d& half_sizes,
                 const BODY& body = BODY::FIXED,
                 const Eigen::Vector4d& rgba = Eigen::Vector4d(0.7, 0.7, 0.7, 1.0),
                 const double& mass = 1.0,
                 const std::string& parent_body = "");
    void add_sphere(const std::string& name, const DQ_robotics::DQ& pose,
                    const double& radius,
                    const BODY& body = BODY::FIXED,
                    const Eigen::Vector4d& rgba = Eigen::Vector4d(0.7, 0.7, 0.7, 1.0),
                    const double& mass = 1.0,
                    const std::string& parent_body = "");
    void add_cylinder(const std::string& name, const DQ_robotics::DQ& pose,
                      const double& radius, const double& half_length,
                      const BODY& body = BODY::FIXED,
                      const Eigen::Vector4d& rgba = Eigen::Vector4d(0.7, 0.7, 0.7, 1.0),
                      const double& mass = 1.0,
                      const std::string& parent_body = "");
    void add_capsule(const std::string& name, const DQ_robotics::DQ& pose,
                     const double& radius, const double& half_length,
                     const BODY& body = BODY::FIXED,
                     const Eigen::Vector4d& rgba = Eigen::Vector4d(0.7, 0.7, 0.7, 1.0),
                     const double& mass = 1.0,
                     const std::string& parent_body = "");
    // A mesh, from an STL, OBJ or MSH file, which is stored in the scene. The scale turns the units of the
    // file into meters (e.g., 0.001 for millimeters). The contacts use its convex hull
    void add_mesh(const std::string& name, const DQ_robotics::DQ& pose,
                  const std::string& file,
                  const BODY& body = BODY::FIXED,
                  const Eigen::Vector4d& rgba = Eigen::Vector4d(0.7, 0.7, 0.7, 1.0),
                  const double& mass = 1.0,
                  const double& scale = 1.0,
                  const std::string& parent_body = "",
                  const DQ_robotics::DQ& origin = DQ_robotics::DQ(0));
    // An object of the library, ready to use, with its shapes for the contacts and materials for the realistic images:
    // furniture, cardboard boxes, glassware, floors, environments, and Suzanne, the monkey of Blender. get_asset_names() has their
    // names. body is that of the asset, unless it is given: FREE for what is light (e.g., a chair), and FIXED for the rest (e.g., a table)
    void add_asset(const std::string& name, const std::string& asset,
                   const DQ_robotics::DQ& pose = DQ_robotics::DQ(1),
                   const std::optional<BODY>& body = std::nullopt);
    static std::vector<std::string> get_asset_names();
    // A plane (e.g., a wall), whose normal is the z axis of its pose: FIXED or KINEMATIC. Its half sizes
    // are only how it is drawn (0: infinite), since its contacts are always infinite
    void add_plane(const std::string& name, const DQ_robotics::DQ& pose,
                   const Eigen::Vector2d& half_sizes = Eigen::Vector2d(0, 0),
                   const BODY& body = BODY::FIXED,
                   const Eigen::Vector4d& rgba = Eigen::Vector4d(0.7, 0.7, 0.7, 1.0));
    // An uneven terrain: heights(i, j) is the height of the point i along x and j along y of a grid centered at the
    // pose, whose points are at a distance resolution. All in meters. FIXED
    void add_terrain(const std::string& name, const DQ_robotics::DQ& pose,
                     const Eigen::MatrixXd& heights,
                     const double& resolution,
                     const Eigen::Vector4d& rgba = Eigen::Vector4d(0.5, 0.5, 0.45, 1.0));

    // A site in the world: a frame without physics, e.g., a target moved with set_site_pose()
    void add_site(const std::string& name, const DQ_robotics::DQ& pose,
                  const double& size = 0.02,
                  const Eigen::Vector4d& rgba = Eigen::Vector4d(1.0, 0.0, 0.0, 0.5),
                  const std::string& parent_body = "");
    void add_site(const std::string& name, const DQ_robotics::DQ& pose,
                  const SITE_SHAPE& shape, const Eigen::Vector3d& size,
                  const Eigen::Vector4d& rgba = Eigen::Vector4d(1.0, 0.0, 0.0, 0.5),
                  const std::string& parent_body = "");
    // Moves a site, with its sensors, to another body (the world if it is empty)
    void attach_site(const std::string& name, const DQ_robotics::DQ& pose, const std::string& parent_body = "");

    // Sensors, on a body of the scene (e.g., of a robot, with its prefixed name) or in the world. Each
    // one is a site, named name, with MuJoCo sensors: read them with Simulator::get_imu_*(name),
    // get_wrench(name), get_touch(name) and get_range(name)
    void add_imu(const std::string& name, const DQ_robotics::DQ& pose, const std::string& parent_body = "");
    void add_force_torque_sensor(const std::string& name, const DQ_robotics::DQ& pose, const std::string& body);
    void add_touch_sensor(const std::string& name, const DQ_robotics::DQ& pose,
                          const Eigen::Vector3d& half_sizes, const std::string& parent_body = "");
    void add_rangefinder(const std::string& name, const DQ_robotics::DQ& pose, const std::string& parent_body = "");

    // A camera, on a body of the scene or in the world, rendered with Simulator::start_camera().
    // It looks along the -z axis of its pose, with x to the right of the image and y up (MuJoCo's
    // convention); look_at() gives such a pose. fovy is the vertical field of view, in degrees.
    void add_camera(const std::string& name, const DQ_robotics::DQ& pose,
                    const std::string& parent_body = "",
                    const double& fovy = 45.0,
                    const int& width = 640,
                    const int& height = 480);
    // Moves a camera to another body (the world if it is empty)
    void attach_camera(const std::string& name, const DQ_robotics::DQ& pose, const std::string& parent_body = "");
    // The pose of a camera at position (a pure quaternion) that looks at target, with the top of the
    // image towards up as much as possible
    static DQ_robotics::DQ look_at(const DQ_robotics::DQ& position, const DQ_robotics::DQ& target,
                                   const DQ_robotics::DQ& up = DQ_robotics::k_);

    // Robots of the robots library (or any robot described by a RobotDescription), in the
    // world or mounted on a body of the scene (e.g., an arm on a quadruped)
    RobotDescription add_robot(const RobotDescription& robot,
                               const std::string& prefix,
                               const DQ_robotics::DQ& pose = DQ_robotics::DQ(1),
                               const std::string& parent_body = "");
    // A robot from an MJCF file (e.g., of MuJoCo Menagerie), with its meshes and textures. The root_body is
    // only needed if the file has more bodies attached to its world
    RobotDescription add_robot_from_file(const std::string& file,
                                         const std::string& prefix,
                                         const DQ_robotics::DQ& pose = DQ_robotics::DQ(1),
                                         const std::string& parent_body = "",
                                         const std::string& root_body = "");
    // All the bodies of an MJCF file, e.g., a robot, or a table with objects, but not its floor, its lights, etc. Returns the
    // names of those attached to the world, with the prefix
    std::vector<std::string> add_model_from_file(const std::string& file, const std::string& prefix,
                                                 const DQ_robotics::DQ& pose = DQ_robotics::DQ(1));

    // Robots made of objects: each link is an object, on the body that carries it, and a joint lets it move.
    // Move an object or a robot, with everything on it, to another body (the world if it is empty)
    void attach_body(const std::string& name, const DQ_robotics::DQ& pose, const std::string& parent_body = "");
    // A joint between a body and the one that carries it. The position and the axis are in the frame of the body that it moves
    void add_joint(const std::string& name, const std::string& body, const JOINT& type,
                   const DQ_robotics::DQ& position = DQ_robotics::DQ(0),
                   const DQ_robotics::DQ& axis = DQ_robotics::k_);
    void set_joint_axis(const std::string& name, const DQ_robotics::DQ& position, const DQ_robotics::DQ& axis);
    // In radians or meters. From -infinity to infinity: without limits
    void set_joint_limits(const std::string& name, const double& min, const double& max);
    void set_joint_damping(const std::string& name, const double& damping);
    void set_joint_friction(const std::string& name, const double& friction);
    void set_joint_armature(const std::string& name, const double& armature);
    // What moves a joint with the commands of the program, e.g., of Simulator::set_joint_target_positions()
    void add_actuator(const std::string& name, const std::string& joint, const ACTUATOR& type,
                      const double& gain = 1.0, const double& damping = 0.0);
    void set_actuator_gains(const std::string& name, const double& gain, const double& damping = 0.0);
    // Where the joints are after Simulator::reset_simulation("home")
    void set_home_positions(const std::vector<std::string>& joints, const Eigen::VectorXd& positions);
    // More shapes for an object or a link, which move with it. They are found by their number: 0, 1, ... The pose is in the frame of
    // the body, and add_geometry() returns the number of the new one
    int add_geometry(const std::string& body, const SITE_SHAPE& shape, const Eigen::Vector3d& size,
                     const DQ_robotics::DQ& pose = DQ_robotics::DQ(1),
                     const Eigen::Vector4d& rgba = Eigen::Vector4d(0.7, 0.7, 0.7, 1.0),
                     const double& mass = 0.0);
    void set_geometry_shape(const std::string& body, const int& geometry, const SITE_SHAPE& shape, const Eigen::Vector3d& size);
    void set_geometry_pose(const std::string& body, const int& geometry, const DQ_robotics::DQ& pose);
    void remove_geometry(const std::string& body, const int& geometry);
    // Closes a kinematic chain, e.g., a four-bar linkage: the points of two sites, on different bodies, are always together
    void add_connection(const std::string& name, const std::string& site, const std::string& other_site);

    // A weld between two bodies (or a body and the "world"), e.g., of a gripper and an object. It starts
    // disabled: Simulator::set_weld_enabled() holds the bodies as they are, and releases them
    void add_weld(const std::string& name, const std::string& body, const std::string& other_body);

    // Remove an object, a site, a sensor (by its site), a camera, a light, a weld, a connection, the floor, a robot
    // (by the prefixed name of its root body), a joint (its body stays where it is, fixed) or an actuator
    void remove(const std::string& name, const ELEMENT& type = ELEMENT::ANY);
    // Change the name of a body, a site, a camera, a light, a joint or an actuator, and wherever the scene uses it
    void rename(const std::string& name, const std::string& new_name, const ELEMENT& type = ELEMENT::ANY);
    // Add a copy of a site, a camera or a light, on the same body, or of a body of the world with everything on it (an
    // object or a robot). Returns its name: box_2 for a copy of box
    std::string duplicate(const std::string& name, const DQ_robotics::DQ& pose, const ELEMENT& type = ELEMENT::ANY);

    // Change an object: a body with a single geometry, as those of add_box(), etc.
    void set_shape(const std::string& name, const SITE_SHAPE& shape, const Eigen::Vector3d& size);
    // Make an object (also with meshes) or a site larger or smaller, along each of its axes. Its density stays the same
    void scale(const std::string& name, const Eigen::Vector3d& factors, const ELEMENT& type = ELEMENT::ANY);
    void scale(const std::string& name, const double& factor, const ELEMENT& type = ELEMENT::ANY);
    void set_mass(const std::string& name, const double& mass);
    void set_body(const std::string& name, const BODY& body);  // how it moves
    // Whether the geometries of a body collide (e.g., false for a KINEMATIC handle that is only seen
    // and dragged in the GUI)
    void set_collisions(const std::string& bodyname, const bool& flag);
    // Sliding friction of the contacts of a body (or the floor), whatever that of the other body
    void set_friction(const std::string& bodyname, const double& friction);
    // The color of a body, e.g., one of a robot, (or of the floor), or only of one of its geometries, by its number: 0, 1, ...
    void set_color(const std::string& name, const Eigen::Vector4d& rgba, const int& geometry = -1);
    // What a body (or the floor) or a site looks made of in the images of Filament: metallic is 1 for a metal and 0 for
    // anything else, and roughness goes from 0 (polished) to 1 (matte). See Simulator::set_image_renderer()
    void set_material(const std::string& name, const double& metallic, const double& roughness,
                      const ELEMENT& type = ELEMENT::ANY);
    void set_material(const std::string& name, const MATERIAL& material, const ELEMENT& type = ELEMENT::ANY);
    // An image (.png) on a body (or the floor) or a site, e.g., of wood, repeated along each side. An empty file removes it
    void set_texture(const std::string& name, const std::string& file, const Eigen::Vector2d& repeat = {1, 1},
                     const ELEMENT& type = ELEMENT::ANY);
    void set_texture_repeat(const std::string& name, const Eigen::Vector2d& repeat, const ELEMENT& type = ELEMENT::ANY);
    // Images (.png) with its relief (a normal map) and its roughness in each point, for the images of Filament. They come with
    // the materials of, e.g., polyhaven.com or ambientcg.com. An empty file removes them
    void set_normal_map(const std::string& name, const std::string& file, const ELEMENT& type = ELEMENT::ANY);
    void set_roughness_map(const std::string& name, const std::string& file, const ELEMENT& type = ELEMENT::ANY);

    Model build() const;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
    inline static const std::string error_msg_layout_ = "Bad call in SceneBuilder::";

    // Simulator::edit_scene() edits the scene of the simulator through a builder
    friend class Simulator;
    explicit SceneBuilder(std::unique_ptr<Impl> impl);
};

}
