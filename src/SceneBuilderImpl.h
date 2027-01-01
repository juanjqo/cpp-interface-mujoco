/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the implementation of SceneBuilder, also used by
// Simulator::edit_scene().

#pragma once
#include <mujoco_stage/SceneBuilder.h>
#include "mujoco/mujoco.h"
#include "BodyLayers.h"
#include "CutMesh.h"
#include <array>
#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace mujoco_stage
{

// The values that set_material() gives to each MATERIAL
struct MaterialValues
{
    double metallic, roughness;
    double opacity = 1;  // that of an opaque body when it gets the material
    std::optional<std::array<float, 3>> color = std::nullopt;  // it keeps its color without it
};
MaterialValues material_values(const SceneBuilder::MATERIAL& material);

// What an object of the library is, as its file says in its first comment (see SceneBuilder::get_asset_names())
std::string asset_description(const std::string& asset);

// The integrator, as MuJoCo has it
mjtIntegrator to_mujoco(const SceneBuilder::INTEGRATOR& integrator);

class SceneBuilder::Impl
{
public:
    mjSpec* spec_ = nullptr;
    bool owns_spec_ = true;  // false when it edits the scene of a Simulator

    // The "home" keyframe of the scene, by name, so that it survives changes of the joint order:
    // the configuration of each named joint, the pose of each free body (7 values, in the world),
    // and the control of each named actuator. Everything else is at its initial value (qpos0).
    std::map<std::string, std::vector<double>> home_qpos_;
    std::map<std::string, std::vector<double>> home_free_pose_;
    std::map<std::string, double> home_ctrl_;

    // The files (meshes, textures, ...) of the robots and meshes added by this builder, by their path in the
    // scene: robot_assets/<name>_<hash of the content>.<extension>, so that the same file is
    // stored once, and different files never share a path (or a file name, which MuJoCo's virtual
    // file system also matches). build() returns them; edit_scene() adds them to the simulator.
    std::map<std::string, std::vector<unsigned char>> assets_;

    // The names of the bodies, joints, sites and actuators that remove() removed. An element added
    // later with one of these names is a new one: edit_scene() does not give it the old state.
    std::map<mjtObj, std::set<std::string>> removed_;

    // The bodies whose name was changed, by their new name: edit_scene() gives them their state
    std::map<std::string, std::string> renamed_bodies_;
    std::map<std::string, std::string> renamed_sites_;
    // The bodies that duplicate() added, by their name, and that of the original one before all the changes
    std::map<std::string, std::string> copied_bodies_;
    // The same with the cameras, the lights and the sites (of the sensors), by their type: edit_scene() gives them their layers
    std::map<mjtObj, std::map<std::string, std::string>> renamed_elements_;
    std::map<mjtObj, std::map<std::string, std::string>> copied_elements_;
    void add_renamed_element(const mjtObj& type, const std::string& name, const std::string& new_name);
    void add_copied_element(const mjtObj& type, const std::string& name, const std::string& copy_name);

    // An object has another type of body: MuJoCo does not adapt the keyframes, so edit_scene() does it. And the objects
    // that set_body() changed, which edit_scene() leaves where they are now.
    bool new_body_types_ = false;
    std::set<std::string> retyped_bodies_;

    // The bodies moved with attach_body(): they are new for MuJoCo, so edit_scene() gives their joints the state that they had
    std::set<std::string> attached_bodies_;

    // The sites moved with attach_site(): edit_scene() does not give them the pose set with set_site_pose()
    std::set<std::string> attached_sites_;

    static constexpr const char* home_keyframe_name_ = "home";

    // A new, empty scene
    explicit Impl(const std::string& name);

    // The scene of a loaded model: spec compiled into model, whose "home" keyframe (if any) is kept
    Impl(mjSpec* spec, const mjModel* model);

    ~Impl();
    Impl(const Impl&) = delete;
    Impl& operator=(const Impl&) = delete;

    mjsBody* world() const;
    // The body of the scene with that name, or the world if the name is empty
    mjsBody* body_or_world(const std::string& name, const std::string& function_name) const;
    void check_name_is_free(const mjtObj& type, const std::string& name) const;

    void add_site(const std::string& name, const DQ_robotics::DQ& pose, const mjtGeom& type, const double size[3],
                  const Eigen::Vector4d& rgba, const std::string& parent_body);
    void attach_site(const std::string& name, const DQ_robotics::DQ& pose, const std::string& parent_body);
    // A copy of a site, on another body, takes its place
    // Copies the shape of a site, except its name and its pose
    static void copy_site(const mjsSite* from, mjsSite* to);
    static void copy_camera(const mjsCamera* from, mjsCamera* to);
    void move_site(mjsElement* element, const std::string& name, const DQ_robotics::DQ& pose, mjsBody* parent);
    // The ends of the names of the sensors that the builder adds to a site
    static constexpr const char* sensor_suffixes_[] = {"_orientation", "_angular_velocity", "_linear_acceleration",
                                                       "_force", "_torque", "_touch", "_range"};
    // Whether a site has a sensor of that type
    bool has_sensor(const std::string& site, const mjtSensor& type) const;
    // The body that add_rangefinder() gave to a site in the world, or nullptr
    mjsBody* own_body(const std::string& site) const;
    void attach_camera(const std::string& name, const DQ_robotics::DQ& pose, const std::string& parent_body);
    void rename_camera(const std::string& name, const std::string& new_name);
    // Copies a light, except its name, its position and its direction
    static void copy_light(const mjsLight* from, mjsLight* to);
    // The position and the direction of a light, as pure quaternions
    static void set_light_pose(mjsLight* light, const DQ_robotics::DQ& position, const DQ_robotics::DQ& direction);
    // A light without a name is found by its id, to give it one (and without new_name, it has none again)
    void rename_light(const std::string& name, const std::string& new_name, const int& id = -1);
    void rename_joint(const std::string& name, const std::string& new_name);
    void rename_actuator(const std::string& name, const std::string& new_name);
    void rename(const mjtObj& type, const std::string& name, const std::string& new_name);
    // The type of the element with that name (see ELEMENT)
    mjtObj find_type(const std::string& name, const ELEMENT& type, const std::string& function_name) const;
    static mjtObj to_mujoco(const ELEMENT& type);  // mjOBJ_UNKNOWN: ANY
    static mjtGeom to_mujoco(const SITE_SHAPE& shape);
    // Changes the name of a site, and of its sensors that are named after it
    void rename_site(const std::string& name, const std::string& new_name);

    // Changes the name of a body, and of its geometry if it has the same one
    void rename_body(const std::string& name, const std::string& new_name);

    // Adds a copy of a site, a camera or a light, on the same body, or of a body of the world with everything on it (e.g.,
    // an object or a robot), with their sensors, actuators, ... Returns its name: box_2 for a copy of box, box_3 for the
    // next one. A light shines along the -z axis of its pose, as a camera looks.
    std::string duplicate(const mjtObj& type, const std::string& name, const DQ_robotics::DQ& pose);
    // The geometry of an object: a body with only one, fixed, free or kinematic, without others on it. Otherwise nullptr.
    mjsGeom* object_geom(const std::string& name) const;
    // The geometries of a body, or the floor (a geometry of the world). It throws if there are none
    std::vector<mjsGeom*> geoms_of(const std::string& bodyname, const std::string& function_name) const;
    // How the geometries of a body, a geometry or a site look: the name of the material (empty: without one) and the color.
    // They can be changed
    struct Look
    {
        mjString* material;
        float* rgba;
    };
    std::vector<Look> looks_of(const std::string& name, const ELEMENT& type, const std::string& function_name) const;
    // Their materials and their colors, as they are written: the restore functions undo set_material(), set_texture() and
    // set_color()
    std::vector<std::string> materials_of(const std::string& name, const ELEMENT& type) const;
    void restore_materials(const std::string& name, const ELEMENT& type, const std::vector<std::string>& materials);
    std::vector<std::array<float, 4>> colors_of(const std::string& name, const ELEMENT& type) const;
    void restore_colors(const std::string& name, const ELEMENT& type, const std::vector<std::array<float, 4>>& colors);
    static void set_rgba(const Look& look, const float rgba[4]);
    // The color that is drawn: that of the material, if it does not have its own one
    std::array<float, 4> drawn_color(const Look& look) const;
    const mjsMaterial* find_material(const std::string& name) const;  // or nullptr
    // Gives to a geometry or a site a copy of its material (or a new one) with that name, and changes the copy
    void change_material(const Look& look, const std::string& new_name, const std::function<void(mjsMaterial*)>& change);
    static void check_is_png(const std::string& file, const std::string& function_name);
    // Removes from assets_ the files that no element has
    void remove_unused_files();
    void set_sky(const SkyImages& images, const std::string& function_name);
    // Adds an image, and returns the name of its texture
    std::string add_texture_asset(const std::string& file, const std::string& function_name);
    // set_normal_map() (role: mjTEXROLE_NORMAL) and set_roughness_map() (mjTEXROLE_ROUGHNESS)
    void set_map(const std::string& name, const std::string& file, const mjtTextureRole& role, const ELEMENT& type,
                 const std::string& function_name);
    struct ObjectEdit
    {
        bool new_shape = false, new_color = false, new_mass = false, new_friction = false, new_collisions = false,
             new_body = false;
        mjtGeom shape = mjGEOM_SPHERE;
        double size[3] = {0, 0, 0};
        double geom_pos[3] = {0, 0, 0}, geom_quat[4] = {1, 0, 0, 0};  // where the geometry is now
        float rgba[4] = {0, 0, 0, 1};
        double mass = 0;  // its mass now, or the new one: a new shape keeps the mass
        bool default_mass = false;  // mass is not used: it has none, and MuJoCo computes it with its density
        double friction = 0;
        bool collides = true;
        BODY body = BODY::FIXED;
        DQ_robotics::DQ pose{1};  // of the body, if it changes to other type
    };
    void edit_object(const std::string& name, const ObjectEdit& edit);
    // Whether a body, or what hangs from it, has joints, except a free one: then it is a robot, or a link of one
    static bool has_joints(mjsBody* body);
    // The mass of the only geometry of a body, which is that of the body if it has an inertia of its own. NaN: that of its density
    double object_mass(const mjsGeom* geom, const mjsBody* body) const;
    // The body of an object and those that hang from it. Throws if it is a robot (it has joints) or an environment
    std::vector<mjsBody*> bodies_of_object(const std::string& name, const std::string& function_name) const;
    // SceneBuilder::set_mass() of an object with several geometries, or of a link, without what hangs from it: each one keeps its part of
    // the total
    void set_total_mass(const std::string& name, const double& mass, const std::string& function_name);
    // SceneBuilder::scale() of a body. scaled_mesh() returns the name of a mesh with other factors, which it adds if needed
    void scale_object(const std::string& name, const Eigen::Vector3d& factors, const std::string& function_name);
    std::string scaled_mesh(const std::string& name, const Eigen::Vector3d& factors);
    // What edit_object() changes, except the type of body, to undo it
    struct ObjectValues
    {
        mjsGeom geom;
        mjsBody body;
    };
    ObjectValues object_values(const std::string& name) const;
    void set_object_values(const std::string& name, const ObjectValues& values);
    static void set_inertia(const mjsBody& from, mjsBody* to);
    static void set_automatic_inertia(mjsBody* body);  // MuJoCo computes it, with its geometries
    static void set_geom_pose(mjsGeom* geom, const DQ_robotics::DQ& pose, const std::string& function_name);
    static void check_size(const SITE_SHAPE& shape, const Eigen::Vector3d& size, const std::string& function_name);

    // A geometry as it is written, to copy it
    struct GeomValues
    {
        mjsGeom values;  // except its texts
        std::string name, material, mesh;
        std::vector<double> userdata;
    };
    static GeomValues geom_values(const mjsGeom* geom);
    static void set_geom_values(const GeomValues& saved, mjsGeom* geom);  // except its name
    // An object before its first cut, for restore_object()
    struct WholeObject
    {
        std::vector<GeomValues> geoms;
        mjsBody inertia;
    };
    // What a plane does to each geometry of an object. The plane is in the frame of its body
    struct ObjectCut
    {
        struct Part
        {
            CutMesh mesh;  // before the cut
            CutPieces pieces;
            bool is_cut = false;  // otherwise it is all at one side
        };
        Eigen::Vector3d normal;
        double distance;
        std::vector<Part> parts;
    };
    // Without a value, if the plane does not cross it, or takes a part too small for MuJoCo. It throws if it cannot be cut
    static std::optional<ObjectCut> prepare_cut(const mjModel* m, const std::string& name, const Eigen::Vector3d& normal,
                                                const double& distance, const std::string& function_name);
    // Cuts an object of the scene, compiled into m. The part in front of the plane is a new FREE object, and the other one keeps the name.
    // inside: the color of the section, or that of the object. whole gets how it was, if it is given. Returns the name of the new object
    std::string cut_object(const std::string& name, const ObjectCut& cut, const mjModel* m,
                           const std::optional<Eigen::Vector4d>& inside, WholeObject* whole);
    void restore_object(const std::string& name, const WholeObject& whole);
    static constexpr const char* cut_mesh_suffix_ = "_cut_";
    void remove_cut_meshes(const std::set<std::string>& names);
    // The new objects of cut_object(), by their name: edit_scene() puts them where the part was, with its velocity
    struct CutPiece
    {
        std::string from;
        Eigen::Vector3d position;        // in the frame of that object
        Eigen::Vector3d normal;
        double distance;
    };
    std::map<std::string, CutPiece> cut_pieces_;

    // SceneBuilder::attach_body()
    void attach_body(const std::string& name, const DQ_robotics::DQ& pose, const std::string& parent_body);
    void add_joint(const std::string& name, const std::string& bodyname, const JOINT& type,
                   const DQ_robotics::DQ& position, const DQ_robotics::DQ& axis);
    void add_actuator(const std::string& name, const std::string& joint, const ACTUATOR& type, const double& gain,
                      const double& damping);
    // The joint with that name, which cannot be a free one
    mjsJoint* joint_of(const std::string& name, const std::string& function_name) const;
    static void check_gains(const ACTUATOR& type, const double& gain, const double& damping, const std::string& function_name);
    static void set_axis(mjsJoint* joint, const DQ_robotics::DQ& position, const DQ_robotics::DQ& axis,
                         const std::string& function_name);
    // Removes what uses a joint or an actuator by its name, which MuJoCo keeps when it is deleted. Throws if a tendon does
    void remove_users(const mjtObj& type, const std::string& name, const std::string& function_name);
    // A body with joints does not collide with the one that carries it. MuJoCo only does it if the latter moves, so here an
    // <exclude> does it, whose name has this text (also after the scene is added to another one with a prefix)
    static constexpr const char* joint_exclude_ = "mujoco_stage_joint:";
    void update_joint_exclude(mjsBody* body);
    // The same for the two bodies of add_connection(), which are together at its point. The name of the connection is that of its
    // <exclude> without this text, and update_connection_excludes() follows its sites to their bodies
    static constexpr const char* connection_exclude_ = "mujoco_stage_connection:";
    void update_connection_excludes();

    // One of the geometries of a body, by its number
    mjsGeom* geometry_of(const std::string& bodyname, const int& geometry, const std::string& function_name) const;
    // The pose and the size of a geometry that is given by its ends (fromto)
    static void replace_ends(mjsGeom* geom);
    // Whether MuJoCo computes the inertia of a body with its geometries, or its file gives the same one (e.g., save_model())
    bool has_inertia_of_geoms(mjsBody* body) const;
    void remove_geometry(const std::string& bodyname, const int& geometry, const std::string& function_name);

    // A copy of a scene with only a body of its world and what hangs from it, and what is only of them: their joints, actuators,
    // sensors, tendons, ... The caller owns it. model: that of the scene. vfs: its files
    static mjSpec* only_robot(const mjSpec* spec, const mjModel* model, const mjVFS* vfs, const std::string& bodyname,
                              const std::string& function_name);
    // MuJoCo does not adapt the keyframes to a new joint: they are removed, and added again without values (see
    // Simulator::Impl::_set_named_keyframes())
    std::vector<std::pair<std::string, double>> take_keyframes();
    void add_empty_keyframes(const std::vector<std::pair<std::string, double>>& keyframes);

    // Adds the site of a sensor to the body parent_body (or the world), checking that its name, and
    // the names of its sensors (name + each suffix), are free
    mjsSite* add_sensor_site(const std::string& name, const DQ_robotics::DQ& pose,
                             const std::string& parent_body, const std::vector<std::string>& sensor_suffixes,
                             const std::string& function_name);
    // Adds a sensor of the given type to a site, named name
    mjsSensor* add_site_sensor(const std::string& name, const mjtSensor& type, const std::string& site_name);

    void add_primitive(const std::string& name, const DQ_robotics::DQ& pose, const mjtGeom& type,
                       const double size[3], const BODY& body, const Eigen::Vector4d& rgba,
                       const double& mass, const std::string& parent_body, const std::string& mesh = "");
    // Adds a mesh (the asset) to the scene, with its file, unless it already has it, and returns its name
    std::string add_mesh_asset(const std::string& file, const double& scale, const mjtNum origin[3], const std::string& function_name);
    RobotDescription add_robot(const RobotDescription& robot,
                               const std::string& prefix, const DQ_robotics::DQ& pose,
                               const std::string& parent_body);
    RobotDescription add_robot_from_file(const std::string& file, const std::string& prefix,
                                         const DQ_robotics::DQ& pose, const std::string& parent_body,
                                         const std::string& root_body);
    std::vector<std::string> add_model_from_file(const std::string& file, const std::string& prefix,
                                                 const DQ_robotics::DQ& pose);
    void add_asset(const std::string& name, const std::string& asset, const DQ_robotics::DQ& pose,
                   const std::optional<BODY>& body);
    // The common part of those above: attaches the body root_id of the robot (or, if it is all_bodies_, every body of its
    // world), parsed into child and compiled into model, with the files in robot.model.assets
    static constexpr int all_bodies_ = -1;
    RobotDescription place_robot(mjSpec* child, const mjModel* model, const int& root_id,
                                 const RobotDescription& robot,
                                 const std::string& prefix, const DQ_robotics::DQ& pose,
                                 const std::string& parent_body, const std::string& function_name);
    void remove(const std::string& name);
    // The same, only for an element of that type (a site and a body can have the same name)
    bool remove(const mjtObj& type, const std::string& name);
    // Removes a site, and the body that add_rangefinder() gave it in the world
    void remove_site(const std::string& name);
    // True if an element with that name was removed (another one may have that name now)
    bool was_removed(const mjtObj& type, const std::string& name) const;

    // Reads the "home" values from a keyframe of a model
    void read_home(const mjModel* model, const int& keyframe_id);

    // Called right after spec was compiled into model, when all its keyframes exist: deletes the
    // keyframes of the robots and the old "home" keyframe, and adds a "home" keyframe for the
    // layout of model. The spec must then be compiled again.
    void fix_keyframes(mjSpec* spec, const mjModel* model) const;
    void set_home_positions(const std::vector<std::string>& joints, const Eigen::VectorXd& positions);
    void add_home(mjSpec* spec, const mjModel* model) const;

    // Compiles a copy of the scene with its "home" keyframe and returns it as MJCF
    std::string to_xml() const;
    // Writes a compiled scene as MJCF, with exact numbers
    static std::string write_xml(const mjSpec* spec, const std::string& function_name);

    // A scene ready to be written in a folder, with the files to write there, by their path in it. The files that are
    // already in the folder are used where they are.
    using Files = std::map<std::string, std::vector<unsigned char>>;
    struct SavedScene
    {
        std::string xml;
        Files files;
    };
    // spec is not changed. Its files are in memory_files, or in the disk, in model_folder (if it is not empty).
    static SavedScene save(const mjSpec* spec, const Files& memory_files, const std::filesystem::path& model_folder,
                           const std::filesystem::path& folder, const SceneTexts& texts = {});
};

}
