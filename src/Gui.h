/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#pragma once
#include <atomic>
#include <array>
#include <chrono>
#include <cstdint>
#include <ctime>
#include <deque>
#include <filesystem>
#include <functional>
#include <future>
#include <list>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <vector>
#include "ActuatorGains.h"
#include "Assistant.h"
#include "BodyLayers.h"
#include "Cameras.h"
#include "mujoco/mujoco.h"
#include "mujoco_stage/SceneBuilder.h"
#include "ElementValues.h"
#include "FileHistory.h"
#include "LayerEdit.h"
#include "LibraryFolder.h"
#include "Messages.h"
#include "MoveGuide.h"
#include "TurnSteps.h"
#include "RobotLibrary.h"
#include "SelectionBox.h"
#include "Signals.h"
#include "Thumbnails.h"
#include "ViewDrag.h"
#include "ViewMode.h"

struct ImGuiContext;
struct ImPlotContext;

namespace mujoco_stage
{


/**
 * @brief MujocoGui draws the GUI of the viewer (Dear ImGui): docked panels around the 3D view
 *        (scene tree, properties of the selected body, joints, sensors, visualization options, profiler, plots),
 *        a menu bar with the simulation controls, a status bar, and floating windows with the images of the
 *        cameras.
 *
 * Threads (see Simulator::Impl):
 * - The main thread records the window events (on_*(), from the GLFW callbacks), since GLFW
 *   only processes events there, and runs the requests of the GUI (take_requests()).
 * - The viewer thread, with the OpenGL context, draws the GUI (begin_frame(), render()). ImGui is
 *   only used by this thread, so the platform side of ImGui is implemented here instead of with
 *   imgui_impl_glfw, which calls GLFW functions that are only allowed in the main thread.
 *
 * ImGui is not exposed: this header does not include it.
 */
class MujocoGui
{
public:
    /**
     * @brief The computation time of the simulation steps (Profiler panel), in microseconds: the sums
     *        of several steps, and the slowest one. MuJoCo measures the phases of mj_step() while it
     *        has a clock (mjcb_time, see install_clock()).
     */
    struct StepTimes
    {
        int steps = 0;
        double total = 0;
        double total_squares = 0;  // of the times of the steps, for the standard deviation
        double collisions = 0;   // finding the contacts
        double constraints = 0;  // building the constraints: contacts, joint limits, friction, ...
        double solver = 0;       // computing the constraint forces
        double slowest = 0;

        // Gives MuJoCo a clock, unless the program already gave it one
        static void install_clock();
        // Adds a step: its time, measured by the caller, and the timers of MuJoCo before and after it
        void add(const double& step_us, const mjTimerStat* before, const mjTimerStat* after);
        void add(const StepTimes& other);
        double mean() const;
        double standard_deviation() const;
    };

    /**
     * @brief Simulation state shown by the GUI, copied from mjData by the viewer thread under
     *        the physics lock (the panels are drawn without it).
     */
    struct State
    {
        double time = 0;
        std::vector<mjtNum> qpos, qvel, xpos, xquat, sensordata;
        std::vector<mjtNum> joint_anchor, joint_axis, site_pos, site_mat, camera_pos, camera_mat, light_pos, light_dir;
        // In the frames of their bodies
        std::vector<mjtNum> site_local_pos, site_local_quat, camera_local_pos, camera_local_quat, light_local_pos,
            light_local_dir;
        int contacts = 0;
        int constraints = 0;        // the scalar ones (mjData.nefc)
        int solver_iterations = 0;  // of the constraint island with the most iterations
        StepTimes step_times;       // of the steps since the last frame, set by the caller
        void copy(const mjModel* m, const mjData* d);
    };

    struct Statistics
    {
        bool running = false;
        // The program steps the simulation (trigger_next_simulation_step()): the GUI cannot run it in
        // real time (the program's next step would throw) nor step it
        bool stepped_by_program = false;
        double real_time_factor = 0;
        double fps = 0;
        double step_time_us = 0;
    };

    /**
     * @brief A harness (Simulator::add_harness()), as the Properties panel shows and edits it.
     */
    struct Harness
    {
        int body = -1;
        mjtNum anchor[3] = {0, 0, 0};
        mjtNum point[3] = {0, 0, 0};  // where it is attached, in the world (only shown)
        double length = 0;
        double stiffness = 0;
        double damping = 0;
        double swing_damping = 0;
        bool spring = false;  // HARNESS_TYPE::SPRING, or ROPE
        bool enabled = true;
    };

    /**
     * @brief A trajectory or a trail (Simulator::add_trajectory(), add_trail_trajectory()), or a trail added
     *        in the Properties panel, as the GUI shows and edits it.
     */
    struct Trajectory
    {
        std::string name;       // for the methods of Simulator (see gui_trail_name())
        bool of_gui = false;    // added in the GUI: the others are of the program, and can only be hidden
        bool is_trail = false;
        bool of_site = false;   // the trail of a site, instead of a body
        int source_id = -1;     // of the body or the site (-1: none, e.g., a reference frame)
        std::array<float, 4> rgba = {0, 0, 0, 1};
        float line_width = 2;   // pixels
        float length = 1;       // of a trail, about (m)
        Simulator::TRAIL_STYLE style = Simulator::TRAIL_STYLE::LINE;
        float radius = 0.03f, duration = 0.5f;  // of the style AIR (m, s)
        bool hidden = false;
    };

    /**
     * @brief A smoke, a flame, a laser, an arrow, a text, a zone, a ghost or a point cloud of the program (Simulator::add_smoke(), add_laser()...).
     */
    struct Effect
    {
        std::string name;
        bool enabled = true;
        float intensity = 0;
    };

    /**
     * @brief A distance of Simulator::add_measurement().
     */
    struct Measurement
    {
        std::string name, body, other_body;
        bool enabled = true;
        Simulator::MEASUREMENT type = Simulator::MEASUREMENT::SURFACES;
        std::array<float, 4> rgba{};
        Simulator::MeasurementScopes scopes;
        std::optional<double> distance = {};  // only if it is seen
        std::array<std::array<mjtNum, 3>, 2> points{};  // the ends of its line, then
    };

    /**
     * @brief A callout or a text on the screen (Simulator::add_callout(), add_screen_text()).
     */
    struct CaptionId
    {
        bool is_callout = false;
        std::string name;  // empty: none
        bool operator==(const CaptionId& other) const { return is_callout == other.is_callout && name == other.name; }
    };
    struct Caption
    {
        CaptionId id;
        std::string text;
        std::array<float, 2> position{};
        float font_size = 32;
        std::array<float, 4> rgba{};
        Simulator::FONT font = Simulator::FONT::SANS;
        std::string font_file;
        bool enabled = true;
        Simulator::TRAIL_SOURCE source = Simulator::TRAIL_SOURCE::BODY;  // of a callout
        std::string source_name;
        bool with_children = false;
        Simulator::CALLOUT_STYLE style = Simulator::CALLOUT_STYLE::FRAME;
        std::array<float, 4> line_rgba{}, text_rgba{};  // of a callout: as they are seen
        bool has_own_colors = false;                    // the line or the text has one that is not that of the style
        std::optional<std::array<float, 4>> place = {};  // of its text, if it is seen: left, top, right and bottom, as the position
    };

    /**
     * @brief What the Layers panel, and the Properties panel of a body, show. It is empty if they are not shown.
     */
    struct LayerList
    {
        std::map<std::string, bool> layers;  // and whether each one is shown
        std::vector<LayerElement> elements;
    };

    /**
     * @brief What the viewer thread gives the GUI to draw a frame. The caller holds the viewer lock,
     *        which protects m (its structure), opt, scn and cam. The GUI only shows them: to change something, it calls
     *        the methods of Simulator (see Call), or while it is dragged, it gives it to the viewer thread
     *        (gizmo_input(), camera_input(), ...), which does the same as those methods.
     */
    /**
     * @brief The recording of the simulation (Simulator::start_state_recording()) that is replayed or made.
     */
    struct Replay
    {
        bool active = false;  // the simulation shown is a recording
        double time = 0;      // in seconds, from its beginning
        double duration = 0;
        double timestep = 0;
        double speed = 1;
        bool recording = false;      // the simulation is being recorded
        double recorded_time = 0;    // until now, in seconds
    };

    struct Frame
    {
        const mjModel* m;
        const State& state;
        const mjvOption& opt;
        const mjvScene& scn;
        const mjvCamera& cam;
        Simulator::MarkerSize center_size, projection_size;
        bool center_of_mass_projection;  // with the centers of mass (mjVIS_COM)
        bool support_polygons;  // of the robots with a floating base
        Statistics statistics;
        int window_width, window_height;            // screen coordinates (mouse, layout)
        int framebuffer_width, framebuffer_height;  // pixels (rendering)
        const std::vector<Harness>& harnesses;
        const CameraRenderer* cameras;  // the images of the camera windows (nullptr: no camera was started)
        const std::vector<Trajectory>& trajectories;
        const std::vector<Effect>& smokes;
        const std::vector<Effect>& flames;
        const std::vector<Effect>& lasers;
        const std::vector<Effect>& pens;
        const std::vector<Effect>& arrows;  // without intensity
        const std::vector<Effect>& texts;   // the same
        const std::vector<Caption>& captions;
        const std::vector<Effect>& zones;
        const std::vector<Effect>& ghosts;
        const std::vector<Effect>& clouds;
        const std::vector<Measurement>& measurements;
        const LayerList& layers;
        int local_body;
        const SceneEyes& scene_eyes;
        const HiddenBodies& hidden_bodies;  // including the layers and hidden branches
        bool recording;      // the window is being recorded
        bool capture_busy;   // a screenshot or a video is being started or written
        bool screenshot;     // this frame is a screenshot
        Simulator::VIEW_MODE view_mode;
        Simulator::FLOOR_MODE floor;
        bool preview_environment;  // the light, floor and background that are only drawn
        bool preview_floor;        // the model has no floor, so one of those is drawn
        bool world_axes;
        bool cameras_view;
        bool lights_view;
        bool sensors_view;
        bool joints_view;
        bool move_guide_view;
        const std::optional<MoveGuide>& move_guide;  // of moved_element()
        bool large_tools;  // the buttons of the three bars of the 3D view
        Replay replay;
        bool filament;  // the images are rendered with Filament (set_image_renderer())
        const std::map<std::string, Simulator::RENDERER>& camera_renderers;  // of the cameras with another one
        ThumbnailRenderer* thumbnails;  // the images of the Library panel (nullptr: see wants_thumbnails())
    };

    /**
     * @brief Actions asked in the GUI that change the simulation. The main thread runs them, as if
     *        the user called the methods of Simulator.
     */
    struct Requests
    {
        bool toggle_simulation = false;  // start_simulation() or stop_simulation()
        bool step = false;               // trigger_next_simulation_step(), if not running
        bool reset = false;              // reset_simulation(), to reset_keyframe if >= 0
        int reset_keyframe = -1;
        std::optional<Simulator::FLOOR_MODE> floor = {};
        std::optional<double> replay_time = {};  // set_replay_time()
    };

    /**
     * @brief A call of the methods of Simulator asked in the GUI, which the main thread runs as if the program did it.
     */
    struct Call
    {
        std::function<void(Simulator&)> run;
        std::string error;  // shown in the status bar if it throws
    };

    /**
     * @brief A screenshot, a video, a recording of the simulation or the saving of the plots asked in the GUI, run by the main thread.
     */
    struct CaptureRequest
    {
        enum class Action { NONE, SCREENSHOT, RECORD_MP4, RECORD_GIF, STOP_RECORDING, SAVE_PLOTS,
                            RECORD_SIMULATION, STOP_RECORDING_SIMULATION, EXPORT_REPLAY };
        Action action = Action::NONE;
        bool only_view = false;  // the 3D view, instead of the window
        std::function<void(const std::string&)> save;  // SAVE_PLOTS: writes them in the given file
    };

    /**
     * @brief What the File menu shows about the model. The main thread sets it.
     */
    struct LoadedPlugin
    {
        std::string name;
        std::string file;  // empty: the program added it
        std::vector<PluginSetting> settings;
        std::vector<std::string> mujoco_names;  // if it is a library with plugins of MuJoCo (see Simulator::load_mujoco_plugins())
        std::vector<PluginItem> items;          // its buttons, values and drawings
    };
    struct Document
    {
        std::string file;       // its path; empty if it is not from a file
        bool saved = false;     // file was written by this window: Save writes it again without asking
        bool modified = false;  // it has changes that are not saved
        bool editor = false;    // the window can also open other models, and edit all of this one
        std::string undo, redo;  // the changes that can be undone and redone now (empty: none)
        std::string recording = {};  // the last one of the simulation made in this window (empty: none)
        std::vector<LoadedPlugin> plugins = {};
    };

    /**
     * @brief An action of the File menu, run by the main thread.
     */
    struct FileRequest
    {
        // The last seven: only of the dialog, for what is added to the scene, the image of an object, a folder of the library, a
        // plugin, a setting of a plugin, and the font of a text
        enum class Action { NONE, NEW, OPEN, SAVE, SAVE_ROBOT, QUIT, ADD, ADD_MESH, TEXTURE, LIBRARY_FOLDER, PLUGIN, SETTING, FONT };
        Action action = Action::NONE;
        std::string file;  // OPEN, SAVE, SAVE_ROBOT
        std::string body;  // SAVE_ROBOT: the root of the robot
    };

    /**
     * @brief A signal of the simulation in the Plots panel, sampled at each step.
     */
    struct PlotSource
    {
        enum class Kind { JOINT_POSITION, JOINT_VELOCITY, JOINT_FORCE, SENSOR };
        Kind kind = Kind::SENSOR;
        int object = -1;    // the joint or the sensor
        int actuator = -1;  // of the joint, if it has one: positions and velocities have a second line, its command
        int id = 0;         // of its samples
    };

    /**
     * @brief A click in the 3D view (not a drag of the camera), to select the body under the cursor
     *        with mjv_select(): the point relative to the 3D view, from its bottom-left corner.
     */
    struct Pick
    {
        double relx = 0, rely = 0;
        double aspect_ratio = 1;
    };

    /**
     * @brief An object that is dragged from the Library panel is on the 3D view: where would it be? (place_on_scene())
     */
    struct DropQuery
    {
        Pick pick;
        mjtNum low[3] = {0, 0, 0}, high[3] = {0, 0, 0};  // the box around the object
    };

    /**
     * @brief The mouse interaction with the selected body in the 3D view, in the last frame, for
     *        MuJoCo's perturbation (mjv_initPerturb(), mjv_movePerturb()): Ctrl + left drag rotates
     *        the body, Ctrl + right drag moves it (with Shift: in the horizontal plane).
     */
    struct PerturbInput
    {
        bool start = false;  // a drag started: perturb body, held at localpos (in the body frame)
        bool end = false;    // the drag ended
        int body = -1;
        int active = 0;      // mjPERT_ROTATE or mjPERT_TRANSLATE
        mjtNum localpos[3] = {0, 0, 0};
        int action = mjMOUSE_NONE;  // the motion of the mouse in this frame, relative to the
        double dx = 0, dy = 0;      // height of the 3D view
    };

    /**
     * @brief The pose given to a body with the gizmo in the last frame. While the gizmo is dragged,
     *        the body is held at that pose.
     */
    struct GizmoInput
    {
        bool moved = false;  // the gizmo moved body to pos, quat (in the world frame)
        bool end = false;    // the drag of the gizmo ended
        int body = -1;
        mjtNum pos[3] = {0, 0, 0};
        mjtNum quat[4] = {1, 0, 0, 0};
    };

    /**
     * @brief A change of the scene asked in the GUI, which recompiles the model: the main thread runs it. Only what was
     *        added in the GUI can be removed, renamed or moved to another body, since the program does not use it.
     */
    struct SceneEdit
    {
        enum class Action { ADD, REMOVE, RENAME, SET_PARENT, DUPLICATE, EDIT, SET_MATERIAL, SET_TEXTURE, SET_COLOR, SCALE, SET_MASS, ADD_MODEL, ADD_ASSET,
                            SET_INTEGRATOR, SET_TIMESTEP, CHANGE_LAYERS, SET_PLUGIN_SETTING, EDIT_JOINT, EDIT_ACTUATOR, SET_HOME,
                            ADD_GEOMETRY, EDIT_GEOMETRY, REMOVE_GEOMETRY, ADD_CONNECTION };
        enum class Sensor { NONE, IMU, FORCE_TORQUE, TOUCH, RANGEFINDER };
        Action action = Action::ADD;
        mjtObj type = mjOBJ_SITE;  // or mjOBJ_CAMERA, mjOBJ_LIGHT, mjOBJ_BODY: an object with physics, mjOBJ_GEOM: the floor, mjOBJ_JOINT
                                   // or mjOBJ_ACTUATOR
        int id = -1;               // RENAME: finds a light without a name
        bool directional = false;  // the added light
        double fovy = 45;          // of the added camera, in degrees
        int resolution[2] = {640, 480};
        Sensor sensor = Sensor::NONE;  // of the added site
        std::string name;          // ADD: the wanted one, which gets a number if it is used
        std::string new_name;      // RENAME
        std::string parent;        // the body of the site or the joint (ADD, RENAME), the joint of the actuator (ADD), or the new one (SET_PARENT,
                                   // also of a body)
        mjtGeom shape = mjGEOM_SPHERE;
        double size[3] = {0, 0, 0};  // SCALE: the factors, as in SceneBuilder::scale()
        float rgba[4] = {0, 0, 0, 1};
        mjtNum pos[3] = {0, 0, 0};  // in the frame of the parent
        mjtNum quat[4] = {1, 0, 0, 0};
        bool has_pose = false;      // SET_PARENT, DUPLICATE, EDIT, and the ADD of a mesh: pos and quat are its new pose, instead of the usual one
        // EDIT: what changes of an object with physics, and also its shape, size and rgba. mass is always its mass.
        bool new_shape = false, new_color = false, new_mass = false, new_friction = false, new_collisions = false,
             new_body = false;
        double mass = 0;  // also of SET_MASS: that of an object with several geometries, all together
        double friction = 0;
        bool collides = true;
        Movable body = Movable::FIXED;
        // SET_MATERIAL: of a body, of a geometry (type mjOBJ_GEOM) or of a site
        double metallic = 0;
        double roughness = 0.5;
        std::optional<SceneBuilder::MATERIAL> material;  // instead of the values
        // SET_TEXTURE: of the same ones. new_texture: the image is file (empty: without one). Otherwise, only repeat changes
        bool new_texture = false;
        mjtTextureRole map = mjTEXROLE_RGB;  // what file is: the image, its relief (NORMAL) or its roughness (ROUGHNESS)
        double repeat[2] = {1, 1};
        std::vector<std::string> materials;  // to undo them: the names of those that its geometries had, and colors
        // SET_COLOR: rgba, of these geometries of the body name (empty: all of them), or of the geometry name if its body has
        // no name. type is what is selected: the body, or one geometry (mjOBJ_GEOM).
        std::vector<int> geometries;
        std::vector<std::array<float, 4>> colors;  // to undo it, and the two above: those that all its geometries had
        // ADD_MODEL: its names start with name and "_". Its place is the first free one near pos, unless it has_pose.
        // An environment (see is_environment_file()) is at the origin, and replaces the floor and the lights of the scene.
        std::string file;
        std::shared_ptr<const RobotDescription> robot;  // instead of file
        std::vector<std::string> bodies;  // those that were added to the world
        // ADD_ASSET: which one (see SceneBuilder::add_asset()). It is placed as a model, except the floors, which
        // replace that of the scene
        std::string asset;
        // ADD of a mesh (shape mjGEOM_MESH), also of file: its scale, the point of the file that is its origin (in the units of
        // the file), and the box around it (m, from that point). It is placed as a model, on the ground.
        // The box is also that of an ADD_MODEL or an ADD_ASSET that has_pose, so that the camera shows all of it.
        double scale = 1;
        mjtNum origin[3] = {0, 0, 0};
        mjtNum low[3] = {0, 0, 0}, high[3] = {0, 0, 0};
        // SET_INTEGRATOR and SET_TIMESTEP: as Simulator::set_integrator() and set_timestep(), but they can be undone
        SceneBuilder::INTEGRATOR integrator = SceneBuilder::INTEGRATOR::IMPLICITFAST;
        double timestep = 0;
        LayerEdit layers;  // CHANGE_LAYERS
        // SET_PLUGIN_SETTING: as Simulator::set_plugin_setting()
        std::string plugin, setting;
        PluginValue value;
        // ADD of a joint, with its axis at pos, and EDIT_JOINT, which only changes what is new
        struct Joint
        {
            SceneBuilder::JOINT type = SceneBuilder::JOINT::HINGE;
            bool new_axis = false, new_limits = false, new_damping = false, new_friction = false, new_armature = false;
            mjtNum axis[3] = {0, 0, 1};  // in the frame of its body, as pos
            bool limited = false;
            double range[2] = {0, 0};  // rad or m
            double damping = 0, friction = 0, armature = 0;
        } joint;
        ActuatorGains actuator;  // ADD of an actuator, and EDIT_ACTUATOR
        // SET_HOME: where these joints are at the "home" keyframe
        std::vector<std::string> joints;
        std::vector<double> positions;
        struct Home
        {
            std::map<std::string, std::vector<double>> positions;  // of the joints
            std::map<std::string, double> commands;  // of the actuators
        };
        std::shared_ptr<const Home> home;  // to undo it: all of them, instead of joints and positions
        // ADD_GEOMETRY, EDIT_GEOMETRY and REMOVE_GEOMETRY: of the body name, its number is the only one of geometries. EDIT_GEOMETRY changes
        // its shape if new_shape, and its pose if has_pose.
        // ADD_CONNECTION: between the bodies parent and other_body, at the point pos of parent and origin of other_body if it has_pose, or
        // else where they are the closest. Its name is the wanted one
        std::string other_body;
    };

    /**
     * @brief The position given to a joint with its slider (Joints and Properties panels) in the last frame. While
     *        the slider is dragged, the joint is held at that position.
     */
    struct JointInput
    {
        bool moved = false;  // the slider moved joint to value (rad or m)
        bool end = false;    // the drag of the slider ended
        int joint = -1;
        mjtNum value = 0;
    };

    /**
     * @brief A harness edited in the Properties panel in the last frame.
     */
    struct HarnessInput
    {
        bool changed = false;
        Harness harness;
    };

    /**
     * @brief The intensity of the smoke, the flame or the laser whose slider is dragged, as set_smoke_intensity(), set_flame_intensity() and
     *        set_laser_intensity().
     */
    struct EffectInput
    {
        bool changed = false;
        std::string name;
        float intensity = 0;
    };

    /**
     * @brief A trail whose color, width or length was changed in the last frame.
     */
    struct TrajectoryInput
    {
        bool changed = false;
        Trajectory trajectory;
    };
    // The points of a trail of the GUI with that length (m), at most 2000: those of a long one are farther from each other
    static void trail_points(const float& length, int& max_points, double& min_distance);

    /**
     * @brief The direction given to the view with the navigation gizmo in the last frame (degrees).
     */
    struct CameraInput
    {
        bool changed = false;
        double azimuth = 0, elevation = 0;
    };

    /**
     * @param content_scale Scale of the contents of the window (e.g., 2 on a high-DPI display).
     * @param messages Those of the Messages panel, where the window writes too.
     */
    MujocoGui(const float& content_scale, MessageLog& messages, const FileHistory& file_history,
              const RobotLibrary& robots);
    // Needs the OpenGL context current in the calling thread if the GUI was drawn
    ~MujocoGui();
    MujocoGui(const MujocoGui&) = delete;
    MujocoGui& operator=(const MujocoGui&) = delete;

    // Main thread: window events (GLFW key codes and modifiers, screen coordinates)
    void on_mouse_button(const int& button, const bool& down, const int& glfw_mods);
    void on_mouse_move(const double& x, const double& y);
    void on_scroll(const double& dx, const double& dy);
    void on_key(const int& glfw_key, const int& glfw_mods, const bool& down);
    void on_char(const unsigned int& codepoint);
    void on_focus(const bool& focused);
    // Whether the GUI uses the mouse (it is over a panel), as of the last frame: the 3D view then
    // ignores it
    bool wants_mouse() const { return wants_mouse_; }
    // The button over the 3D view that is held, as of the last frame: the mouse then moves the camera (see mouse_move())
    VIEW_BUTTON held_view_button() const { return held_view_button_; }
    void on_view_drag(const int& action);  // the mouse moved the camera (mjtMouse)
    // Whether a body is selected: Ctrl + drag in the 3D view is then for the body, not the camera
    bool has_selection() const { return has_selection_; }
    Requests take_requests();
    std::vector<Call> take_calls();
    CaptureRequest take_capture_request();
    std::vector<SceneEdit> take_scene_edits();
    FileRequest take_file_request();
    void set_document(const Document& document);
    // The model was saved, or not: what was waiting for it (e.g., to open another one) goes on, or is dropped
    void file_saved(const bool& saved);
    void ask_to_quit();  // the window is being closed with changes that are not saved
    void open_file(const std::string& file);  // as File > Open
    void on_drop(const std::vector<std::string>& files);  // on the window of the editor: it opens the model, as File > Open
    // Shows a short text in the status bar for some seconds, and the details with the mouse over it. They are also kept in
    // the messages. Any thread.
    void show_message(const std::string& text, const std::string& details, const bool& is_error);
    // The cameras whose windows are open, and what they show, for the renderer of the cameras.
    // False if they did not change since the last call.
    bool take_camera_windows(std::map<std::string, CameraRenderer::Window>& windows);
    // The Library panel needs a ThumbnailRenderer, which only the main thread can create
    bool wants_thumbnails() const { return wants_thumbnails_; }

    // Viewer thread, with the OpenGL context current and the viewer lock held
    /**
     * @brief begin_frame clears the window and builds the GUI of a frame.
     * @return The rectangle of the 3D view, in pixels, for mjr_render().
     */
    mjrRect begin_frame(const Frame& frame);
    void render();  // draws the GUI over the 3D view

    // Viewer thread, with the viewer lock held: the selected body (-1: none)
    int selected_body() const { return selected_body_; }
    // Whether a camera, a light, a site, a measurement, a callout or a text is selected, which can have a layer
    bool has_selected_element() const
    {
        return !selected_measurement_.empty() || !selected_caption_.name.empty()
               || (object_.id >= 0 && (object_.type == mjOBJ_CAMERA || object_.type == mjOBJ_LIGHT || object_.type == mjOBJ_SITE));
    }
    // The selected body, or another object of the 3D view, for the outline of the view mode REALISTIC
    void selection(mjtObj& type, int& id, bool& with_children) const
    {
        type = selected_body_ > 0 ? mjOBJ_BODY : static_cast<mjtObj>(object_.type);
        id = selected_body_ > 0 ? selected_body_ : object_.id;
        with_children = type == mjOBJ_BODY && _selection_with_children();
    }
    // From the 3D view (the Scene panel reveals it), with the clicked point in the body frame
    void select_body(const int& body, const mjtNum local_point[3]);
    // The body ids changed (the scene was edited): new_id gives the new id of a body, or -1 if it is gone
    void update_body_ids(const std::function<int(const int&)>& new_id);
    void clear_selection();
    void clear_saved_state();
    void select_site(const mjModel* m, const int& site);  // from the 3D view
    void select_object(const mjModel* m, const mjtObj& type, const int& id);
    // An edit asked in the GUI was applied, to the object with that name: it is selected
    void scene_edited(const SceneEdit& edit, const std::string& name, const mjModel* m);
    void scene_edit_failed();
    void clear_profiler();  // another model was loaded
    void clear_plots();
    void deselect();
    bool& panel(const Simulator::PANEL& panel);  // whether it is shown
    void reset_panels();
    void show_help(const Simulator::HELP& topic);
    Simulator::HELP help() const { return help_; }
    // The assistant (PANEL::ASSISTANT)
    void next_tip();
    void close_tip() { assistant_.close(); }
    std::string tip() const { return show_assistant_ ? assistant_.tip().text : ""; }
    std::vector<std::string> take_seen_tips();  // main thread: those that it gave on its own, to keep them
    void read_library_folder(const std::string& folder);  // again, if it was already read
    void set_editor(const bool& flag);  // whether the Library panel is shown at first, and with reset_panels()
    // The Plots panel. The signals of the program are hidden instead of removed, since their samples keep coming.
    void add_plot(const mjModel* m, const PlotSource::Kind& kind, const int& object);
    void remove_plot(const std::string& name);
    void remove_plots();
    void set_plot_time(const int& seconds);
    void set_plots_frozen(const bool& frozen);
    // Writes in a file what the plots show, with all their samples. Empty if there is nothing
    std::function<void(const std::string&)> plots_to_save() const;
    // The samples of the plots since the last frame, and the names of those of the program
    void add_samples(const SignalBuffer::Samples& samples, const std::function<std::string(const int&)>& program_name);
    bool plots_changed() const { return plots_changed_; }
    // Finds the joints and the sensors of the plots again, by name, in the model (the scene was edited): the plots of
    // those that are gone are removed. Returns what must be sampled.
    std::vector<PlotSource> update_plots(const mjModel* m);
    void show_camera_window(const std::string& camera, const bool& show);
    void show_camera_depth(const std::string& camera, const bool& depth, const bool& controls);  // instead of the colors
    void set_camera_window_resolution(const std::string& camera, const int& width, const int& height);  // 0: that of the camera
    static std::size_t cameras_of(const Simulator::LAYOUT& layout);  // how many it shows
    void set_view_layout(const mjModel* m, const Simulator::LAYOUT& layout, const std::vector<std::string>& cameras);
    Simulator::LAYOUT view_layout() const { return layout_; }
    std::vector<std::string> view_layout_cameras(const mjModel* m) const;
    void close_camera_windows();
    void request_camera_windows();  // asks again for the images of the open windows
    int take_local_view();  // the branch, 0 to leave, or -1 for no action
    int take_scene_eye(SceneEyeAction& action);  // the body, 0 for all eyes, or -1 for no action
    bool take_pick(Pick& pick);         // the last click in the 3D view, if any
    bool is_measuring() const { return tool_ == Tool::MEASURE; }
    // The body that was clicked with the ruler, or -1, and the point, in its frame
    void pick_to_measure(const mjModel* m, const int& body, const mjtNum local_point[3]);
    bool take_measure_query(Pick& query);  // where the cursor is with the ruler, if it is over the 3D view. The answer is set_measure_target()
    void set_measure_target(const mjModel* m, const int& body, const int& geom);  // the body that a click would measure, or -1, and its geometry
    bool take_drop_query(DropQuery& query);  // of the last frame, if any. The answer is set_drop_place()
    void set_drop_place(const mjvCamera& cam, const mjtNum* pos);  // nullptr: there is no place for it there
    // The site that is drawn under a click, in front of a point (nullptr: none), or -1. mjv_select() ignores the sites
    static int pick_site(const mjModel* m, const mjData* d, const mjvOption& opt, const mjvScene& scn, const Pick& pick,
                         const mjtNum* point);
    const PerturbInput& perturb_input() const { return perturb_; }
    // The pose given to a body with the gizmo or the Pose fields of the Properties panel
    const GizmoInput& gizmo_input() const { return gizmo_; }
    // What is being dragged with the handles of Move, in the last frame
    const MovedElement& moved_element() const { return moved_element_; }
    const JointInput& joint_input() const { return joint_; }
    // The pose (in the frame of its body) and the shape given to a site, a camera or a light in the last frame, with the gizmo
    // or in the Properties panel
    const ElementValues& site_input() const { return site_; }
    // Sets the axis and the properties of an edit of a joint to those that it has in the model
    static void read_joint(const mjModel* m, const int& joint, SceneEdit& edit);
    // The shape and the pose of a geometry, as in SceneBuilder::set_geometry_shape() and set_geometry_pose()
    static void read_geometry(const mjModel* m, const int& geom, SceneEdit& edit);
    // Changes with each click, and each time that another field is edited: what changes in between is one change
    int interaction() const { return interaction_; }
    const HarnessInput& harness_input() const { return harness_; }
    const TrajectoryInput& trajectory_input() const { return trajectory_; }
    const EffectInput& smoke_input() const { return smoke_; }
    const EffectInput& flame_input() const { return flame_; }
    const EffectInput& laser_input() const { return laser_; }
    const CameraInput& camera_input() const { return camera_; }
    // Makes the geoms of the selected body and of its children glow, in the selection color (amber) (call it
    // after mjv_updateScene(), which makes the geoms of the frame)
    void highlight_selection(const mjModel* m, mjvScene& scn) const;

private:
    struct Event
    {
        enum class Type { MOUSE_BUTTON, MOUSE_MOVE, SCROLL, KEY, CHAR, FOCUS } type;
        int a = 0, b = 0;
        double x = 0, y = 0;
    };

    ImGuiContext* context_ = nullptr;
    ImPlotContext* plot_context_ = nullptr;
    bool renderer_initialized_ = false;
    float content_scale_ = 1;
    std::chrono::steady_clock::time_point last_frame_;

    // Events recorded by the main thread, given to ImGui by the viewer thread
    std::mutex events_mutex_;
    std::vector<Event> events_;
    std::atomic<bool> wants_mouse_{false};
    std::atomic<VIEW_BUTTON> held_view_button_{VIEW_BUTTON::NONE};
    float view_size_[2] = {4, 3};  // of the 3D view: its shape is that of the images of a camera added with it
    std::atomic<bool> view_rotated_{false}, view_moved_{false};  // the user already knows how: Cappy does not tell it
    std::atomic<bool> has_selection_{false};

    std::mutex requests_mutex_;
    Requests requests_;
    std::vector<Call> calls_;
    Simulator::SimulationState saved_state_;  // Simulation > Save state
    CaptureRequest capture_request_;
    std::vector<SceneEdit> scene_edits_;
    FileRequest file_request_;
    Document document_;
    bool quit_asked_ = false;
    std::vector<std::string> dropped_files_;
    std::string file_to_open_;  // open_file()
    enum class SaveResult { NONE, SAVED, FAILED } save_result_ = SaveResult::NONE;
    struct Message
    {
        std::string text, details;
        bool is_error = false;
        std::chrono::steady_clock::time_point time;
    };
    Message message_;
    bool capture_only_view_ = false;  // viewer thread only

    // The dialogs of the File menu (viewer thread only)
    struct FileDialog
    {
        struct Entry
        {
            std::string name, path;
            bool is_folder;
            std::time_t time;  // of its last change (0: unknown)
            std::uintmax_t size;
        };
        struct Place
        {
            std::string name, folder;  // an empty folder: the recent files
            int icon;
        };
        FileRequest::Action action = FileRequest::Action::NONE;  // OPEN, SAVE, or NONE: closed
        std::string folder;
        bool recent = false;  // it shows the recent files, instead of the folder
        std::vector<Entry> entries;
        std::vector<std::size_t> shown;  // those that the search finds, in order
        bool shown_changed = true;
        std::string selected;  // its path
        bool scroll_to_selected = false;
        std::vector<Place> places;
        std::vector<std::string> back, forward;  // folders (empty: the recent files)
        bool type_folder = false;  // the path is written, instead of its parts
        char folder_text[1024] = "";
        char search[128] = "";
        char name[256] = "";
        std::string error;
        std::string replace;  // the existing file that it asks to replace
        bool making_folder = false;  // the window to write the name of a new folder is open
        char new_folder[256] = "";
        std::string new_folder_error;
        bool open_popup = false;
        bool focus_name = false, focus_new_folder = false, focus_folder = false, focus_search = false;
    };
    FileDialog file_dialog_;
    SceneEdit texture_edit_;  // the one that waits for the image chosen in the dialog
    SceneEdit setting_edit_;  // the same, for the file of a setting of a plugin
    std::vector<std::string> setting_extensions_;  // of those files (empty: all)
    // The window to add a model or a mesh to the scene (Add > Robot or model, Add > Mesh, or a file dropped on the editor)
    struct ModelToAdd
    {
        std::string file;
        char name[64] = "";
        bool is_mesh = false;
        int unit = 0;  // of the mesh
        mjtNum low[3] = {0, 0, 0}, high[3] = {0, 0, 0};  // the box around the mesh, in the units of the file
        bool dropped = false;  // it can also be opened
        bool open_popup = false;
    };
    ModelToAdd model_to_add_;
    std::vector<std::string> recent_files_;  // of the menu, while it is open
    bool clicked_ = false;  // in the last frame
    int interaction_ = 0;
    unsigned int active_item_ = 0;  // of ImGui
    FileRequest::Action pending_ = FileRequest::Action::NONE;  // what waits for the answer about the changes, or for the file
    std::string pending_file_;  // the one to open (empty: a dialog asks for it)
    bool ask_changes_ = false;
    bool save_asked_ = false;  // after that answer
    bool is_editor_ = false;   // of document_
    bool pending_after_save_ = false;

    // State of the panels (viewer thread only)
    int selected_body_ = -1;
    SceneExpansion scene_expansion_;
    bool _selection_with_children() const
    {
        return scene_expansion_.with_children(selected_body_, object_.type == mjOBJ_JOINT && object_.id >= 0);
    }
    // An object of the Scene panel that is not a body: a joint (selected_body_ is then the body that it moves), or a
    // site, a camera, a light, a sensor or a geometry (then no body is selected)
    struct Object
    {
        int type = 0;      // mjtObj (0: none)
        int id = -1;
        std::string name;  // finds it again after an edit of the scene
    };
    Object object_;
    std::string selected_measurement_;  // its name, or none. Then nothing else is selected
    std::string new_measurement_;       // it was just added with the ruler: it is selected as soon as it exists
    CaptionId selected_caption_;        // the same, for a callout or a text on the screen
    CaptionId new_caption_;             // the same
    CaptionId font_of_;                 // that whose font is being chosen in the dialog
    std::vector<CaptionId> caption_ids_;  // of the last frame
    char caption_text_[1001] = "";      // of the selected one, while it is edited
    bool focus_caption_text_ = false;   // to write over that of a new one
    CaptionId dragged_caption_;         // with the mouse, in the 3D view
    float caption_grab_[2] = {0, 0};    // from the mouse to the middle of its text, in pixels
    bool caption_moved_ = false;        // the mouse moved enough: it is not a click
    std::set<std::pair<int, std::string>> added_;  // the sites and the bodies added in the GUI
    ElementValues site_;
    bool site_in_body_ = true;     // its Pose fields are relative to its body, instead of the world
    char edited_name_[128] = "";     // while it is edited
    std::pair<int, std::string> edited_name_of_{0, ""};  // the type and the name of its object
    // The properties of an object with physics while they are edited. The scene is changed when the mouse is released.
    struct ObjectDraft
    {
        SceneEdit edit;
        bool changed = false;  // since the last request
        bool sent = false;     // the main thread is changing the scene
    };
    ObjectDraft draft_;
    int local_view_ = -1;
    int scene_eye_ = -1;
    SceneEyeAction scene_eye_action_ = SceneEyeAction::BODY;
    int search_row_ = 0;               // alternating rows in the search results of the Scene panel
    bool reveal_selection_ = false;     // open the tree of the Scene panel at the selection
    bool reveal_after_search_ = false;  // it was selected in the results of a search, or with a shortcut
    bool click_in_view_ = false;     // the left button was pressed in the 3D view
    bool pick_requested_ = false;
    Pick pick_;
    mjtNum picked_point_[3] = {0, 0, 0};  // the clicked point of picked_body_, in its frame
    int picked_body_ = -1;
    PerturbInput perturb_;
    int perturb_button_ = -1;  // the button that drags the body (-1: none)

    // Gizmo (ImGuizmo) and navigation gizmo (ImOGuizmo), in the 3D view
    enum class Tool { SELECT, MOVE, ROTATE, SCALE, MEASURE };
    Tool tool_ = Tool::MOVE;
    Simulator::BODY_SCOPE _measurement_scope(const mjModel* m, int body) const;
    Simulator::BODY_SCOPE measured_scope_ = Simulator::BODY_SCOPE::BODY;
    std::string measured_body_;                  // the first one that was clicked with the ruler, or none
    mjtNum measured_point_[3] = {0, 0, 0};       // where, in its frame
    struct MeasureTarget  // what is under the cursor with the ruler
    {
        bool ask = false;    // take_measure_query()
        Pick pick;
        bool known = false;  // the rest is the answer, for the cursor of the last frame
        int body = -1;
        std::string name;    // of the body
        std::string geometry;  // of the world, e.g., the floor
    };
    MeasureTarget measure_target_;
    std::vector<std::string> measurement_names_;  // of the last frame
    bool gizmo_local_ = false;     // the axes of the body, instead of the world's
    bool show_navigation_ = true;
    double slow_since_ = -1;  // when the simulation fell behind real time, for the status bar
    bool show_tools_ = true, show_view_modes_ = true, show_menu_bar_ = true, show_status_bar_ = true;
    bool navigation_pressed_ = false;  // the left button was pressed on the navigation gizmo
    bool gizmo_dragging_ = false;
    int gizmo_body_ = -1;          // the body being dragged
    bool joint_dragging_ = false;  // the axis of the selected joint, with the gizmo
    bool geometry_dragging_ = false;  // the selected geometry, with the gizmo
    std::string robot_to_save_;  // the body of the dialog to save a robot
    mjtNum joint_quat_[4] = {1, 0, 0, 0};  // the axes of that gizmo, in the world: z is that of the joint
    bool gizmo_hovered_ = false;   // the gizmos or the toolbar take the mouse
    GizmoInput gizmo_;
    MovedElement moved_element_;
    struct Turn  // the drag of a ring of Rotate
    {
        bool active = false;
        mjtNum start[4] = {1, 0, 0, 0};  // the orientation when it started
        mjtNum axis[3] = {0, 0, 0};      // in the world. Zero until the mouse moves
        TurnSteps steps;
    };
    Turn turn_;
    bool _manipulate(const float view[16], const float projection[16], mjtNum pos[3], mjtNum quat[4]);
    void _move_guide_label(const Frame& frame, const float view_rect[4], const float view[16], const float projection[16]);

    // The Pose fields of the Properties panel: the values shown for transform_body_, kept while
    // they are edited. The Euler angles are only computed again when the orientation of the body
    // changes otherwise (several angles give the same orientation: editing one must not flip the
    // others).
    bool euler_rotation_ = true;      // Euler XYZ angles in degrees, or a quaternion
    int transform_type_ = mjOBJ_BODY;  // or a site, whose id is then transform_body_
    int transform_body_ = -1;
    mjtNum transform_pos_[3] = {0, 0, 0};
    mjtNum transform_euler_[3] = {0, 0, 0};
    mjtNum transform_quat_[4] = {1, 0, 0, 0};
    mjtNum transform_dir_[3] = {0, 0, -1};  // of a light
    mjtNum transform_shown_quat_[4] = {1, 0, 0, 0};  // the orientation the fields show
    bool transform_editing_ = false;  // a field is being edited
    bool transform_holding_ = false;  // an edit holds the body

    // The joint sliders of the Joints panel
    JointInput joint_;
    int joint_holding_ = -1;  // the joint held by its slider (-1: none)
    bool joint_dragged_ = false;  // that slider is being dragged, in this frame
    // The harness edited in the Properties panel
    HarnessInput harness_;

    CameraInput camera_;
    // The trail changed in the Properties panel
    TrajectoryInput trajectory_;
    EffectInput smoke_, flame_, laser_;
    int trails_added_ = 0;  // each new trail has the next color
    bool show_scene_ = true;
    bool show_properties_ = true;
    bool show_joints_ = true;
    bool show_sensors_ = true;
    bool show_visualization_ = true;
    bool show_profiler_ = true;
    bool show_physics_ = false;
    bool show_plugins_ = true;  // while a plugin has something in the panel
    // The setting that is being dragged or written in the Plugins panel. It changes when that ends
    struct EditedSetting
    {
        std::string plugin, setting;
        PluginValue value;
    };
    std::optional<EditedSetting> edited_setting_;
    bool show_layers_ = false;
    int layers_frames_ = 0;  // since it was opened, up to those in which it is put in front of the panels with which it shares its place
    // The popup of the Layers or the Properties panel that asks for the name of a new layer
    struct NewLayer
    {
        bool open = false;  // in the next frame
        char name[128] = "";
        std::optional<LayerElement> element;  // which goes to it
        bool in_properties = false;
    };
    NewLayer new_layer_;
    std::optional<LayerElement> dragged_element_;  // the last one that was dragged in the Layers panel
    std::optional<double> edited_timestep_;  // in ms, while it is edited in the Physics panel
    bool show_about_ = false;
    Simulator::HELP help_ = Simulator::HELP::NONE;  // what the help window explains
    bool help_in_front_ = false;                    // in the next frame

    // The assistant
    bool show_assistant_ = false;
    Assistant assistant_;
    bool assistant_read_ = false;          // the mouse is over what it says
    double last_input_ = 0;                // of the mouse or the keyboard (ImGui::GetTime())
    double last_near_assistant_ = 0;       // the last time that the mouse was near it, or over what it says
    long assistant_message_ = 0;           // the last one of messages_ that it read
    std::optional<std::vector<std::string>> assistant_folders_;  // of the library, when the next two were found
    bool has_menagerie_ = false;
    bool has_more_assets_ = false;
    int assistant_image_ = -1;             // in the texture of the fonts, as logo_
    std::vector<std::string> seen_tips_;   // see take_seen_tips() (requests_mutex_)

    // The Library panel
    struct LibraryItem
    {
        std::string object;              // of SceneBuilder::get_asset_names(), the path of a model, or "robot:" and its id
        std::string label;
        std::string description;
        int category = 0;                // in LIBRARY_CATEGORIES
        std::string folder;              // of the library, for a model (empty: it is an asset)
        std::vector<std::string> files;  // of a model: it and its variants
        std::shared_ptr<const RobotDescription> robot;  // of the program (Simulator::add_library_robot())
    };
    struct LibraryImage
    {
        unsigned int texture = 0;  // of OpenGL (0: it could not be rendered)
        double low[3] = {0, 0, 0}, high[3] = {0, 0, 0};
    };
    struct LibraryDrag  // to the 3D view
    {
        std::string object;  // empty: nothing is dragged
        std::string label, file;
        bool on_view = false, dropped = false;
        Pick pick;
        bool has_box = false;
        mjtNum low[3] = {0, 0, 0}, high[3] = {0, 0, 0};
        bool ask = false;     // take_drop_query()
        bool placed = false;  // pos is where it would be
        mjtNum pos[3] = {0, 0, 0};
    };
    LibraryDrag library_drag_;
    struct LibrarySource  // a folder (Simulator::add_library_folder())
    {
        std::string folder, name;
        std::string error;
        std::atomic<bool> stop{false};
        std::future<std::vector<LibraryModel>> models;  // while it is being read, in another thread
        ~LibrarySource() { stop = true; }               // and then it waits for that thread
    };
    std::vector<LibraryItem> library_;  // filled when the panel is shown
    std::map<std::string, LibraryImage> library_images_;   // of the objects
    std::map<std::string, ModelDetails> library_details_;  // of the files
    std::list<LibrarySource> library_sources_;
    std::set<std::string> library_reads_;  // the folders to read again (requests_mutex_)
    std::string library_folder_;           // the one that is shown (empty: library_category_)
    std::string library_new_folder_;       // the one chosen in the dialog, which is shown when it is added
    bool show_library_ = false;
    bool editor_panels_ = false;  // an editor shows the Library and Physics panels from the start
    bool library_in_front_ = false;     // it was already put in front of the panels with which it shares its place
    std::atomic<bool> wants_thumbnails_{false};
    int library_category_ = 0;
    std::string library_selection_;  // the object
    std::string library_variant_;    // the file of the selected model
    bool library_studio_ = true;
    char library_search_[128] = "";

    // The Profiler panel: a point each PROFILER_PERIOD seconds with steps, for the last PROFILER_TIME
    // seconds. The time does not advance without steps (e.g., paused).
    struct ProfilerPoint
    {
        double time = 0;  // s
        StepTimes times;
        int contacts = 0, constraints = 0, solver_iterations = 0;
    };
    static constexpr double PROFILER_PERIOD = 0.1;
    static constexpr double PROFILER_TIME = 10;
    std::deque<ProfilerPoint> profiler_points_;
    ProfilerPoint profiler_next_;  // being filled
    std::chrono::steady_clock::time_point profiler_last_update_;

    // The Plots panel: the signals chosen in the GUI, and those of the program
    struct Plot
    {
        bool of_program = false;
        PlotSource source;  // only its id, if it is of the program
        std::string name;   // of the joint, the sensor or the signal of the program
        bool shown = true;  // those of the program can be hidden, and shown again
        SignalHistory history;
        SignalHistory frozen;  // a copy of the history when the plots were frozen
    };
    std::vector<Plot> plots_;
    int plots_added_ = 0;  // gives the ids
    bool plots_changed_ = false;  // the signals to sample
    // The Messages panel (viewer thread only)
    MessageLog& messages_;
    const FileHistory& file_history_;
    const RobotLibrary& robots_;  // of the Library panel
    int robots_version_ = -1;     // of those that it shows
    bool robots_with_images_ = false;  // the ThumbnailRenderer has them
    std::vector<MessageLog::Entry> entries_;  // a copy, made when they change
    long messages_version_ = 0;
    long seen_message_ = 0;       // the last one that was in the panel
    bool show_messages_ = true;
    bool open_messages_ = false;  // to put the panel in front of others
    std::array<bool, 3> show_message_types_{true, true, true};
    bool show_plots_ = false;     // it is opened with the first plot
    bool plots_frozen_ = false;
    int plot_seconds_ = 10;       // shown while they are not frozen
    double plot_time_[2] = {0, 10};  // the times shown (s), the same in all of them
    double plot_hover_ = -1;         // the time under the mouse, marked in all of them (if it is one of those shown)
    double plot_next_hover_ = 0;     // that of this frame, for the next one

    // The windows of the cameras, by the name of the camera
    struct CameraWindow
    {
        bool open = false;
        bool depth = false;           // it shows the depth, instead of the colors
        bool controls = true;         // below the image. Otherwise, they are over it while the mouse is over the window
        bool controls_in_use = false;  // their list is open
        bool placed_by_user = false;  // moved, resized or docked: otherwise, it stays in its corner of the 3D view
        unsigned int texture = 0;     // of OpenGL (0: no image yet)
        int width = 0, height = 0;    // of the image
        std::uint64_t count = 0;      // of the image in the texture
        bool texture_has_depth = false;
        std::vector<float> distances;  // of the image, if it shows the depth
        float nearest = 0, farthest = 0;  // the distances in white and in black
    };
    std::map<std::string, CameraWindow> camera_windows_;
    // The other views of set_view_layout(), from left to right and from top to bottom
    struct ViewCell
    {
        std::string camera;  // it may not be in the scene anymore
        int frames_without_camera = 0;  // since it was removed: an undo gives it back, and its new name comes a moment later
        bool wanted = false;  // the next camera is for it
        CameraWindow view;
    };
    std::vector<ViewCell> view_cells_;
    Simulator::LAYOUT layout_ = Simulator::LAYOUT::SINGLE;
    float view_shares_[2] = {0.5f, 0.5f};  // of the first column and of the first row
    std::vector<unsigned int> unused_textures_;  // to delete in the next frame, with the OpenGL context
    std::map<std::string, std::array<int, 2>> camera_sizes_;  // the resolutions that were chosen, also of closed windows
    bool camera_windows_moved_ = false;  // Reset layout: back to their corner
    std::mutex camera_requests_mutex_;
    std::map<std::string, CameraRenderer::Window> camera_requests_;  // see take_camera_windows()
    bool camera_requests_changed_ = false;

    int logo_ = -1;  // the logo of the About window, in the texture of the fonts (-1: not there yet)
    bool reset_layout_ = true;
    unsigned int library_node_ = 0;  // the place of the library in the layout, while its height follows that of the window
    float library_height_ = 0;       // the one that it was given
    char filter_[128] = "";
    // What the Scene panel shows, besides the bodies
    bool show_tree_joints_ = true, show_tree_sites_ = true, show_tree_cameras_ = true, show_tree_lights_ = true;
    bool show_tree_sensors_ = true, show_tree_geoms_ = false;  // geoms: those of the bodies
    bool show_tree_measurements_ = true;
    bool show_tree_captions_ = true;

    void _push(const Event& event);
    void _process_events();
    void _apply_style();
    void _request(const Requests& request);
    void _call(std::function<void(Simulator&)> run, const std::string& error = "The action failed");
    void _undo();
    void _redo();
    void _save_state();
    void _restore_state();
    Simulator::SimulationState _saved_state();
    void _request_capture(const CaptureRequest::Action& action,
                          const std::function<void(const std::string&)>& save = nullptr);

    void _menu_bar(const Frame& frame);
    Document _document();
    void _file_menu(const Frame& frame);
    void _file_shortcuts(const Frame& frame);
    // NEW, OPEN or QUIT, after asking what to do with the changes that are not saved
    void _leave_model(const FileRequest::Action& action, const std::string& file = "");
    void _open_dropped(const std::vector<std::string>& files, const bool& replaying);
    void _ask_to_add(const std::string& file, const bool& dropped);
    void _add_model_window(const Frame& frame);
    void _continue_pending();
    void _save(const Frame& frame, const bool& as);
    void _open_file_dialog(const FileRequest::Action& action, const std::string& folder, const std::string& name);
    void _recent_menu();
    void _plugins_menu();
    void _load_plugin(const std::string& file);
    std::vector<std::string> recent_plugins_;  // of the menu: those that exist
    void _file_dialog();
    bool _is_in_dialog(const std::filesystem::path& file) const;
    void _new_folder(const bool& open, std::optional<std::string>& go_to);
    std::string _folder_bar(const float& width);
    void _type_folder();
    void _file_places(std::optional<std::string>& go_to);
    const FileDialog::Entry* _file_table(const float& height);
    void _select_file(const FileDialog::Entry& entry);
    bool _read_folder(const std::string& folder);
    bool _read_recent();
    void _folder_changed();
    void _go_to(const std::string& folder);
    void _go_back(const bool& forward);
    void _request_file(const FileRequest::Action& action, const std::string& file = "");
    void _file_windows(const Frame& frame);
    void _status_bar(const Frame& frame);
    void _replay_bar(const Frame& frame, const float view_rect[4]);
    void _set_replay_time(const double& time);
    double replay_drag_ = 0;       // where the slider of the replay bar is while it is dragged
    bool replay_dragged_ = false;
    void _dock_layout(const unsigned int& dockspace_id);
    void _fit_library();
    void _scene_panel(const Frame& frame);
    void _select(const mjModel* m, const int& type, const int& id);  // in a panel
    void _scene_row();  // alternating background of the next row
    // A row of the Scene panel, with its icon and its menu. Returns whether its children are shown
    bool _scene_node(const Frame& frame, const int& type, const int& id, const bool& has_children, const bool& open,
                     const char* root = nullptr);
    void _scene_tree(const Frame& frame);
    void _update_object(const mjModel* m);
    void _properties_panel(const Frame& frame);
    void _object_properties(const Frame& frame);
    // Those of a site, a camera or a light, which can be moved
    void _site_properties(const Frame& frame, const int& type, const int& i);
    // The Pose fields. Returns whether new_pos and new_quat have a new pose
    bool _pose_fields(const int& type, const int& id, const mjtNum pos[3], const mjtNum quat[4], const bool& editable,
                      mjtNum new_pos[3], mjtNum new_quat[4]);
    // The same for a light, with its direction
    bool _light_pose_fields(const int& id, const mjtNum pos[3], const mjtNum dir[3], const bool& editable,
                            mjtNum new_pos[3], mjtNum new_quat[4]);
    void _light_properties(const mjModel* m, const int& i);
    // The field to rename an object, on the body with name body_name
    void _name_field(const int& type, const char* name, const char* body_name);
    void _selection_actions(const mjModel* m, const bool& duplicate, const bool& remove);
    void _object_section(const mjModel* m, const int& body);
    bool _can_move_body(const mjModel* m, const int& body) const;
    void _set_home(const mjModel* m, const State& state);
    bool _can_set_material(const mjModel* m, const int& type, const int& id) const;
    void _material_section(const Frame& frame, const int& type, const int& id);
    void _texture_rows(const mjModel* m, const int& type, const int& id);
    bool _can_set_color(const mjModel* m, const int& type, const int& id) const;
    void _color_rows(const mjModel* m, const int& type, const int& id);
    void _finish_object_edit();
    void _request_edit(const SceneEdit& edit);
    int _body_to_add(const mjModel* m) const;
    int _joint_to_add(const mjModel* m) const;
    bool _is_fixed_by_joint(const mjModel* m, const int& body) const;
    void _help_item(const Simulator::HELP& topic);
    void _add_site_menu(const mjModel* m, const mjvCamera& cam, const int& body);
    void _add_sensor_menu(const Frame& frame, const int& body);
    void _add_camera_of_view(const Frame& frame);
    void _add_light_menu(const Frame& frame, const int& body);
    void _add_joint_menu(const mjModel* m, const int& body);
    void _add_actuator_menu(const mjModel* m, const int& joint);
    void _add_geometry_menu(const mjModel* m, const int& body);
    void _add_connection_menu(const mjModel* m, const int& body);
    bool _can_edit_geometry(const mjModel* m, const int& geom) const;
    SceneEdit _geometry_edit(const mjModel* m, const int& geom) const;
    void _geometry_gizmo(const Frame& frame, const float view[16], const float projection[16]);
    void _geometry_section(const mjModel* m, const int& geom);
    void _connection_section(const Frame& frame, const int& site);
    void _save_robot(const mjModel* m, const int& body);
    void _move_to_body(const mjModel* m, const int& body, const int& parent);
    SceneEdit _joint_edit(const mjModel* m, const int& joint) const;
    void _joint_gizmo(const Frame& frame, const float view[16], const float projection[16]);
    void _joint_section(const mjModel* m, const int& joint);
    void _actuator_section(const mjModel* m, const int& actuator);
    void _add_asset_menu(const mjvCamera& cam, const bool& environments = false);  // or all but them
    void _add_asset(const mjvCamera& cam, const std::string& asset, const mjtNum* pos = nullptr);
    void _add_object_menu(const mjvCamera& cam);
    bool _was_added(const mjModel* m, const int& type, const int& id) const;
    void _remove_selection(const mjModel* m);
    static bool _can_duplicate(const mjModel* m, const int& type, const int& id);
    void _duplicate_selection(const mjModel* m);
    /// Of a color, with all its edges or only with its corners. What is behind the object is fainter
    void _draw_box(const Frame& frame, const OrientedBox& box, const unsigned int& rgb, const bool& only_corners, const float view_rect[4],
                   const float view[16], const float projection[16]) const;
    void _selection_box(const Frame& frame, const float view_rect[4], const float view[16], const float projection[16]);
    void _measurement_outline(const Frame& frame, const float view_rect[4], const float view[16], const float projection[16]);
    SelectionBox selection_box_;
    std::optional<OrientedBox> unscaled_box_;  // the last one of the selected body before it is scaled with the gizmo, if it has one
    // While the gizmo scales a body or a site: a body changes when it is released (see _finish_object_edit()), and a site at once
    bool scaling_ = false;
    bool scale_changed_ = false;  // the handle is not where the drag started
    std::string scaled_name_;
    int scale_handle_ = -1;
    float scale_mouse_[2] = {0, 0}, scale_drag_[2] = {1, 0};  // where the drag started, and what doubles the size
    mjtNum scaled_site_size_[3] = {0, 0, 0};  // that of the site at the start
    mjtNum scale_pos_[3] = {0, 0, 0}, scale_mat_[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};  // the axes of the scaled body in the world
    // Whether a body is being scaled, which is only drawn yet. mat: the change of its points from scale_pos_, in the world
    bool _is_scaled(const mjModel* m, const int& body, mjtNum mat[9]) const;
    void _scale_gizmo(const Frame& frame, const float view_rect[4], const float view[16], const float projection[16]);
    void _selection_mark(const Frame& frame, const float view_rect[4], const float view[16], const float projection[16]);
    void _object_overlay(const Frame& frame, const float view_rect[4], const float view[16], const float projection[16]);
    void _joints_panel(const Frame& frame);
    void _joint_slider(const mjModel* m, const int& j, const mjtNum& q);
    void _finish_joint_slider();
    void _sensors_section(const mjModel* m, const State& s, const int& type, const int& id);
    void _sensors_panel(const Frame& frame);
    void _visualization_panel(const Frame& frame);
    void _update_profiler(const State& state);
    void _profiler_panel(const Frame& frame);
    void _physics_panel(const Frame& frame);
    void _plugins_panel();
    void _plugin_items(const LoadedPlugin& plugin, const float& label_width);
    void _plugin_drawing(const PluginItem& item);
    void _setting_row(const std::string& plugin, const PluginSetting& setting, const float& label_width);
    void _layers_panel(const Frame& frame);
    void _layer_row(const mjModel* m, const LayerList& list, const LayerElement& element, const bool& visible);
    void _new_layer_popup(const LayerList& list, const bool& in_properties);
    void _element_layer(const LayerList& list, const Simulator::LAYER_ELEMENT& type, const char* name);
    void _edit_layers(const LayerEdit::Action& action, const std::string& layer, const LayerElement* element = nullptr);
    void _joint_plot_menu(const mjModel* m, const int& joint);
    void _plots_panel(const Frame& frame);
    void _messages_panel();
    void _library_panel(const Frame& frame);
    void _library_grid(const Frame& frame, const bool& with_tooltips);
    void _library_places(const bool& in_a_list);
    void _library_folder_menu(const std::string& folder);
    void _library_details(const Frame& frame);
    void _update_library(ThumbnailRenderer* thumbnails);
    void _update_library_folders(ThumbnailRenderer* thumbnails);
    void _update_library_robots(ThumbnailRenderer* thumbnails);
    void _add_library_item(const mjvCamera& cam, const LibraryItem& item, const std::string& file = "",
                           const mjtNum* pos = nullptr);
    void _library_drag_source(const Frame& frame, const LibraryItem& item);
    void _update_library_drag(const Frame& frame, const float view_rect[4]);
    void _drop_overlay(const float view_rect[4], const float view[16], const float projection[16]);
    void _unread_messages();
    void _plots_bar(const Frame& frame);
    void _add_plot_menu(const mjModel* m);
    // Draws a plot, and returns whether it was closed. Sets hovered if the mouse is over it.
    bool _draw_plot(const mjModel* m, const Plot& plot, const float& width, const float& height, bool& hovered);
    void _profiler_chart(const float& height, const double& mean);
    void _about_window();
    void _help_window(const mjModel* m);
    // Puts an image in the texture of the fonts the first time (id is then -1), and draws a part of it, in pixels
    void _draw_embedded(int& id, const unsigned char* pixels, const int& width, const int& height, const float part[4],
                        const float corner[2], const float size[2]);
    void _draw_logo(const float& size);
    void _draw_cappy(const Simulator::CAPPY& cappy, const float corner[2], const float size[2]);
    void _update_assistant(const Frame& frame);
    void _assistant(const Frame& frame, const float view_rect[4]);
    void _camera_windows(const Frame& frame, const float view_rect[4]);
    void _camera_image(const Frame& frame, const std::string& name, CameraWindow& window, const std::function<bool()>& header = {});
    void _show_camera(ViewCell& cell, const std::string& camera);
    void _fill_cells(const mjModel* m);
    void _view_cells(const Frame& frame, float view_rect[4]);
    void _view_cell(const Frame& frame, ViewCell& cell);
    void _camera_window_size(const Frame& frame, const std::string& name, int& width, int& height) const;
    void _camera_controls(const Frame& frame, const std::string& name, CameraWindow& window);
    void _camera_window(const Frame& frame, const std::string& name, CameraWindow& window, const float corner[2],
                        const float default_size[2]);
    void _update_camera_texture(CameraWindow& window, const CameraRenderer& cameras, const std::string& name);
    void _shortcuts(const Frame& frame);
    void _pose_section(const Frame& frame, const int& body);
    void _harness_section(const Harness& harness);
    void _trails_section(const Frame& frame, const int& body);
    void _trajectories_section(const Frame& frame);
    void _effects_section(const char* title, const std::vector<Effect>& effects, const char* tooltip,
                          void (Simulator::*set_enabled)(const std::string&, const bool&), EffectInput* input);
    void _add_text_menu(const Frame& frame);
    void _add_callout(const Frame& frame, const int& type, const int& id);
    void _add_screen_text(const Frame& frame);
    void _select_caption(const CaptionId& id);
    void _update_caption(const Frame& frame);
    void _caption_nodes(const Frame& frame);
    void _caption_properties(const Frame& frame, const Caption& caption);
    void _caption_font(const Caption& caption);
    void _drag_caption(const Frame& frame, const float view_rect[4]);
    void _remove_caption(const CaptionId& id);
    void _show_caption(const CaptionId& id, const bool& flag);
    template<typename T>
    void _set_caption(const CaptionId& id, void (Simulator::*of_callout)(const std::string&, const T&),
                      void (Simulator::*of_text)(const std::string&, const T&), const T& value);
    void _measurements_section(const Frame& frame);
    void _measurement_type(const Measurement& measurement);
    void _select_measurement(const std::string& name);
    void _update_measurement(const Frame& frame);
    void _measurement_nodes(const Frame& frame);
    void _measurement_properties(const Frame& frame, const Measurement& measurement);
    void _measure_overlay(const Frame& frame, const float view_rect[4], const float view[16], const float projection[16]);
    void _choose_tool(const Tool& tool);
    void _viewport_overlay(const Frame& frame, const float view_rect[4]);
    void _credit(const float view_rect[4]) const;
    void _viewport_toolbar(const Frame& frame, const float view_rect[4]);
    void _fit_view(const mjModel* m);  // to the selection, or to the whole scene
    bool _has_fit_target(const mjModel* m) const;
    void _view_mode_toolbar(const Frame& frame, const float view_rect[4]);
    void _navigation_buttons(const Frame& frame, const float view_rect[4]);
    void _camera_button(const Frame& frame, const float& size);
};

}
