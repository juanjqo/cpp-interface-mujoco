/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage

The mouse and scroll callbacks are adapted from MuJoCo's sample/basic.cc,
Copyright 2021 DeepMind Technologies Limited, licensed under the Apache License, Version 2.0.
*/

#include <chrono>
#include <mujoco_stage/Simulator.h>
#include "SceneBuilderImpl.h"
#include "BodyLayers.h"
#include "SceneDrawings.h"
#include "JointWires.h"
#include "LightWires.h"
#include "SensorWires.h"
#include "Cameras.h"
#include "Capture.h"
#include "Filament.h"
#include "CenterOfMass.h"
#include "MarkerSize.h"
#include "Contacts.h"
#include "ContextUse.h"
#include "Distance.h"
#include "ElementValues.h"
#include "Signals.h"
#include "Cursors.h"
#include "SiteFrames.h"
#include "ViewDrag.h"
#include "WorldAxes.h"
#include "FileHistory.h"
#include "FitView.h"
#include "LibraryFolder.h"
#include "Messages.h"
#include "ModelLock.h"
#include "NearPlane.h"
#include "Particles.h"
#include "Placement.h"
#include "MujocoPlugins.h"
#include "PluginFile.h"
#include "PluginList.h"
#include "Preview.h"
#include "Recording.h"
#include "RobotLibrary.h"
#include "ScaleObject.h"
#include "SupportPolygon.h"
#include "ViewMode.h"
#include "Logo.h"
#include "Gui.h"
#include "Thumbnails.h"
#include <set>
#include <unordered_map>
#include <mutex>
#include <optional>
#include <algorithm>
#include <array>
#include <atomic>
#include <condition_variable>
#include <cstring>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <limits>
#include <iostream>
#include <map>
#include <thread>
#include <tuple>
#include "mujoco/mujoco.h"
#include "GLFW/glfw3.h"
#include <marinholab/sas/core/sas_clock.hpp>
#include <marinholab/sas/core/sas_thread_manager.hpp>


[[maybe_unused]] static void glfw_error_callback(int error, const char* description)
{
    fprintf(stderr, "GLFW Error %d: %s\n", error, description);
}


namespace mujoco_stage
{

using namespace DQ_robotics;
using namespace Eigen;

// The implementation details are not part of the documentation
/// @cond IMPLEMENTATION

namespace
{
/**
 * @brief rotation_from_mujoco returns the unit quaternion of a MuJoCo quaternion (w, x, y, z).
 */
DQ rotation_from_mujoco(const mjtNum quat[4])
{
    mjtNum r[4];
    mju_copy4(r, quat);
    mju_normalize4(r);
    return DQ(r[0], r[1], r[2], r[3]);
}

/**
 * @brief pose_from_mujoco returns the pose (a unit dual quaternion) of a MuJoCo position and
 *        quaternion (w, x, y, z).
 *
 * It was implemented with the operations of DQ Robotics:
 *     DQ r = DQ(quat[0], quat[1], quat[2], quat[3]).normalize();
 *     DQ p = pos[0]*i_ + pos[1]*j_ + pos[2]*k_;
 *     return r + 0.5*E_*p*r;
 * Now the 8 coefficients are computed directly, to be faster: about 0.3 us instead of 45 us per
 * getter, with the same result. Each operation above works with a whole dual quaternion (e.g.,
 * normalize() takes about 30 us), and the getters are called in control loops, some of them while
 * holding the lock that the physics thread needs to publish the state.
 */
DQ pose_from_mujoco(const mjtNum pos[3], const mjtNum quat[4])
{
    mjtNum r[4], d[4];
    mju_copy4(r, quat);
    mju_normalize4(r);
    const mjtNum p[4] = {0, pos[0], pos[1], pos[2]};
    mju_mulQuat(d, p, r);  // p*r
    return DQ(r[0], r[1], r[2], r[3], 0.5*d[0], 0.5*d[1], 0.5*d[2], 0.5*d[3]);
}

/**
 * @brief is_unit_pose checks if a dual quaternion is a pose (a unit dual quaternion), with the
 *        tolerance of DQ Robotics.
 *
 * It was implemented with is_unit(pose). Now the norm is computed directly, to be faster (is_unit()
 * takes about 10 us): the primary part r has norm 1, and it is orthogonal to the dual part.
 * Unlike is_unit(), it rejects NaN values.
 */
bool is_unit_pose(const DQ& pose)
{
    const auto& q = pose.q;
    const double norm = std::sqrt(q(0)*q(0) + q(1)*q(1) + q(2)*q(2) + q(3)*q(3));
    const double dot = q(0)*q(4) + q(1)*q(5) + q(2)*q(6) + q(3)*q(7);
    return std::abs(norm - 1.0) <= DQ_threshold && std::abs(dot/norm) <= DQ_threshold;
}

/**
 * @brief pose_to_mujoco writes a pose (a unit dual quaternion, see is_unit_pose()) as a MuJoCo
 *        position and quaternion (w, x, y, z). It is the inverse of pose_from_mujoco().
 *
 * It was implemented with the operations of DQ Robotics:
 *     const VectorXd p = pose.translation().vec3();
 *     const VectorXd r = pose.P().vec4();
 * Now the coefficients are computed directly, to be faster (those two lines take about 18 us): with
 * the pose r + E_*d, the position is 2*d*conj(r).
 */
void pose_to_mujoco(const DQ& pose, mjtNum pos[3], mjtNum quat[4])
{
    const auto& q = pose.q;
    const mjtNum r[4] = {q(0), q(1), q(2), q(3)};
    const mjtNum d[4] = {q(4), q(5), q(6), q(7)};
    mjtNum r_conj[4], half_p[4];
    mju_negQuat(r_conj, r);
    mju_mulQuat(half_p, d, r_conj);
    mju_scl3(pos, half_p + 1, 2);
    mju_copy4(quat, r);
}

// How many steps the physics thread computes at most each time that it wakes up, to catch up with real time: 50 ms of simulation
int max_steps_per_tick(const double& timestep)
{
    return std::max(1, static_cast<int>(0.05 / timestep));
}

/**
 * @brief same_gpu_resources checks if two models have the same data in the GPU context of MuJoCo
 *        (mjr_makeContext()): textures, materials, meshes, height fields and planes. The number of
 *        each one is not enough: an edit can replace a mesh by another one, and the context stores
 *        them (and the texture of each material) by their ids.
 */
bool same_gpu_resources(const mjModel* a, const mjModel* b)
{
    if (a->ntex != b->ntex || a->ntexdata != b->ntexdata || a->nmat != b->nmat || a->nmesh != b->nmesh
        || a->nmeshvert != b->nmeshvert || a->nmeshnormal != b->nmeshnormal
        || a->nmeshtexcoord != b->nmeshtexcoord || a->nmeshface != b->nmeshface
        || a->nmeshgraph != b->nmeshgraph || a->nhfield != b->nhfield || a->nhfielddata != b->nhfielddata
        || a->nskin != b->nskin || a->nskinvert != b->nskinvert || a->nflex != b->nflex)
        return false;

    auto same = [](const auto* x, const auto* y, const std::size_t& size) { return std::equal(x, x + size, y); };
    auto planes = [](const mjModel* m) {
        std::vector<mjtNum> sizes;
        for (int i = 0; i < m->ngeom; i++)
            if (m->geom_type[i] == mjGEOM_PLANE)
                sizes.insert(sizes.end(), m->geom_size + 3 * i, m->geom_size + 3 * i + 3);
        return sizes;
    };
    return same(a->tex_type, b->tex_type, a->ntex) && same(a->tex_colorspace, b->tex_colorspace, a->ntex)
           && same(a->tex_height, b->tex_height, a->ntex) && same(a->tex_width, b->tex_width, a->ntex)
           && same(a->tex_nchannel, b->tex_nchannel, a->ntex) && same(a->tex_data, b->tex_data, a->ntexdata)
           && same(a->mat_texid, b->mat_texid, a->nmat * mjNTEXROLE)
           && same(a->mat_texuniform, b->mat_texuniform, a->nmat)
           && same(a->mat_texrepeat, b->mat_texrepeat, 2 * a->nmat)
           && same(a->mesh_vertadr, b->mesh_vertadr, a->nmesh) && same(a->mesh_faceadr, b->mesh_faceadr, a->nmesh)
           && same(a->mesh_facenum, b->mesh_facenum, a->nmesh)
           && same(a->mesh_normaladr, b->mesh_normaladr, a->nmesh)
           && same(a->mesh_texcoordadr, b->mesh_texcoordadr, a->nmesh)
           && same(a->mesh_graphadr, b->mesh_graphadr, a->nmesh)
           && same(a->mesh_vert, b->mesh_vert, 3 * a->nmeshvert)
           && same(a->mesh_normal, b->mesh_normal, 3 * a->nmeshnormal)
           && same(a->mesh_texcoord, b->mesh_texcoord, 2 * a->nmeshtexcoord)
           && same(a->mesh_face, b->mesh_face, 3 * a->nmeshface)
           && same(a->mesh_facenormal, b->mesh_facenormal, 3 * a->nmeshface)
           && same(a->mesh_facetexcoord, b->mesh_facetexcoord, 3 * a->nmeshface)
           && same(a->mesh_graph, b->mesh_graph, a->nmeshgraph)
           && same(a->hfield_size, b->hfield_size, 4 * a->nhfield)
           && same(a->hfield_nrow, b->hfield_nrow, a->nhfield) && same(a->hfield_ncol, b->hfield_ncol, a->nhfield)
           && same(a->hfield_data, b->hfield_data, a->nhfielddata)
           && planes(a) == planes(b);
}
}

class Simulator::Impl
{
public:
    using CAPTION = Particles::CAPTION;

    // The mouse and scroll handling below is adapted from MuJoCo's sample/basic.cc (Apache License 2.0,
    // see the notice at the top of this file).

    // Static callback wrappers
    static void mouse_button_callback(GLFWwindow* window, int button, int action, int mods) {
        Impl* self = static_cast<Impl*>(glfwGetWindowUserPointer(window));
        if (self) {
            self->mouse_button(window, button, action, mods);
        }
    }

    static void mouse_move_callback(GLFWwindow* window, double xpos, double ypos) {
        Impl* self = static_cast<Impl*>(glfwGetWindowUserPointer(window));
        if (self) {
            self->mouse_move(window, xpos, ypos);
        }
    }

    static void scroll_callback(GLFWwindow* window, [[maybe_unused]] double xoffset, double yoffset) {
        Impl* self = static_cast<Impl*>(glfwGetWindowUserPointer(window));
        if (self) {
            self->scroll(window, yoffset);
        }
    }

    static void key_callback(GLFWwindow* window, int key, [[maybe_unused]] int scancode, int action, int mods) {
        Impl* self = static_cast<Impl*>(glfwGetWindowUserPointer(window));
        if (self && self->_gui_active())
            self->gui_->on_key(key, mods, action != GLFW_RELEASE);
    }

    static void char_callback(GLFWwindow* window, unsigned int codepoint) {
        Impl* self = static_cast<Impl*>(glfwGetWindowUserPointer(window));
        if (self && self->_gui_active())
            self->gui_->on_char(codepoint);
    }

    static void focus_callback(GLFWwindow* window, int focused) {
        Impl* self = static_cast<Impl*>(glfwGetWindowUserPointer(window));
        if (self && self->_gui_active())
            self->gui_->on_focus(focused == GLFW_TRUE);
    }

    static void drop_callback(GLFWwindow* window, int count, const char** paths) {
        // Only the editor opens other models: a program expects the one that it loaded
        Impl* self = static_cast<Impl*>(glfwGetWindowUserPointer(window));
        if (self && self->_gui_active() && self->editor_enabled_ && count > 0)
            self->gui_->on_drop({paths, paths + count});
    }

    // Mouse button handler
    void mouse_button(GLFWwindow* window, int button, int action, int mods) {
        drag_depth_ = 0;
        if (action == GLFW_PRESS)  // also on a button of the GUI that moves the camera: see _view_button()
            glfwGetCursorPos(window, &lastx_, &lasty_);
        if (_gui_active())
        {
            gui_->on_mouse_button(button, action == GLFW_PRESS, mods);
            // A click on a panel is for the GUI, and Ctrl + drag drags the selected body (see
            // _perturb()): not for the camera
            if (action == GLFW_PRESS && (gui_->wants_mouse() || ((mods & GLFW_MOD_CONTROL) && gui_->has_selection())))
                return;
        }
        button_left_ = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS);
        button_middle_ = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS);
        button_right_ = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS);
        glfwGetCursorPos(window, &lastx_, &lasty_);
        pressx_ = lastx_;
        pressy_ = lasty_;
        // The left button also selects, with a click: it has its cursor when it drags. See mouse_move()
        if (button_right_)
            _set_cursor(window, CURSOR::HAND);
        else if (button_middle_ && !button_left_)
            _set_cursor(window, CURSOR::MAGNIFIER);
        else if (!button_left_ || cursor_ != CURSOR::ROTATION)
            _set_cursor(window, CURSOR::ARROW);
    }

    enum class CURSOR { ARROW, HAND, ROTATION, MAGNIFIER };

    // A closed hand while the right button moves the camera, as if it held the scene, two curved arrows while the left one
    // rotates it, and a magnifier while the middle one zooms. Main thread
    void _set_cursor(GLFWwindow* window, const CURSOR& cursor) {
        if (cursor == cursor_)
            return;
        GLFWcursor* shown = nullptr;  // the arrow of the system
        if (cursor != CURSOR::ARROW)
        {
            GLFWcursor*& made = cursor == CURSOR::HAND ? hand_cursor_ : cursor == CURSOR::ROTATION ? rotation_cursor_ : magnifier_cursor_;
            if (!made)
            {
                int size = 24;
#ifndef __APPLE__  // there, the size of a cursor is in points
                float scale_x = 1, scale_y = 1;
                glfwGetWindowContentScale(window, &scale_x, &scale_y);
                size = std::clamp(static_cast<int>(std::lround(24*scale_x)), 24, 96);
#endif
                std::vector<unsigned char> pixels = cursor == CURSOR::HAND       ? closed_hand_image(size)
                                                    : cursor == CURSOR::ROTATION ? rotation_image(size)
                                                                                 : magnifier_image(size);
                const GLFWimage image = {size, size, pixels.data()};
                made = glfwCreateCursor(&image, size/2, size/2);
            }
            shown = made;
        }
        glfwSetCursor(window, shown);
        cursor_ = cursor;
    }

    // The button over the 3D view that is held, if there is one. Main thread
    VIEW_BUTTON _view_button(GLFWwindow* window) {
        if (_gui_active() && glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS)
            return gui_->held_view_button();
        return VIEW_BUTTON::NONE;
    }

    // In a drag of one of those buttons, the cursor goes to the other side of the window when it arrives at one. Main thread
    void _wrap_cursor(GLFWwindow* window, const double& xpos, const double& ypos, const int& width, const int& height) {
        const double x = wrapped_position(xpos, width), y = wrapped_position(ypos, height);
        if (x == xpos && y == ypos)
            return;
#if GLFW_VERSION_MAJOR > 3 || (GLFW_VERSION_MAJOR == 3 && GLFW_VERSION_MINOR >= 4)
        if (glfwGetPlatform() == GLFW_PLATFORM_WAYLAND)  // it does not let a program move the cursor
            return;
#endif
        glfwSetCursorPos(window, x, y);
        glfwGetCursorPos(window, &lastx_, &lasty_);  // where it is now, also if it could not be moved
    }

    // Mouse move handler
    void mouse_move(GLFWwindow* window, double xpos, double ypos) {
        if (_gui_active())
            gui_->on_mouse_move(xpos, ypos);
        const VIEW_BUTTON view_button = _view_button(window);
        if (!button_left_ && !button_middle_ && !button_right_ && view_button == VIEW_BUTTON::NONE)
            return;
        constexpr double DRAG_THRESHOLD = 6;  // as that of the GUI: less than this is a click
        if (view_button != VIEW_BUTTON::NONE)
            _set_cursor(window, view_button == VIEW_BUTTON::MOVE     ? CURSOR::HAND
                                : view_button == VIEW_BUTTON::ROTATE ? CURSOR::ROTATION
                                                                     : CURSOR::MAGNIFIER);
        else if (button_left_ && !button_right_ && std::hypot(xpos - pressx_, ypos - pressy_) >= DRAG_THRESHOLD)
            _set_cursor(window, CURSOR::ROTATION);
        double dx = xpos - lastx_;
        double dy = ypos - lasty_;
        lastx_ = xpos;
        lasty_ = ypos;

        int width, height;
        glfwGetWindowSize(window, &width, &height);

        bool shift = (glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
                      glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS);

        const ViewDrag drag = view_button != VIEW_BUTTON::NONE ? ViewDrag::of(view_button, shift)
                                                               : ViewDrag::of(button_left_, button_right_, shift);
        if (view_button != VIEW_BUTTON::NONE)
        {
            _wrap_cursor(window, xpos, ypos, width, height);
            if (is_wrap_jump(dx, width) || is_wrap_jump(dy, height))
                return;
        }
        if (_gui_active())
            gui_->on_view_drag(drag.action);
        std::lock_guard<std::mutex> lock(viewer_mutex_);
        view_transition_.reset();
        // The scene follows the cursor in the 3D view, which is smaller than the window if there are panels. The rest turns or zooms as much
        const bool moves = drag.action == mjMOUSE_MOVE_V || drag.action == mjMOUSE_MOVE_H;
        const double scale = height * (moves ? static_cast<double>(view_height_) : 1.0);
        if (moves && drag_depth_ <= 0)
        {
            // Of what is under the cursor where the drag began, or in the middle of the view if it began on the button of the hand
            const double x = (pressx_/width - view_left_)/view_width_, y = (1 - pressy_/height - view_bottom_)/view_height_;
            const bool in_view = view_button == VIEW_BUTTON::NONE;
            std::lock_guard<std::mutex> physics_lock(physics_mutex_);
            drag_depth_ = depth_of_view(m_, d_, opt_.geomgroup, scn_, in_view ? std::clamp(x, 0.0, 1.0) : 0.5, in_view ? std::clamp(y, 0.0, 1.0) : 0.5,
                                        view_aspect_ratio_, cam_.distance);
        }
        drag_view(m_, drag, dx / scale, dy / scale, cam_, drag_depth_);
    }

    // Scroll handler
    void scroll([[maybe_unused]] GLFWwindow* window, double yoffset) {
        if (_gui_active())
        {
            gui_->on_scroll(0, yoffset);
            if (gui_->wants_mouse())
                return;  // scrolls a panel
        }
        std::lock_guard<std::mutex> lock(viewer_mutex_);
        view_transition_.reset();
        drag_depth_ = 0;
        mjv_moveCamera(m_, mjMOUSE_ZOOM, 0, 0.05 * yoffset, &cam_);
    }

public:
    Simulator* interface_ = nullptr;  // the one of this object: the GUI calls its methods
    std::unordered_map<std::string, int> handles_map_; //
    std::unordered_map<std::string, int> actuator_map_; // actuator handles
    std::mutex lookup_mutex_;  // protects the handle caches above

    //----------------------------------------------------------------------------------------------
    // Threads
    //
    // - Viewer thread (WINDOW mode, from load_model() on): draws the scene at 60 Hz. The window and
    //   its events stay on the main thread (GLFW requirement); only the OpenGL context is moved to
    //   the viewer thread, which is allowed. The main thread processes the events in
    //   should_close_window().
    // - Physics thread (between start_simulation() and stop_simulation()): steps the simulation in
    //   real time. Getters read a snapshot of the state published after each step, and the actuator
    //   commands go to a buffer applied before each step, so the user never waits for mj_step().
    //
    // Locks, always taken in this order: that of the steps of plugins_ -> model_lock_ -> viewer_mutex_ -> physics_mutex_
    // -> {state_mutex_, command_mutex_}. model_lock_ is for the threads of the program: see ModelLock and use_model(). The
    // viewer and the cameras do not take it, since the main thread waits for them while it holds it. The physics thread
    // only takes it in Plugin::before_step(), without other locks of this object. reference_frames_mutex_,
    // trajectories_mutex_, centers_of_mass_mutex_, support_polygons_mutex_, lookup_mutex_, state_recorder_mutex_,
    // replay_names_mutex_ and that of messages_ are leaves: no other lock is taken while holding them.
    //----------------------------------------------------------------------------------------------
    using ThreadManager = marinholab::sas::core::ThreadManager;
    using steady_clock = std::chrono::steady_clock;

    MessageLog messages_;  // the first member, since the others can write in it
    FileHistory file_history_;
    RobotLibrary library_robots_;  // of the Library panel

    PluginList plugins_;
    std::map<std::string, std::string> plugin_files_;  // of those of load_plugin(), by name. Main thread only
    std::map<std::string, std::vector<std::string>> mujoco_plugin_files_;  // of load_mujoco_plugins(), and what they have. The same
    ModelLock model_lock_;      // held by the methods for any thread, and by the changes of the model
    std::mutex physics_mutex_;  // protects d_ and the mutable parts of m_ (site poses)
    std::mutex viewer_mutex_;   // protects cam_, opt_, scn_

    // Shadows and reflections of the window (set_shadows_enabled(), set_reflections_enabled()), applied
    // each time scn_ is made for a model
    // The effects of the rendering (mjRND_*: shadows, fog, ...), which the scene of each model takes
    std::array<mjtByte, mjNRNDFLAG> effects_{};
    VIEW_MODE view_mode_{VIEW_MODE::NORMAL};  // of set_view_mode(), with viewer_mutex_
    bool frames_chosen_ = false;  // with set_view_frames(): an editor keeps them with other models. With viewer_mutex_
    // What the mode DYNAMIC turned on, and turns off when it ends
    bool dynamic_shows_centers_of_mass_{false};
    bool dynamic_shows_support_polygons_{false};

    // Physics thread
    std::unique_ptr<ThreadManager> physics_thread_;
    bool starts_maximized_{false};  // the window (see set_window_maximized())
    std::atomic<bool> simulation_running_{false};
    // The program steps the simulation with trigger_next_simulation_step() (until it calls
    // start_simulation()): the GUI must not start the real-time simulation, which would make the
    // program's next step throw
    std::atomic<bool> stepped_by_program_{false};
    double anchor_simulation_time_{0};          // simulation time and wall-clock time from which
    steady_clock::time_point anchor_wall_time_;  // the physics thread keeps real time
    std::atomic<int> max_steps_per_tick_{1};
    std::atomic<double> real_time_factor_{0};
    double rtf_window_simulated_{0};             // simulated time and start of the current
    steady_clock::time_point rtf_window_start_;  // real-time factor measurement window

    // The loop of the program (see wait_for_next_cycle()). Only the thread of the loop uses the clock
    std::atomic<double> control_period_{0};  // 0: the timestep of the model
    std::atomic<bool> restart_control_clock_{true};
    std::unique_ptr<marinholab::sas::core::Clock> control_clock_;
    double control_clock_period_{0};
    bool in_run_{false};  // see run()
    std::atomic<bool> stopped_by_program_{false};  // with stop_simulation(), and not with the pause of the GUI

    // State published by the physics thread after each step, read by the getters while running
    mjData* snapshot_ = nullptr;
    std::vector<BodyContact> snapshot_contacts_;  // snapshot_ has no contacts
    std::mutex state_mutex_;

    // Data where the dynamics of the joints are computed (get_mass_matrix(), get_joint_bias_forces() and
    // get_joint_gravity_forces()), made on first use.
    // Protected by physics_mutex_.
    mjData* dynamics_data_ = nullptr;

    // Actuator commands written while running, applied by the physics thread before each step
    std::vector<mjtNum> command_ctrl_;
    std::vector<char> command_pending_;
    std::mutex command_mutex_;

    // Motor commands (set_joint_motor_commands()), one per actuator, turned into a force before
    // each step. Protected by command_mutex_.
    struct MotorCommand
    {
        double position = 0;
        double velocity = 0;
        double force = 0;
        double kp = 0;
        double kd = 0;
    };
    std::vector<MotorCommand> motor_commands_;
    std::vector<char> motor_command_active_;

    // Harnesses (add_harness()), by the name of their body, added to xfrc_applied during each step.
    // Protected by command_mutex_.
    struct Harness
    {
        int body = -1;
        mjtNum anchor[3] = {0, 0, 0};
        mjtNum attachment[3] = {0, 0, 0};  // in the body frame
        double length = 0;
        double stiffness = 0;
        double damping = 0;
        double swing_damping = 0;
        HARNESS_TYPE type = HARNESS_TYPE::ROPE;
        bool enabled = true;
    };
    std::map<std::string, Harness> harnesses_;
    // The same with the wrenches of set_external_wrench(), about the origin of the body, in its frame
    struct ExternalWrench
    {
        int body = -1;
        mjtNum force[3] = {0, 0, 0};
        mjtNum torque[3] = {0, 0, 0};
    };
    std::map<std::string, ExternalWrench> external_wrenches_;
    std::vector<mjtNum> xfrc_before_wrenches_;  // xfrc_applied before adding them (6*nbody)

    // The recording of the simulation (start_state_recording()). The pointer is changed with both physics_mutex_ and
    // state_recorder_mutex_ (a leaf), so either of them is enough to use it.
    std::shared_ptr<StateRecorder> state_recorder_;
    std::mutex state_recorder_mutex_;
    std::string last_state_recording_;   // its file, for the GUI. Main thread only
    std::string state_recording_error_;  // of the last one, if it failed. With state_recorder_mutex_
    // What the program draws (the reference frames, the trajectories and the harnesses) changed, or only the poses of
    // the frames. And the last versions in the recording, protected by physics_mutex_.
    std::atomic<long> drawings_version_{0}, frame_poses_version_{0};
    long recorded_drawings_ = -1, recorded_frame_poses_ = -1, recorded_smokes_ = -1, recorded_vectors_ = -1, recorded_words_ = -1,
         recorded_looks_ = -1, recorded_postures_ = -1, recorded_points_version_ = -1;  // their versions
    std::atomic<long> layers_version_{0};  // the layers, or what they have, changed
    std::array<long, 3> recorded_layers_version_{-1, -1, -1};  // with those of what can be added to them
    std::vector<char> recorded_layers_;
    std::map<std::string, long> recorded_points_;  // the id of those of each cloud that were recorded last

    // The recording that is replayed instead of simulating (load_state_recording()). The main thread changes the pointer,
    // with physics_mutex_, which protects all of them.
    std::unique_ptr<StateRecording> replay_;
    std::unique_ptr<RowLayout> replay_layout_;
    mjData* replay_data_ = nullptr;     // where the plots and the trails of the last seconds are computed
    int replay_model_ = 0;              // the index of m_ in the recording: it has several models if an object was cut
    // The step to show when the main thread changes the model, or -1. The replay waits for it (see _change_replay_model())
    std::atomic<long> replay_jump_{-1};
    bool replay_jump_goes_on_ = false;  // it is the next one of those that are shown
    double anchor_replay_step_ = 0;     // as anchor_simulation_time_
    int replay_drawings_ = -1;          // the ones shown
    int replay_smokes_ = -1;           // the same with the smokes, the lasers, the arrows, the texts, the zones and the ghosts
    int replay_vectors_ = -1;          // and with the vectors of the arrows
    int replay_words_ = -1;            // and with what the texts say
    int replay_looks_ = -1;            // and with the sizes and the colors of the zones
    int replay_inks_ = -1;             // and with what the pens drew until then
    int replay_postures_ = -1;         // and with the joints, the poses and the colors of the ghosts
    // The layers of the recording at the step that is shown, and before it. The view can have others, that the user changed.
    struct RecordedLayers
    {
        std::map<std::string, bool> visible;                               // all of them
        std::map<std::pair<LAYER_ELEMENT, std::string>, std::string> drawn;  // those that are not in the default one
        BodyLayers::Given given;  // to the bodies, the cameras and the lights
    };
    int replay_layers_index_ = -1;     // the ones shown
    RecordedLayers replay_layers_;
    std::optional<RecordedLayers> replay_layers_before_;  // until _finish_replay_layers()
    std::vector<std::string> replay_arrows_, replay_texts_, replay_zones_, replay_ghosts_;  // those of replay_smokes_, in the order of what changes
    std::vector<std::pair<Particles::CAPTION, std::string>> replay_captions_;  // the same
    std::atomic<bool> replay_has_particles_{false};
    steady_clock::time_point last_replay_history_;
    steady_clock::duration replay_history_time_{};  // how long it took
    std::atomic<bool> replaying_{false};
    std::atomic<bool> replay_notice_{false};   // the program was told that its commands are ignored
    std::atomic<long> replay_step_{0}, replay_steps_{0};  // replayed until now, and all of them
    std::atomic<double> replay_speed_{1};
    std::atomic<double> replay_timestep_{0};
    // The names that are of the recording: those of the program are ignored
    std::map<std::string, int> replay_clouds_;  // the index of the points of each cloud of replay_smokes_
    struct ReplayNames { std::set<std::string> frames, trajectories, plots, smokes, lasers, arrows, texts, zones, ghosts, clouds, flames, measurements, pens, screen_texts, callouts; };
    ReplayNames replay_names_;
    std::mutex replay_names_mutex_;  // a leaf

    // Viewer thread
    std::unique_ptr<ThreadManager> viewer_thread_;
    std::atomic<bool> viewer_release_requested_{false};
    std::atomic<bool> viewer_released_{false};
    bool viewer_has_context_{false};  // only used by the viewer thread
    std::atomic<float> pixel_scale_{1};  // of the lines, on high-DPI displays
    std::atomic<int> framebuffer_width_{0};
    std::atomic<int> framebuffer_height_{0};
    std::atomic<int> screen_width_{0};   // size of the window in screen coordinates (for the GUI)
    std::atomic<int> screen_height_{0};
    steady_clock::time_point last_event_poll_;

    // The samples of the signals that the Plots panel of the GUI shows
    SignalBuffer signals_;
    std::vector<MujocoGui::PlotSource> plot_sources_;  // sampled at each step, protected by physics_mutex_
    SignalBuffer::Samples signal_samples_;  // only used by the viewer thread

    // Screenshots and videos of the window (save_screenshot(), start_recording()). The viewer thread reads the
    // pixels of the frames that it draws, for the screenshots that wait for one and for the recorder.
    struct Screenshot
    {
        CAPTURE_AREA area = CAPTURE_AREA::WINDOW;
        bool done = false;
        WindowImage image;
    };
    std::mutex capture_mutex_;  // protects these members
    std::condition_variable capture_condition_;
    std::vector<std::shared_ptr<Screenshot>> screenshots_;
    std::shared_ptr<VideoRecorder> recorder_;
    CAPTURE_AREA recording_area_ = CAPTURE_AREA::WINDOW;
    bool closing_ = false;
    std::mutex recording_mutex_;  // one start_recording() or stop_recording() at a time
    // Those asked in the GUI run in this thread, one at a time, so that the main loop of the program does not wait
    std::thread capture_thread_;
    std::atomic<bool> capture_busy_{false};
    std::string capture_name_;  // of the files, set before the thread starts
    int gui_frames_ = 0;  // drawn, only used by the viewer thread

    // GUI of the viewer (set_gui_enabled()). gui_ is created by the main thread, under viewer_mutex_,
    // and drawn by the viewer thread. Its requests (play, pause, step, reset) are run by the main
    // thread in poll_events(), like calls of the user.
    std::atomic<bool> gui_enabled_{true};
    std::unique_ptr<MujocoGui> gui_;
    std::unique_ptr<ThumbnailRenderer> thumbnails_;  // of the Library panel. Changed with viewer_mutex_
    bool thumbnails_failed_ = false;
    MujocoGui::State gui_state_;  // only used by the viewer thread
    MujocoGui::StepTimes step_times_;  // of the steps since the last frame, protected by physics_mutex_
    // Perturbation of a body with the mouse (Ctrl + drag in the GUI), protected by physics_mutex_:
    // set by the viewer thread, applied before each step
    mjvPerturb pert_;
    bool perturb_force_applied_{false};
    // The bodies moved in the model without recompiling it (set_initial_pose(), or with the gizmo of the GUI), which the
    // main thread writes in the specification so that edit_scene() keeps them. Protected by physics_mutex_
    std::vector<int> moved_bodies_;
    // One of them is a link of a robot: what MuJoCo computes with its place (e.g., the inertia that each joint moves) is not updated yet
    // (see _update_moved_links()). Protected by physics_mutex_
    bool moved_link_ = false;
    // The same with the sites, the cameras and the lights: their type and name (true: also their shape, field of view, ...)
    std::map<std::pair<mjtObj, std::string>, bool> changed_elements_;
    // The state of the elements by name, to keep it when they get other ids
    using NamedState = std::map<std::string, std::vector<mjtNum>>;
    // The body dragged with the gizmo (GUI), held at its pose before each step. Protected by physics_mutex_.
    struct GizmoHold
    {
        bool active = false;
        bool initial = false;  // a free or kinematic body, placed where it starts
        int body = -1;
        Movable movable = Movable::NONE;
        mjtNum pos[3] = {0, 0, 0};
        mjtNum quat[4] = {1, 0, 0, 0};
        ElementValues before;  // where the body was in the model
    };
    GizmoHold gizmo_hold_;

    // The changes made in the window, to undo and redo them (Edit menu). The poses and the shapes are kept as values.
    // The other changes recompile the scene: they are undone by the opposite change, except those that delete
    // something, which keep a copy of the scene (with its meshes, so it can be large).
    struct SpecDeleter
    {
        void operator()(mjSpec* spec) const { mj_deleteSpec(spec); }
    };
    using SpecPtr = std::unique_ptr<mjSpec, SpecDeleter>;
    // The pose and the shape of a site, a camera or a light, or the pose of a body in the model (that where it starts)
    struct ValueChange
    {
        mjtObj type = mjOBJ_BODY;
        std::string name;  // a body can have no name: then its id
        int id = -1;
        int interaction = -1;  // of the window: a drag is one change (-1: one by itself)
        ElementValues before, after;
    };
    struct HistoryEntry
    {
        std::string label;
        bool is_value = false;
        ValueChange value;                   // is_value
        MujocoGui::SceneEdit undo, redo;     // otherwise. undo is not used if there is a scene
        std::shared_ptr<SceneBuilder::Impl::ObjectValues> object;  // before a change of its properties
        std::shared_ptr<LayerChange> layers;  // it does not change the scene
        bool in_file = true;                 // false: a change of the layers that save_model() does not write
        BodyLayers::Given body_layers;       // before the change, for what it deleted
        SpecPtr scene;                       // before the change
        double scene_size = 0;               // bytes, about
        NamedState state;                    // before the change, for what it deleted
        long previous_revision = 0, revision = 0;
    };
    static constexpr std::size_t max_history_ = 200;
    static constexpr double max_history_size_ = 1E9;  // bytes, of the copies of the scene
    std::vector<ValueChange> value_changes_;  // not in the history yet. Protected by physics_mutex_
    // Main thread only: those before history_position_ can be undone, and the others redone
    std::vector<HistoryEntry> history_;
    std::size_t history_position_ = 0;
    // Each version of the scene has a number, to know whether it is the saved one
    long revision_ = 0, last_revision_ = 0, saved_revision_ = 0;
    // The joint dragged with its slider (Joints panel), held at its position before each step
    struct JointHold
    {
        bool active = false;
        int joint = -1;
        mjtNum value = 0;
    };
    JointHold joint_hold_;

    // The images rendered with Filament (set_image_renderer()): screenshots, videos and cameras. It is started while a
    // model is loaded and it is the chosen renderer. The viewer and camera threads only take shots from it
    std::unique_ptr<FilamentRenderer> filament_;  // changed only by the main thread, with viewer_mutex_
    std::atomic<RENDERER> image_renderer_{RENDERER::CLASSIC};
    std::map<std::string, RENDERER> camera_renderers_;  // of the cameras with another one. Changed by the main thread, with viewer_mutex_
    std::atomic<bool> filament_frame_pending_{false};  // a frame of the video is being rendered
#ifdef MUJOCO_STAGE_HAS_FILAMENT
    // The image of the view mode REALISTIC. The viewer asks for one in each frame, and draws the last one
    struct RealisticView
    {
        std::mutex mutex;
        std::condition_variable condition;
        std::vector<unsigned char> rgb;  // empty until the first one of a model
        int width = 0;
        int height = 0;
        bool pending = false;            // one is being rendered
        bool slow = false;               // the last one took more than a frame: the viewer does not wait for them
    };
    RealisticView realistic_view_;
#endif

    // Camera thread (from the first start_camera() on): renders the cameras offscreen, with its own
    // OpenGL context. Its lock order: it takes physics_mutex_ to copy the state.
    std::unique_ptr<CameraRenderer> cameras_;

public:
    std::string xml_model_;
    bool model_loaded_{false};
    mjModel* m_ = nullptr;  // MuJoCo model
    mjData* d_ = nullptr;   // MuJoCo data

    // The specification compiled into m_, kept for edit_scene() (mj_recompile() needs the same
    // specification to keep the state), and the virtual file system of models loaded from memory
    mjSpec* spec_ = nullptr;
    VFSPtr vfs_;
    // Where its files are, for save_model(): in memory (MuJoCo does not give back those of vfs_), or in the folder of the
    // model, if it was loaded from a file
    std::map<std::string, std::vector<unsigned char>> memory_files_;
    std::filesystem::path model_folder_;
    bool editor_enabled_ = false;
    std::string document_file_;           // the file of the model, for the File menu
    bool document_saved_ = false;         // it was written with that menu
    std::string camera_tracking_body_;  // re-resolved after edits, since body ids can change

    mjvCamera cam_;                      // abstract camera
    // The view moves to where fit_view() puts it. Protected by viewer_mutex_
    struct ViewTransition
    {
        mjtNum from[3], to[3];  // the point that it looks at
        double from_distance, to_distance;
        steady_clock::time_point start;
        double duration;  // s
    };
    std::optional<ViewTransition> view_transition_;
    std::atomic<float> view_aspect_ratio_{4.0f/3.0f};  // of the 3D view, without the panels
    std::atomic<float> view_height_{1}, view_width_{1}, view_left_{0}, view_bottom_{0};  // the same, as fractions of the window
    double drag_depth_ = 0;  // of what the mouse drags to move the camera (0: not known yet). Main thread
    mjvOption opt_;                      // visualization options
    mjvScene scn_;                       // abstract scene
    mjrContext con_;                     // custom GPU context

    GLFWwindow* window_ = nullptr;

    // Window settings
    DISPLAY display_{DISPLAY::WINDOW};
    std::string window_title_;
    int window_width_{1280};
    int window_height_{920};

    // GLFW is process-wide: it is initialized by the first simulator that opens a window
    // and terminated only when the last one is destroyed.
    inline static std::mutex glfw_mutex_;
    inline static int glfw_users_{0};
    bool glfw_acquired_{false};

    // Site poses defined in the XML. set_site_pose() modifies the model, so these are
    // used to restore the original poses in reset().
    std::vector<mjtNum> eq_data0_;  // the relative poses of the welds in the model (set_weld_enabled() changes them)
    std::vector<mjtNum> site_pos0_;
    std::vector<mjtNum> site_quat0_;
    std::vector<mjtByte> site_sameframe0_;

    // The objects cut with cut_object(), by their name, as they were, and the pieces to remove. Main thread only
    struct CutObject
    {
        SceneBuilder::Impl::WholeObject whole;
        std::set<std::string> pieces;
    };
    std::map<std::string, CutObject> cut_objects_;
    std::atomic<bool> has_cut_objects_{false};
    std::atomic<bool> restore_cut_objects_{false};  // reset from another thread: they are whole again in should_close_window()
    std::thread::id main_thread_;  // the one that loaded the model

    // Mouse state
    bool button_left_ = false;
    bool button_middle_ = false;
    bool button_right_ = false;
    double pressx_ = 0, pressy_ = 0;  // where the last button was pressed or released
    CURSOR cursor_ = CURSOR::ARROW;
    GLFWcursor* hand_cursor_ = nullptr;  // each one is made the first time that it is shown
    GLFWcursor* rotation_cursor_ = nullptr;
    GLFWcursor* magnifier_cursor_ = nullptr;
    double lastx_{0};
    double lasty_{0};

    bool show_profiler_ = true;  // Control flag for showing profiler
    int frame_count_{0};
    double fps_{0};
    std::chrono::high_resolution_clock::time_point last_time_;
    double computation_time_{0};
    std::atomic<double> avg_computation_time_microseconds_{50.0};
    double computation_time_samples_ = 1000;

    // Reference frames added at runtime. They are drawn as decorations by the viewer and do not
    // exist in the MuJoCo model. std::map keeps a deterministic drawing order.
    struct ReferenceFrame
    {
        DQ pose = DQ(1);
        mjtNum pos[3] = {0, 0, 0};
        mjtNum mat[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};  // rotation matrix, row-major
        double axis_length;
        double axis_width;
        float opacity;
        bool show_label;
        std::string layer = Layers::DEFAULT;

        void set_pose(const DQ& x)
        {
            pose = x;
            mjtNum r[4];
            pose_to_mujoco(x, pos, r);
            mju_quat2Mat(mat, r);
        }
    };
    std::map<std::string, ReferenceFrame> reference_frames_;
    std::mutex reference_frames_mutex_;  // the user changes the frames while the viewer draws them
    bool scene_full_warned_{false};

    // Trajectories added at runtime: lines that are only drawn. A trail grows as its source moves.
    struct Trajectory
    {
        std::deque<std::array<mjtNum, 3>> points;
        std::array<float, 4> rgba;
        float line_width;  // pixels
        bool hidden{false};
        std::string layer = Layers::DEFAULT;
        // Only trails
        bool is_trail{false};
        bool has_source{false};  // false once the source is removed: the trail stays, but it does not grow
        TRAIL_SOURCE source{TRAIL_SOURCE::BODY};
        std::string source_name;
        int source_id{-1};  // of the body or the site
        std::size_t max_points{0};
        double min_distance{0};
        std::deque<double> times;  // of its points (s)
        double travelled{0};       // the length of what it lost: the distance from where it started to its first point (m)
        TRAIL_STYLE style{TRAIL_STYLE::LINE};
        float radius{0.03f}, duration{0.5f};  // only AIR

        void remove_first_point()
        {
            if (points.size() > 1)
                travelled += mju_dist3(points[0].data(), points[1].data());
            points.pop_front();
            if (!times.empty())
                times.pop_front();
        }
        void clear()
        {
            points.clear();
            times.clear();
            travelled = 0;
        }

        /**
         * @brief add_trail_point adds a point if it is far enough from the last one. When the trail is
         *        full, its oldest point is removed first.
         */
        void add_trail_point(const mjtNum p[3], const double& time)
        {
            if (!points.empty())
            {
                const mjtNum distance = mju_dist3(points.back().data(), p);
                if (distance == 0 || distance < min_distance)
                    return;
            }
            if (points.size() >= max_points)
                remove_first_point();
            points.push_back({p[0], p[1], p[2]});
            times.push_back(time);
        }
    };
    std::atomic<double> trails_time_{0};  // of the last points
    std::map<std::string, Trajectory> trajectories_;  // those of the GUI have its names (see MujocoGui::trail_name())
    // Centers of mass drawn in the viewer (add_center_of_mass()), by body
    struct CenterOfMass
    {
        int body;
        double radius;
        double opacity;
        bool projected;
        double projection_radius;
    };
    std::map<std::string, CenterOfMass> centers_of_mass_;
    std::mutex centers_of_mass_mutex_;
    MarkerSize center_size_, projection_size_;  // viewer_mutex_
    std::vector<RobotSize> robot_sizes_;  // rebuilt on load and edit
    bool center_of_mass_projection_{true};  // of set_center_of_mass_view(), with viewer_mutex_

    // Support polygons drawn in the viewer (add_support_polygon()), by body
    struct SupportPolygon
    {
        int body;
        double opacity;
    };
    static constexpr double SUPPORT_POLYGON_OPACITY = 0.35;  // the default of add_support_polygon()
    std::map<std::string, SupportPolygon> support_polygons_;
    std::mutex support_polygons_mutex_;
    bool support_polygon_view_{false};  // of set_support_polygon_view(), with viewer_mutex_

    // The light, floor and background of VIEW_OPTION::PREVIEW_ENVIRONMENT, with viewer_mutex_
    PreviewEnvironment preview_;
    std::optional<FLOOR_MODE> floor_mode_;  // explicit choice, with viewer_mutex_
    FLOOR_MODE _floor_mode() const
    {
        if (floor_mode_)
            return *floor_mode_;
        return preview_view_ ? FLOOR_MODE::MUJOCO : FLOOR_MODE::OFF;
    }
    // What is only drawn to edit a scene. It is shown in the editor, unless set_view_option() chose something else
    struct EditorOption
    {
        bool shown = false, chosen = false;
        operator bool() const { return shown; }
    };
    EditorOption preview_view_, world_axes_, cameras_view_, lights_view_, sensors_view_, move_guide_view_;
    EditorOption joints_view_;  // not in an editor either: a robot would be covered by them
    bool large_tools_ = false;  // see set_large_tools_enabled()
    EditorOption* _editor_option(const VIEW_OPTION& option)
    {
        switch (option)
        {
        case VIEW_OPTION::PREVIEW_ENVIRONMENT: return &preview_view_;
        case VIEW_OPTION::WORLD_AXES:          return &world_axes_;
        case VIEW_OPTION::CAMERAS:             return &cameras_view_;
        case VIEW_OPTION::LIGHTS:              return &lights_view_;
        case VIEW_OPTION::SENSORS:             return &sensors_view_;
        case VIEW_OPTION::JOINT_AXES:          return &joints_view_;
        case VIEW_OPTION::MOVE_GUIDE:          return &move_guide_view_;
        default:                               return nullptr;
        }
    }
    // In a program that did not choose it, the sensors are not drawn, but their sites are, as MuJoCo does
    bool _hides_sensors() const { return !sensors_view_.shown && sensors_view_.chosen; }

    Layers layers_;  // before the particles, which read them
    BodyLayers body_layers_;
    struct LocalView
    {
        int body;
        mjvCamera camera;
        std::string tracked;
        SceneEyes eyes;
    };
    std::optional<LocalView> local_view_;
    SceneEyes scene_eyes_;  // temporary, only in the viewer (viewer_mutex_)
    bool sensor_layer_added_ = false;  // by _update_sensor_layer(), not by the program
    bool measurement_layer_added_ = false;  // by add_measurement(), the same
    SeenModel seen_model_;  // of the viewer thread

    // The smoke, the sparks and the lasers
    Particles particles_{[this](const Particles::Source& source, const mjData* d, Particles::Place& place) {
        return _place_of(source, d, place);
    }, [this](const Particles::Measurement& measurement, const mjData* d, ParticleSnapshot::Measurement& measured) {
        return _measure(measurement, d, measured);
    }, layers_};
    ParticlePainter particle_painter_;  // of the window
    CaptionPainter caption_painter_;    // the same

    std::mutex trajectories_mutex_;  // the trails grow in the physics thread while the viewer draws them

    /**
     * @brief Impl
     */
    Impl(const DISPLAY& display, const std::string& window_title,
         const int& window_width, const int& window_height)
        : display_(display), window_title_(window_title),
          window_width_(window_width), window_height_(window_height)
    {
        if (window_width <= 0 || window_height <= 0)
            throw std::invalid_argument("The window width and height must be positive");

        // Give the visualization structures a valid empty state, so that they can be
        // freed safely even if no model is ever loaded.
        mjv_defaultCamera(&cam_);
        mjv_defaultOption(&opt_);
        mjv_defaultScene(&scn_);
        for (int i = 0; i < mjNRNDFLAG; i++)
            effects_[i] = mjRNDSTRING[i][1][0] == '1' ? 1 : 0;  // the defaults of MuJoCo, as mjv_makeScene()
        opt_.frame = mjFRAME_SITE;
        mjr_defaultContext(&con_);
        mjv_defaultPerturb(&pert_);
        if (display == DISPLAY::WINDOW)
            MujocoGui::StepTimes::install_clock();
    };

    /**
     * @brief ~Impl() Destructor of the class
     */
    ~Impl(){
        // stop the threads before anything they use is freed
        _finish_captures();
        _stop_simulation();
        _end_state_recording("");
        physics_thread_.reset();
        _delete_camera_renderer();
        _stop_filament();

        // free visualization storage while the window (and its OpenGL context) still exists
        _free_visualization();
        gui_.reset();  // the OpenGL context is current in this thread (_free_visualization())
        thumbnails_.reset();

        // close the window, and GLFW if this is the last simulator using it
        if (window_)
        {
            forget_context(window_);
            glfwDestroyWindow(window_);
        }
        if (hand_cursor_) glfwDestroyCursor(hand_cursor_);
        if (rotation_cursor_) glfwDestroyCursor(rotation_cursor_);
        if (magnifier_cursor_) glfwDestroyCursor(magnifier_cursor_);
        _release_glfw();

        //free MuJoCo model and data
        _forget_replay();
        if (dynamics_data_) mj_deleteData(dynamics_data_);
        if (snapshot_) mj_deleteData(snapshot_);
        if (d_) mj_deleteData(d_);
        if (m_) mj_deleteModel(m_);
        if (spec_) mj_deleteSpec(spec_);
    }

    /**
     * @brief _camera_renderer returns the renderer of the cameras, and creates it the first time. Main thread
     *        only.
     */
    CameraRenderer& _camera_renderer()
    {
        if (!cameras_)
        {
            auto cameras = std::make_unique<CameraRenderer>(display_ == DISPLAY::WINDOW, m_, d_, physics_mutex_, particles_);
            cameras->set_filament(_cameras_use_filament() ? filament_.get() : nullptr, image_renderer_ == RENDERER::FILAMENT, camera_renderers_);
            std::lock_guard<std::mutex> lock(viewer_mutex_);  // the viewer reads the images of the camera windows
            cameras_ = std::move(cameras);
        }
        return *cameras_;
    }

    void _delete_camera_renderer()
    {
        std::unique_ptr<CameraRenderer> cameras;
        std::lock_guard<std::mutex> lock(viewer_mutex_);
        cameras.swap(cameras_);
    }

    /**
     * @brief _set_image_renderer chooses the renderer of the images, also those of all the cameras. Main thread only.
     */
    void _set_image_renderer(const RENDERER& renderer)
    {
        if (renderer == image_renderer_ && camera_renderers_.empty())
            return;
        if (renderer == RENDERER::FILAMENT)
            _prepare_filament();
        image_renderer_ = renderer;
        _change_camera_renderers([](auto& renderers) { renderers.clear(); });
    }

    // The same, only for one camera
    void _set_camera_renderer(const std::string& name, const RENDERER& renderer)
    {
        if (renderer == _get_camera_renderer(name))
            return;
        if (renderer == RENDERER::FILAMENT)
            _prepare_filament();
        _change_camera_renderers([&](auto& renderers) {
            if (renderer == image_renderer_)
                renderers.erase(name);
            else
                renderers[name] = renderer;
        });
    }

    RENDERER _get_camera_renderer(const std::string& name) const
    {
        const auto it = camera_renderers_.find(name);
        return it != camera_renderers_.end() ? it->second : image_renderer_.load();
    }

    void _change_camera_renderers(const std::function<void(std::map<std::string, RENDERER>&)>& change)
    {
        {
            std::lock_guard<std::mutex> lock(viewer_mutex_);
            change(camera_renderers_);
        }
        if (cameras_)
            cameras_->set_filament(_cameras_use_filament() ? filament_.get() : nullptr, image_renderer_ == RENDERER::FILAMENT, camera_renderers_);
        if (!_uses_filament())
            _stop_filament();
    }

    bool _cameras_use_filament() const
    {
        return image_renderer_ == RENDERER::FILAMENT
               || std::any_of(camera_renderers_.begin(), camera_renderers_.end(), [](const auto& x) { return x.second == RENDERER::FILAMENT; });
    }

    // Whether the images or the window are rendered with Filament. Main thread only
    bool _uses_filament() const
    {
        return _cameras_use_filament() || (view_mode_ == VIEW_MODE::REALISTIC && display_ == DISPLAY::WINDOW);
    }

    /**
     * @brief _prepare_filament creates the renderer, and starts it if there is a model. Main thread only.
     * @throws std::runtime_error If Filament cannot be used
     */
    void _prepare_filament()
    {
        const std::string reason = FilamentRenderer::unavailable_reason();
        if (!reason.empty())
            throw std::runtime_error("Filament cannot be used: " + reason + ".");
#ifdef MUJOCO_STAGE_HAS_FILAMENT
        if (!filament_)
        {
            auto filament = std::make_unique<FilamentRenderer>(m_);
            std::lock_guard<std::mutex> lock(viewer_mutex_);
            filament_ = std::move(filament);
        }
#endif
        if (model_loaded_)
            filament_->start();
    }

    /**
     * @brief _stop_filament frees what Filament has of the model, before it changes. The cameras are stopped or paused.
     */
    void _stop_filament()
    {
        if (!filament_)
            return;
        filament_->stop();
#ifdef MUJOCO_STAGE_HAS_FILAMENT
        std::lock_guard<std::mutex> lock(realistic_view_.mutex);
        realistic_view_.rgb.clear();
#endif
    }

    /**
     * @brief _start_filament loads the model again in Filament, if it is used. If it fails, the images and the window
     *        are drawn with the classic renderer.
     */
    void _start_filament()
    {
        if (!filament_ || !_uses_filament())
            return;
        try
        {
            filament_->start();
        }
        catch (const std::exception& e)
        {
            report_warning(std::string(e.what()) + " The classic renderer is used.");
            image_renderer_ = RENDERER::CLASSIC;
            _change_camera_renderers([](auto& renderers) { renderers.clear(); });
            if (view_mode_ == VIEW_MODE::REALISTIC)
                _set_view_mode(VIEW_MODE::NORMAL);
        }
    }

    /**
     * @brief _acquire_glfw initializes GLFW if no other simulator has done it yet.
     */
    void _acquire_glfw()
    {
        if (glfw_acquired_)
            return;
        std::lock_guard<std::mutex> lock(glfw_mutex_);
        if (glfw_users_ == 0 && !glfwInit())
            throw std::runtime_error("Error in glfwInit()");
        glfw_users_++;
        glfw_acquired_ = true;
    }

    /**
     * @brief _release_glfw terminates GLFW if this is the last simulator using it.
     */
    void _release_glfw()
    {
        if (!glfw_acquired_)
            return;
        std::lock_guard<std::mutex> lock(glfw_mutex_);
        if (--glfw_users_ == 0)
            glfwTerminate();
        glfw_acquired_ = false;
    }

    /**
     * @brief _free_visualization frees the scene and the GPU context.
     */
    void _free_visualization()
    {
        _stop_viewer();
        if (window_)
        {
            // mjr_freeContext releases OpenGL resources, so it needs this window's context
            glfwMakeContextCurrent(window_);
            mjr_freeContext(&con_);
            particle_painter_.free_textures();
            caption_painter_.free_textures();
        }
        mjv_freeScene(&scn_);
    }

    /**
     * @brief load_model
     * @param xml_model
     */
    void load_model(const std::string& xml_model)
    {
        const MessageScope scope(messages_);
        if (xml_model.empty())
            throw std::invalid_argument("xml model path cannot be empty");
        // parse and compile the model, and check for errors
        char error[1000] = "";
        mjSpec* spec = parse_xml(xml_model.c_str(), nullptr, error, sizeof(error));
        if (!spec)
            throw std::runtime_error("Failed to load the xml model \"" + xml_model + "\": " + error);
        CompiledModel compiled;
        compiled.texts = take_scene_texts(spec);
        mjModel* m = mj_compile(spec, nullptr);
        if (!m)
        {
            const std::string message = mjs_getError(spec);
            mj_deleteSpec(spec);
            throw std::runtime_error("Failed to load the xml model \"" + xml_model + "\": " + message);
        }
        compiled.spec = spec;
        compiled.model = m;
        PluginList::Change plugin_change(plugins_, *interface_);
        const PluginSettings settings = read_plugin_settings(compiled.texts);
        _set_model(compiled, xml_model);
        plugin_change.set_settings(settings);
        memory_files_.clear();
        model_folder_ = std::filesystem::absolute(xml_model).parent_path();
        document_file_ = std::filesystem::absolute(xml_model).lexically_normal().string();
        _load_drawings(compiled.texts);
    }

    /**
     * @brief load_model loads a model held in memory. The XML and its assets are added to a
     *        MuJoCo virtual file system, so no file is read from disk.
     */
    void load_model(const Model& model)
    {
        const MessageScope scope(messages_);
        if (model.name.empty())
            throw std::invalid_argument("The name of the model cannot be empty");
        if (model.xml.empty())
            throw std::invalid_argument("The xml of the model \"" + model.name + "\" cannot be empty");

        // The virtual file system is kept with the model: edit_scene() compiles it again
        CompiledModel compiled;
        compile_model(model, compiled);
        PluginList::Change plugin_change(plugins_, *interface_);
        const PluginSettings settings = read_plugin_settings(compiled.texts);
        _set_model(compiled, model.name);
        plugin_change.set_settings(settings);
        memory_files_ = model.assets;
        model_folder_.clear();
        _load_drawings(compiled.texts);
    }

    /**
     * @brief _set_model replaces the current model by the compiled one, which it takes, creates its data and, in WINDOW
     *        mode, prepares the window to render it.
     * @param same_model It has the same elements as the current one, so the view, the plots and the trails are kept.
     * @param xml_model Path or name of the model, used in error messages.
     */
    void _set_model(CompiledModel& compiled, const std::string& xml_model, const bool& same_model = false)
    {
        // make data corresponding to model
        mjData* d = mj_makeData(compiled.model);
        mjData* snapshot = d ? mj_makeData(compiled.model) : nullptr;
        if (!d || !snapshot)
        {
            if (d) mj_deleteData(d);
            throw std::runtime_error("Failed to allocate the data for the xml model \"" + xml_model + "\"");
        }

        // The new model is valid: stop the threads and release the previous one, if any (the
        // cameras of the previous model are stopped)
        _end_state_recording("another model was loaded");
        _stop_simulation();
        physics_thread_.reset();  // its period depends on the timestep of the model
        const ModelLock::Change model_change(model_lock_);  // the threads of the program wait for the new model
        _delete_camera_renderer();
        _stop_filament();
        model_loaded_ = false;
        _free_visualization();
        _free_dynamics_data();
        if (snapshot_) mj_deleteData(snapshot_);
        if (d_) mj_deleteData(d_);
        if (m_) mj_deleteModel(m_);
        if (spec_) mj_deleteSpec(spec_);
        {
            std::lock_guard<std::mutex> lock(lookup_mutex_);
            handles_map_.clear();
            actuator_map_.clear();
        }

        _forget_replay();
        cut_objects_.clear();
        has_cut_objects_ = restore_cut_objects_ = false;
        main_thread_ = std::this_thread::get_id();
        m_ = std::exchange(compiled.model, nullptr);
        d_ = d;
        snapshot_ = snapshot;
        snapshot_contacts_.clear();
        mjv_defaultPerturb(&pert_);  // the bodies of the previous model
        perturb_force_applied_ = false;
        moved_bodies_.clear();
        changed_elements_.clear();
        gizmo_hold_ = GizmoHold();
        document_title_.clear();
        value_changes_.clear();
        _forget_history();
        saved_revision_ = revision_;
        joint_hold_ = JointHold();
        step_times_ = MujocoGui::StepTimes();
        signals_.clear();
        if (!same_model)
            plot_sources_.clear();
        if (gui_ && !same_model)
            gui_->clear_plots();
        if (gui_)
        {
            gui_->clear_selection();
            gui_->clear_profiler();
            gui_->clear_saved_state();
            gui_->close_camera_windows();
        }
        camera_renderers_.clear();  // its cameras are others
        spec_ = std::exchange(compiled.spec, nullptr);
        vfs_ = std::move(compiled.vfs);
        document_file_.clear();
        document_saved_ = false;
        camera_tracking_body_.clear();
        command_ctrl_.assign(m_->nu, 0);
        command_pending_.assign(m_->nu, 0);
        motor_commands_.assign(m_->nu, MotorCommand());
        motor_command_active_.assign(m_->nu, 0);
        harnesses_.clear();
        external_wrenches_.clear();
        if (!same_model)
        {
            local_view_.reset();
            scene_eyes_.clear();
            _load_body_layers(compiled.texts);
        }
        {
            std::lock_guard<std::mutex> lock(centers_of_mass_mutex_);
            centers_of_mass_.clear();
        }
        {
            std::lock_guard<std::mutex> lock(support_polygons_mutex_);
            support_polygons_.clear();
        }
        {
            // The trails of the bodies and sites of the previous model
            std::lock_guard<std::mutex> lock(trajectories_mutex_);
            std::erase_if(trajectories_, [&](const auto& t) {
                return !same_model && t.second.is_trail && t.second.source != TRAIL_SOURCE::REFERENCE_FRAME;
            });
        }
        if (!same_model)
        {
            particles_.update_sources([](const Particles::Source& s) { return s.source == TRAIL_SOURCE::REFERENCE_FRAME; });
            _update_measurement_layer();
            _forget_file_drawings();
        }
        particles_.clear(d_->time);
        xfrc_before_wrenches_.assign(6 * m_->nbody, 0);
        max_steps_per_tick_ = max_steps_per_tick(m_->opt.timestep);
        xml_model_ = xml_model;
        eq_data0_.assign(m_->eq_data, m_->eq_data + mjNEQDATA * m_->neq);
        site_pos0_.assign(m_->site_pos, m_->site_pos + 3 * m_->nsite);
        site_quat0_.assign(m_->site_quat, m_->site_quat + 4 * m_->nsite);
        site_sameframe0_.assign(m_->site_sameframe, m_->site_sameframe + m_->nsite);

        // compute derived quantities (body/site poses, etc.) for the initial state
        messages_.set_simulation_time(d_->time);
        mj_forward(m_, d_);
        // The view of the window starts again. The free camera starts as set in the model (<statistic center/extent> and
        // <visual><global azimuth/elevation>).
        if (!same_model)
        {
            view_transition_.reset();
            mjv_defaultFreeCamera(m_, &cam_);
            first_camera_ = cam_;
            const int frames = !editor_enabled_ ? static_cast<int>(mjFRAME_SITE) : frames_chosen_ ? opt_.frame : static_cast<int>(mjFRAME_NONE);
            mjv_defaultOption(&opt_);
            opt_.frame = frames;
            support_polygon_view_ = false;
            center_of_mass_projection_ = true;
            dynamic_shows_centers_of_mass_ = dynamic_shows_support_polygons_ = false;
            _show_dynamic_options();
        }
        if (display_ == DISPLAY::WINDOW)
        {
            // When no title was given: the model name (<mujoco model="...">), if it has one, and the
            // version of this library
            std::string title = window_title_;
            if (title.empty())
            {
                const std::string model_name = m_->names;  // the first entry of the names buffer
                if (!model_name.empty() && model_name != "MuJoCo Model")  // MuJoCo's default name
                    title = model_name + " - ";
                title += "mujoco_stage " + Simulator::get_version();
            }
            initialize(window_width_, window_height_, title);
        }
        model_loaded_ = true;
        _start_filament();
        saved_drawings_ = _drawing_texts();
    }

    /**
     * @brief reset resets the simulation state, the welds and the site poses to those defined in the XML.
     * @param keyframe_id Keyframe to reset the state to, or -1 for the initial configuration
     *        of the model (qpos0).
     */
    void reset(const int& keyframe_id = -1)
    {
        if (replaying_)
        {
            _set_replay_step(0);
            return;
        }
        modify_state([&]() {
            _record_event(RecordedEvent::Type::CLEAR);
            if (keyframe_id < 0)
                mj_resetData(m_, d_);
            else
                mj_resetDataKeyframe(m_, d_, keyframe_id);
            std::copy(eq_data0_.begin(), eq_data0_.end(), m_->eq_data);
            std::copy(site_pos0_.begin(), site_pos0_.end(), m_->site_pos);
            std::copy(site_quat0_.begin(), site_quat0_.end(), m_->site_quat);
            std::copy(site_sameframe0_.begin(), site_sameframe0_.end(), m_->site_sameframe);
            // update body/site poses, etc. to match the reset state
            mj_forward(m_, d_);
            _clear_trails();  // without a line from the last positions to the initial ones
            particles_.clear(d_->time);
            signals_.clear();
            // The reset sets the time and the controls: keep real time from the new time, and drop
            // the commands written before the reset
            _anchor_real_time();
            std::lock_guard<std::mutex> lock(command_mutex_);
            std::fill(command_pending_.begin(), command_pending_.end(), 0);
            std::fill(motor_command_active_.begin(), motor_command_active_.end(), 0);
            external_wrenches_.clear();
        });
    }

    /**
     * @brief What get_state() keeps. The state is restored exactly in the same scene, and by the names of its elements after
     *        the scene was edited.
     */
    struct SavedState
    {
        struct Site
        {
            std::string body;  // that it is attached to
            std::array<mjtNum, 3> pos;
            std::array<mjtNum, 4> quat;
            mjtByte sameframe;
        };
        std::uint64_t signature = 0;  // of the model, with its names
        std::string names;
        std::vector<mjtNum> values;   // mjSTATE_INTEGRATION
        double time = 0;
        NamedState elements;
        NamedState welds;             // their relative poses (eq_data)
        std::map<std::string, Site> sites;
        std::vector<MotorCommand> motor_commands;  // one per actuator
        std::vector<char> motor_command_active;
        std::map<std::string, int> actuators;      // by their joint
        std::map<std::string, Harness> harnesses;
        std::map<std::string, ExternalWrench> external_wrenches;
    };

    /**
     * @brief _joint_of_actuator returns the name of the joint that an actuator moves, or an empty string.
     */
    std::string _joint_of_actuator(const int& actuator_id) const
    {
        if (m_->actuator_trntype[actuator_id] != mjTRN_JOINT && m_->actuator_trntype[actuator_id] != mjTRN_JOINTINPARENT)
            return "";
        const char* name = mj_id2name(m_, mjOBJ_JOINT, m_->actuator_trnid[2 * actuator_id]);
        return name ? name : "";
    }

    std::string _body_of_site(const int& site_id) const
    {
        const char* name = mj_id2name(m_, mjOBJ_BODY, m_->site_bodyid[site_id]);
        return name ? name : "";
    }

    SavedState save_state()
    {
        std::lock_guard<std::mutex> lock(physics_mutex_);
        std::lock_guard<std::mutex> command_lock(command_mutex_);
        SavedState state;
        state.signature = m_->signature;
        state.names.assign(m_->names, m_->nnames);
        state.time = d_->time;

        // With the commands that wait for the next step, and without the force of the mouse
        const std::vector<mjtNum> ctrl(d_->ctrl, d_->ctrl + m_->nu);
        const std::vector<mjtNum> xfrc(d_->xfrc_applied, d_->xfrc_applied + 6 * m_->nbody);
        if (simulation_running_)
            for (int i = 0; i < m_->nu; i++)
                if (command_pending_[i])
                    d_->ctrl[i] = command_ctrl_[i];
        if (perturb_force_applied_)
            mju_zero(d_->xfrc_applied, 6 * m_->nbody);
        state.values.resize(mj_stateSize(m_, mjSTATE_INTEGRATION));
        mj_getState(m_, d_, state.values.data(), mjSTATE_INTEGRATION);
        state.elements = _named_state(m_, d_);
        std::copy(ctrl.begin(), ctrl.end(), d_->ctrl);
        std::copy(xfrc.begin(), xfrc.end(), d_->xfrc_applied);

        for (int i = 0; i < m_->neq; i++)
            if (const char* name = mj_id2name(m_, mjOBJ_EQUALITY, i); name && _is_body_weld(i))
                state.welds[name].assign(m_->eq_data + mjNEQDATA * i, m_->eq_data + mjNEQDATA * (i + 1));
        for (int i = 0; i < m_->nsite; i++)
            if (const char* name = mj_id2name(m_, mjOBJ_SITE, i))
            {
                SavedState::Site& site = state.sites[name];
                site.body = _body_of_site(i);
                std::copy_n(m_->site_pos + 3 * i, 3, site.pos.begin());
                std::copy_n(m_->site_quat + 4 * i, 4, site.quat.begin());
                site.sameframe = m_->site_sameframe[i];
            }
        state.motor_commands = motor_commands_;
        state.motor_command_active = motor_command_active_;
        for (int i = 0; i < m_->nu; i++)
            state.actuators.try_emplace(_joint_of_actuator(i), i);  // the first one, as the commands use
        state.harnesses = harnesses_;
        state.external_wrenches = external_wrenches_;
        return state;
    }

    void restore_state(const SavedState& state, const std::string& function_name)
    {
        modify_state([&]() {
            const bool same_scene = state.signature == m_->signature
                                    && state.names == std::string(m_->names, m_->nnames)
                                    && static_cast<int>(state.values.size()) == mj_stateSize(m_, mjSTATE_INTEGRATION);
            if (same_scene)
                mj_setState(m_, d_, state.values.data(), mjSTATE_INTEGRATION);
            else
            {
                const NamedState current = _named_state(m_, d_);
                if (!state.elements.empty() && std::none_of(current.begin(), current.end(), [&](const auto& element) {
                        return state.elements.count(element.first) > 0; }))
                    throw std::runtime_error(function_name + ". The state is of another scene.");
                _set_named_state(m_, d_, state.elements);
                d_->time = state.time;
            }
            for (const auto& [name, data] : state.welds)
                if (const int id = mj_name2id(m_, mjOBJ_EQUALITY, name.c_str()); id >= 0 && _is_body_weld(id))
                    std::copy(data.begin(), data.end(), m_->eq_data + mjNEQDATA * id);
            for (const auto& [name, site] : state.sites)
            {
                const int id = mj_name2id(m_, mjOBJ_SITE, name.c_str());
                if (id < 0 || _body_of_site(id) != site.body)
                    continue;
                std::copy(site.pos.begin(), site.pos.end(), m_->site_pos + 3 * id);
                std::copy(site.quat.begin(), site.quat.end(), m_->site_quat + 4 * id);
                m_->site_sameframe[id] = site.sameframe;
            }
            // Update the body and site poses, etc. to match the state
            mj_forward(m_, d_);
            perturb_force_applied_ = false;
            _record_event(RecordedEvent::Type::CLEAR);
            drawings_version_++;  // the harnesses
            _clear_trails();  // as in reset(): the time and the positions jump
            particles_.clear(d_->time);
            signals_.clear();
            _anchor_real_time();

            std::lock_guard<std::mutex> lock(command_mutex_);
            std::fill(command_pending_.begin(), command_pending_.end(), 0);
            if (same_scene)
            {
                motor_commands_ = state.motor_commands;
                motor_command_active_ = state.motor_command_active;
            }
            else
                for (int i = 0; i < m_->nu; i++)
                {
                    const std::string joint = _joint_of_actuator(i);
                    const auto it = joint.empty() ? state.actuators.end() : state.actuators.find(joint);
                    if (it == state.actuators.end())
                        continue;
                    motor_commands_[i] = state.motor_commands[it->second];
                    motor_command_active_[i] = state.motor_command_active[it->second];
                }
            for (auto& [name, harness] : harnesses_)
                if (const auto it = state.harnesses.find(name); it != state.harnesses.end())
                {
                    const int body = harness.body;
                    harness = it->second;
                    harness.body = body;
                }
            external_wrenches_.clear();
            for (const auto& [name, wrench] : state.external_wrenches)
                if (const int body = mj_name2id(m_, mjOBJ_BODY, name.c_str()); body > 0)
                {
                    external_wrenches_[name] = wrench;
                    external_wrenches_[name].body = body;
                }
        });
    }

    /**
     * @brief initialize opens the window (only the first time; then it updates its title) and
     *        creates the scene and GPU context for the current model.
     * @param width
     * @param height
     * @param title
     */
    void initialize(const int &width, const int &height, const std::string& title)
    {
        if (!window_)
        {
            _acquire_glfw();
            set_window_class_hints(editor_enabled_ ? EDITOR_WINDOW_CLASS : WINDOW_CLASS);
            window_ =  glfwCreateWindow(width, height, title.c_str(), nullptr, nullptr);
            set_window_class_hints("");  // the program can create its own windows
            if (window_ == nullptr)
                throw std::runtime_error("Error in window()");
            protect_context(window_);
            set_window_icon(window_);
            if (starts_maximized_)
                glfwMaximizeWindow(window_);  // GNOME ignores the hint GLFW_MAXIMIZED, with which it would be created

            // Store this pointer for callbacks
            glfwSetWindowUserPointer(window_, this);

            glfwMakeContextCurrent(window_);

            // Set callbacks using static wrapper functions
            glfwSetMouseButtonCallback(window_, &Impl::mouse_button_callback);
            glfwSetCursorPosCallback(window_, &Impl::mouse_move_callback);
            glfwSetScrollCallback(window_, &Impl::scroll_callback);
            glfwSetKeyCallback(window_, &Impl::key_callback);
            glfwSetCharCallback(window_, &Impl::char_callback);
            glfwSetWindowFocusCallback(window_, &Impl::focus_callback);
            glfwSetDropCallback(window_, &Impl::drop_callback);
        }
        else
            glfwSetWindowTitle(window_, title.c_str());  // the title can have the name of the model
        glfwMakeContextCurrent(window_);

        // Reduce geometry quality
        //opt_.quality = mjQUALITY_LOW;       // Lowest quality settings


        // initialize visualization data structures
        mjv_defaultScene(&scn_);
        mjr_defaultContext(&con_);




        // Create scene and context
        mjv_makeScene(m_, &scn_, _scene_capacity());
        mjr_makeContext(m_, &con_, mjFONTSCALE_150);
        preview_.make_textures(con_);
        preview_.update(m_);
        std::copy(effects_.begin(), effects_.end(), scn_.flags);
        scn_.flags[mjRND_WIREFRAME] = view_mode_ == VIEW_MODE::WIREFRAME ? 1 : 0;
        _apply_visual_settings();

        int framebuffer_width, framebuffer_height;
        glfwGetFramebufferSize(window_, &framebuffer_width, &framebuffer_height);
        framebuffer_width_ = framebuffer_width;
        framebuffer_height_ = framebuffer_height;
        _read_pixel_scale();
        int screen_width, screen_height;
        glfwGetWindowSize(window_, &screen_width, &screen_height);
        screen_width_ = screen_width;
        screen_height_ = screen_height;
        if (gui_enabled_)
            _create_gui();

        last_time_ = std::chrono::high_resolution_clock::now();
        _start_viewer();
    }

    /**
     * @brief _apply_visual_settings sets the visual settings of the simulator in the model
     *        (needed again after mj_recompile(), which takes them from the specification).
     */
    void _apply_visual_settings()
    {
        //// bodyframe axis width and length
        m_->vis.scale.framewidth = 0.05;
        m_->vis.scale.framelength = 1;
        // What is drawn on the scene (frames, except those of the sites, joints, centers of mass, contacts...) has the size of the robots or, without them, of
        // the objects, unless the model sets it (<statistic meansize>). If nothing moves, e.g., in a room, it is not larger than
        // that of a scene without bodies
        constexpr double LARGEST_FIXED = 0.2;  // m
        const double size = moving_body_sizes(m_, find_environments(m_), robot_sizes_);
        if (std::isnan(spec_->stat.meansize))
        {
            m_->stat.meansize = size > 0 ? size : std::min<double>(m_->stat.meansize, LARGEST_FIXED);
        }
    }

    /**
     * @brief _for_each_state calls f(name, values, size) with the state of each element of a model: of the joints, the
     *        actuators, the kinematic bodies and the equalities. The names do not depend on the other elements that the
     *        model has, unless they have no name: those are counted from the closest element with a name.
     */
    template <typename F>
    static void _for_each_state(const mjModel* m, mjData* d, const F& f)
    {
        std::map<std::string, int> count;
        auto name_of = [&](const mjtObj& type, const int& id, const std::string& owner) {
            if (const char* name = mj_id2name(m, type, id))
                return std::string(mju_type2Str(type)) + " " + name;
            const std::string unnamed = std::string(mju_type2Str(type)) + " of (" + owner + ") ";
            return unnamed + std::to_string(count[unnamed]++);
        };
        std::vector<std::string> bodies, joints;
        for (int i = 0; i < m->nbody; i++)
        {
            bodies.push_back(name_of(mjOBJ_BODY, i, i > 0 ? bodies[m->body_parentid[i]] : ""));
            if (const int mocap = m->body_mocapid[i]; mocap >= 0)
            {
                f(bodies.back() + " position", d->mocap_pos + 3 * mocap, 3);
                f(bodies.back() + " orientation", d->mocap_quat + 4 * mocap, 4);
            }
        }
        for (int j = 0; j < m->njnt; j++)
        {
            const int nq = m->jnt_type[j] == mjJNT_FREE ? 7 : (m->jnt_type[j] == mjJNT_BALL ? 4 : 1);
            const int nv = m->jnt_type[j] == mjJNT_FREE ? 6 : (m->jnt_type[j] == mjJNT_BALL ? 3 : 1);
            joints.push_back(name_of(mjOBJ_JOINT, j, bodies[m->jnt_bodyid[j]]));
            f(joints.back() + " position", d->qpos + m->jnt_qposadr[j], nq);
            f(joints.back() + " velocity", d->qvel + m->jnt_dofadr[j], nv);
            f(joints.back() + " force", d->qfrc_applied + m->jnt_dofadr[j], nv);
            f(joints.back() + " warm start", d->qacc_warmstart + m->jnt_dofadr[j], nv);
        }
        for (int a = 0; a < m->nu; a++)
        {
            const bool of_joint = m->actuator_trntype[a] == mjTRN_JOINT || m->actuator_trntype[a] == mjTRN_JOINTINPARENT;
            const std::string name = name_of(mjOBJ_ACTUATOR, a, of_joint ? joints[m->actuator_trnid[2 * a]] : "");
            f(name + " control", d->ctrl + a, 1);
            if (m->actuator_actnum[a] > 0)
                f(name + " activation", d->act + m->actuator_actadr[a], m->actuator_actnum[a]);
        }
        for (int i = 0; i < m->neq; i++)
        {
            const bool of_bodies = m->eq_objtype[i] == mjOBJ_BODY && m->eq_obj1id[i] >= 0;
            const std::string name = name_of(mjOBJ_EQUALITY, i, of_bodies ? bodies[m->eq_obj1id[i]] : "");
            mjtNum active = d->eq_active[i];
            f(name + " active", &active, 1);
            d->eq_active[i] = active != 0;
        }
    }

    static std::map<std::string, std::vector<mjtNum>> _named_state(const mjModel* m, mjData* d)
    {
        std::map<std::string, std::vector<mjtNum>> state;
        _for_each_state(m, d, [&](const std::string& name, const mjtNum* values, const int& size) {
            std::vector<mjtNum>& kept = state[name];
            kept.resize(size);
            mju_copy(kept.data(), values, size);
        });
        return state;
    }

    static void _set_named_state(const mjModel* m, mjData* d, const std::map<std::string, std::vector<mjtNum>>& state)
    {
        _for_each_state(m, d, [&](const std::string& name, mjtNum* values, const int& size) {
            if (const auto it = state.find(name); it != state.end() && static_cast<int>(it->second.size()) == size)
                mju_copy(values, it->second.data(), size);
        });
    }

    /**
     * @brief _state_with_new_names gives the values of _named_state() the names that an edit gave to their elements, and leaves out
     *        those of the elements that it removed (another one can have their name).
     */
    static NamedState _state_with_new_names(const NamedState& state, const SceneBuilder::Impl& scene)
    {
        // The element that has the values: "joint elbow position", or "joint of (body link) 0 position" if it has no name
        auto names_of_type = [&scene](const mjtObj& type) -> const std::map<std::string, std::string>* {
            if (type == mjOBJ_BODY)
                return &scene.renamed_bodies_;
            const auto it = scene.renamed_elements_.find(type);
            return it == scene.renamed_elements_.end() ? nullptr : &it->second;
        };
        NamedState result;
        for (const auto& [key, values] : state)
        {
            std::string new_key = key;
            bool removed = false;
            for (const mjtObj& type : {mjOBJ_BODY, mjOBJ_JOINT, mjOBJ_ACTUATOR, mjOBJ_EQUALITY})
            {
                const std::string start = std::string(mju_type2Str(type)) + " ";
                const std::size_t open = key.find(" of (" + start);
                std::size_t begin = 0, end = std::string::npos;
                if (open != std::string::npos && key.rfind(")") != std::string::npos)
                {
                    begin = open + 5 + start.size();
                    end = key.rfind(")");
                }
                else if (key.rfind(start, 0) == 0 && key.rfind(start + "of (", 0) != 0)
                {
                    begin = start.size();
                    for (const char* value : {" position", " orientation", " velocity", " force", " warm start", " control",
                                              " activation", " active"})
                        if (const std::string text = value; key.size() > begin + text.size()
                                                            && key.compare(key.size() - text.size(), text.size(), text) == 0)
                            end = key.size() - text.size();
                }
                if (end == std::string::npos || end < begin)
                    continue;
                const std::string name = key.substr(begin, end - begin);
                std::string new_name = name;
                if (const auto* renamed = names_of_type(type))
                    for (const auto& [to, from] : *renamed)
                        if (from == name)
                            new_name = to;
                removed = new_name == name && scene.was_removed(type, name);
                new_key = key.substr(0, begin) + new_name + key.substr(end);
                break;
            }
            if (!removed)
                result[new_key] = values;
        }
        return result;
    }

    /**
     * @brief recompile applies the edits of the specification to the model, keeping the state
     *        (mj_recompile()). Elements that did not exist before start at their "home"
     *        configuration, and the site poses set with set_site_pose() and the commands are kept.
     *
     * The threads can keep running: the physics thread and the viewer wait for the locks, and those of the program that
     * call the methods with use_model(), for the new model (a few milliseconds, or more with large meshes).
     * @param rebuild_gpu_context True if the edit added or removed GPU resources (textures,
     *        meshes, ...): the viewer must be stopped, since the context is rebuilt in this thread.
     * @param restored To go back to a previous specification: the model compiled from it, which replaces the current
     *        one (nullptr: compile the edited specification). This object then owns it.
     * @param restored_state The state of the elements that the current model does not have.
     */
    void recompile(const SceneBuilder::Impl& scene, const bool& rebuild_gpu_context,
                   mjModel* restored = nullptr, const std::map<std::string, std::vector<mjtNum>>& restored_state = {})
    {
        // The threads of the program wait for the new model. From here, so that what they change is not lost (e.g., the
        // poses of the sites, which are kept below)
        const ModelLock::Change model_change(model_lock_);
        auto names_of = [this](const mjtObj& type, const int& count) {
            std::set<std::string> names;
            for (int i = 0; i < count; i++)
                if (const char* name = mj_id2name(m_, type, i))
                    names.insert(name);
            return names;
        };
        const std::set<std::string> old_joints = names_of(mjOBJ_JOINT, m_->njnt);
        const std::set<std::string> old_bodies = names_of(mjOBJ_BODY, m_->nbody);
        const std::set<std::string> old_actuators = names_of(mjOBJ_ACTUATOR, m_->nu);
        struct SitePose { std::vector<mjtNum> pos, quat; mjtByte sameframe; };
        std::map<std::string, SitePose> site_poses;
        for (int i = 0; i < m_->nsite; i++)
            if (const char* name = mj_id2name(m_, mjOBJ_SITE, i))
                site_poses[name] = {{m_->site_pos + 3 * i, m_->site_pos + 3 * i + 3},
                                    {m_->site_quat + 4 * i, m_->site_quat + 4 * i + 4},
                                    m_->site_sameframe[i]};
        // The relative poses of the welds, set with set_weld_enabled(). MuJoCo keeps which ones are enabled.
        std::map<std::string, std::vector<mjtNum>> weld_data;
        for (int i = 0; i < m_->neq; i++)
            if (const char* name = mj_id2name(m_, mjOBJ_EQUALITY, i); name && _is_body_weld(i))
                weld_data[name].assign(m_->eq_data + mjNEQDATA * i, m_->eq_data + mjNEQDATA * (i + 1));
        const double old_timestep = m_->opt.timestep;
        // The joint of each actuator (the commands are given by joint), and its new actuator
        auto joint_of_actuator = [this](const int& i) -> std::string {
            if (m_->actuator_trntype[i] != mjTRN_JOINT && m_->actuator_trntype[i] != mjTRN_JOINTINPARENT)
                return "";
            const char* name = mj_id2name(m_, mjOBJ_JOINT, m_->actuator_trnid[2 * i]);
            return name ? name : "";
        };
        std::vector<std::string> old_actuator_joints;
        for (int i = 0; i < m_->nu; i++)
            old_actuator_joints.push_back(joint_of_actuator(i));

        // The viewer keeps the id of its camera and of the selected body, which can change: they are
        // found again by name (an unnamed element, only if there is still an unnamed one with its id)
        auto all_names_of = [this](const mjtObj& type, const int& count) {
            std::vector<std::string> names;
            for (int i = 0; i < count; i++)
            {
                const char* name = mj_id2name(m_, type, i);
                names.push_back(name ? name : "");
            }
            return names;
        };
        const std::vector<std::string> old_camera_names = all_names_of(mjOBJ_CAMERA, m_->ncam);
        const std::vector<std::string> old_body_names = all_names_of(mjOBJ_BODY, m_->nbody);
        auto new_id = [this](const mjtObj& type, const int& count, const std::vector<std::string>& old_names,
                             const int& old_id) {
            if (old_id < 0 || old_id >= static_cast<int>(old_names.size()))
                return -1;
            if (!old_names[old_id].empty())
                return mj_name2id(m_, type, old_names[old_id].c_str());
            return old_id < count && !mj_id2name(m_, type, old_id) ? old_id : -1;
        };

        // Lock order: viewer_mutex_ before physics_mutex_
        std::unique_lock<std::mutex> viewer_lock(viewer_mutex_, std::defer_lock);
        if (window_)
            viewer_lock.lock();
        std::lock_guard<std::mutex> lock(physics_mutex_);
        // First the structure, which also creates the pending keyframes, then the keyframes (same
        // layout). The changes were checked on a copy, but this can still fail (e.g., MuJoCo finds a renamed
        // element in the copy of a tendon, but not in the tendon), and then it deletes the model and the data:
        // they are kept to go on with them.
        struct Previous
        {
            mjModel* model;
            mjData* data;
            ~Previous()
            {
                if (data) mj_deleteData(data);
                if (model) mj_deleteModel(model);
            }
        } previous{restored ? nullptr : mj_copyModel(nullptr, m_), nullptr};
        previous.data = previous.model ? mj_copyData(nullptr, m_, d_) : nullptr;
        if (!previous.data && !restored)
            throw std::runtime_error("Failed to copy the model before changing the scene.");
        auto apply = [&]() {
            if (mj_recompile(spec_, vfs_.get(), m_, d_) == 0)
                return;
            m_ = std::exchange(previous.model, nullptr);
            d_ = std::exchange(previous.data, nullptr);
            throw std::runtime_error(std::string("Failed to apply the changes to the scene: ") + mjs_getError(spec_));
        };
        // A body moved with attach_body() is a new one for MuJoCo
        std::map<std::string, std::vector<mjtNum>> attached_state;
        if (!restored && !scene.attached_bodies_.empty())
            attached_state = _state_with_new_names(_named_state(m_, d_), scene);
        if (restored)
        {
            mjData* data = mj_makeData(restored);
            if (!data)
            {
                mj_deleteModel(restored);
                throw std::runtime_error("Failed to allocate the data of the scene.");
            }
            // The current state, and the previous one of what comes back
            std::map<std::string, std::vector<mjtNum>> state = restored_state;
            for (const auto& [name, values] : _named_state(m_, d_))
                state[name] = values;
            _set_named_state(restored, data, state);
            data->time = d_->time;
            previous.model = std::exchange(m_, restored);
            previous.data = std::exchange(d_, data);
        }
        else
        {
            apply();
            scene.fix_keyframes(spec_, m_);
            apply();
            _set_named_state(m_, d_, attached_state);
        }
        _apply_visual_settings();
        // Follow the surviving bodies, not the ids that a new object might now have.
        if (!scene_eyes_.empty())
        {
            SceneEyes eyes(m_->nbody), saved;
            int local = 0;
            if (local_view_ && !local_view_->eyes.empty())
                saved.resize(m_->nbody);
            for (int b = 1; b < m_->nbody; b++)
            {
                const char* name = mj_id2name(m_, mjOBJ_BODY, b);
                if (!name || scene.was_removed(mjOBJ_BODY, name))
                    continue;
                const auto renamed = scene.renamed_bodies_.find(name);
                const char* before = renamed == scene.renamed_bodies_.end() ? name : renamed->second.c_str();
                const int old = mj_name2id(previous.model, mjOBJ_BODY, before);
                if (old > 0)
                {
                    eyes[b] = scene_eyes_[old];
                    if (local_view_ && old == local_view_->body)
                        local = b;
                    if (!saved.empty())
                        saved[b] = local_view_->eyes[old];
                }
            }
            if (local_view_)
            {
                if (!saved.empty())
                    update_scene_eyes(m_, saved);
                local_view_->eyes = std::move(saved);
                local_view_->body = local;
            }
            update_scene_eyes(m_, eyes, local);
            scene_eyes_ = std::move(eyes);
            if (local_view_ && !local)
                _leave_local_view();
        }
        // The body ids can change: stop dragging any body
        mjv_defaultPerturb(&pert_);
        mju_zero(d_->xfrc_applied, 6 * m_->nbody);
        perturb_force_applied_ = false;
        gizmo_hold_ = GizmoHold();
        joint_hold_ = JointHold();
        plot_sources_.clear();
        if (gui_)
            plot_sources_ = gui_->update_plots(m_);

        // The sizes of the model changed
        {
            std::lock_guard<std::mutex> state_lock(state_mutex_);
            mj_deleteData(snapshot_);
            snapshot_ = mj_makeData(m_);
            snapshot_contacts_.clear();
        }
        _free_dynamics_data();
        // What the program or the GUI has by the name of a body goes with it to its new name
        auto follow_names = [&scene](auto& items) {
            std::vector<std::pair<std::string, std::remove_reference_t<decltype(items.begin()->second)>>> renamed;
            for (const auto& [new_name, old_name] : scene.renamed_bodies_)
                if (auto item = items.extract(old_name))
                    renamed.emplace_back(new_name, std::move(item.mapped()));
            for (auto& [name, item] : renamed)
                items.insert_or_assign(name, std::move(item));
        };
        {
            std::lock_guard<std::mutex> command_lock(command_mutex_);
            // The actuator ids can change: keep the motor commands, and the commands written after the
            // last step, of the actuators whose joint is still there
            std::map<std::string, int> new_actuators;
            for (int i = 0; i < m_->nu; i++)
                new_actuators.try_emplace(joint_of_actuator(i), i);  // the first one, as the commands use
            std::vector<mjtNum> command_ctrl(m_->nu, 0);
            std::vector<char> command_pending(m_->nu, 0);
            std::vector<MotorCommand> motor_commands(m_->nu);
            std::vector<char> motor_command_active(m_->nu, 0);
            for (std::size_t i = 0; i < old_actuator_joints.size(); i++)
            {
                if (!command_pending_[i] && !motor_command_active_[i])
                    continue;
                std::string joint = old_actuator_joints[i];
                if (const auto renamed = scene.renamed_elements_.find(mjOBJ_JOINT); renamed != scene.renamed_elements_.end())
                    for (const auto& [new_name, old_name] : renamed->second)
                        if (old_name == joint)
                        {
                            joint = new_name;
                            break;
                        }
                const auto it = new_actuators.find(joint);
                if (it == new_actuators.end() || scene.was_removed(mjOBJ_JOINT, joint))
                    continue;
                command_ctrl[it->second] = command_ctrl_[i];
                command_pending[it->second] = command_pending_[i];
                motor_commands[it->second] = motor_commands_[i];
                motor_command_active[it->second] = motor_command_active_[i];
            }
            command_ctrl_ = std::move(command_ctrl);
            command_pending_ = std::move(command_pending);
            motor_commands_ = std::move(motor_commands);
            motor_command_active_ = std::move(motor_command_active);
            // The body ids can change: the harnesses whose body was removed are removed too
            follow_names(harnesses_);
            follow_names(external_wrenches_);
            for (auto it = external_wrenches_.begin(); it != external_wrenches_.end();)
            {
                it->second.body = mj_name2id(m_, mjOBJ_BODY, it->first.c_str());
                const bool keep = it->second.body > 0 && !scene.was_removed(mjOBJ_BODY, it->first);
                it = keep ? std::next(it) : external_wrenches_.erase(it);
            }
            for (auto it = harnesses_.begin(); it != harnesses_.end();)
            {
                it->second.body = mj_name2id(m_, mjOBJ_BODY, it->first.c_str());
                const bool keep = it->second.body > 0 && !scene.was_removed(mjOBJ_BODY, it->first);
                it = keep ? std::next(it) : harnesses_.erase(it);
            }
            xfrc_before_wrenches_.assign(6 * m_->nbody, 0);
        }
        for (const mjtObj& type : LAYER_TYPES)
        {
            const auto names_of = [&type](const auto& bodies, const auto& elements) {
                if (type == mjOBJ_BODY)
                    return bodies;
                const auto it = elements.find(type);
                return it == elements.end() ? std::map<std::string, std::string>() : it->second;
            };
            body_layers_.follow_edit(m_, type, names_of(scene.renamed_bodies_, scene.renamed_elements_),
                                     names_of(scene.copied_bodies_, scene.copied_elements_),
                                     [&scene, &type](const std::string& name) { return scene.was_removed(type, name); });
        }
        {
            // The same with the centers of mass and the support polygons
            auto update_bodies = [&](auto& items) {
                follow_names(items);
                for (auto it = items.begin(); it != items.end();)
                {
                    it->second.body = mj_name2id(m_, mjOBJ_BODY, it->first.c_str());
                    const bool keep = it->second.body > 0 && !scene.was_removed(mjOBJ_BODY, it->first);
                    it = keep ? std::next(it) : items.erase(it);
                }
            };
            {
                std::lock_guard<std::mutex> centers_lock(centers_of_mass_mutex_);
                update_bodies(centers_of_mass_);
            }
            std::lock_guard<std::mutex> polygons_lock(support_polygons_mutex_);
            update_bodies(support_polygons_);
        }
        {
            // The body and site ids can change. The trails whose source was removed stay as they are.
            std::lock_guard<std::mutex> trajectories_lock(trajectories_mutex_);
            const auto new_name_of = [](const std::map<std::string, std::string>& renamed, const std::string& name) {
                for (const auto& [new_name, old_name] : renamed)
                    if (old_name == name)
                        return new_name;
                return name;
            };
            _for_each_trajectory([&](Trajectory& t) {
                if (!t.has_source || t.source == TRAIL_SOURCE::REFERENCE_FRAME)
                    return;
                t.source_name = new_name_of(t.source == TRAIL_SOURCE::BODY ? scene.renamed_bodies_ : scene.renamed_sites_,
                                            t.source_name);
                const mjtObj type = t.source == TRAIL_SOURCE::BODY ? mjOBJ_BODY : mjOBJ_SITE;
                t.source_id = mj_name2id(m_, type, t.source_name.c_str());
                t.has_source = t.source_id >= 0 && !scene.was_removed(type, t.source_name);
            });
            for (const bool of_site : {false, true})
                for (const auto& [new_name, old_name] : of_site ? scene.renamed_sites_ : scene.renamed_bodies_)
                    if (auto trail = trajectories_.extract(gui_trail_name(of_site, old_name)))
                    {
                        trail.key() = gui_trail_name(of_site, new_name);
                        trajectories_.insert(std::move(trail));
                    }
            particles_.update_sources([&](Particles::Source& source) {
                if (source.source == TRAIL_SOURCE::REFERENCE_FRAME)
                    return true;
                const bool of_body = source.source == TRAIL_SOURCE::BODY;
                const mjtObj type = of_body ? mjOBJ_BODY : mjOBJ_SITE;
                source.source_name = new_name_of(of_body ? scene.renamed_bodies_ : scene.renamed_sites_, source.source_name);
                return mj_name2id(m_, type, source.source_name.c_str()) >= 0 && !scene.was_removed(type, source.source_name);
            });
            particles_.release_confetti();
            for (const auto& [name, piece] : scene.cut_pieces_)
                particles_.cut_drawn_body(piece.from, name, {piece.normal[0], piece.normal[1], piece.normal[2]}, piece.distance,
                                          {piece.position[0], piece.position[1], piece.position[2]});
            particles_.update_drawn_bodies([&](const std::string& old_name) {
                const std::string name = new_name_of(scene.renamed_bodies_, old_name);
                return scene.was_removed(mjOBJ_BODY, name) ? -1 : mj_name2id(m_, mjOBJ_BODY, name.c_str());
            });
            // Those of the GUI are edited with their body: they are removed with it
            std::erase_if(trajectories_, [](const auto& t) { return !t.second.has_source && is_gui_trail(t.first); });
        }
        max_steps_per_tick_ = max_steps_per_tick(m_->opt.timestep);
        if (m_->opt.timestep != old_timestep)
            physics_thread_.reset();  // its period is the timestep (edit_scene() stopped it)
        {
            std::lock_guard<std::mutex> lookup_lock(lookup_mutex_);
            handles_map_.clear();
            actuator_map_.clear();
        }

        // Reset values of the welds, and their relative poses
        eq_data0_.assign(m_->eq_data, m_->eq_data + mjNEQDATA * m_->neq);
        for (int i = 0; i < m_->neq; i++)
        {
            const char* name = mj_id2name(m_, mjOBJ_EQUALITY, i);
            const auto it = name ? weld_data.find(name) : weld_data.end();
            if (it != weld_data.end() && _is_body_weld(i) && !scene.was_removed(mjOBJ_EQUALITY, name))
                std::copy(it->second.begin(), it->second.end(), m_->eq_data + mjNEQDATA * i);
        }

        // Reset values of the sites, and the poses set with set_site_pose()
        site_pos0_.assign(m_->site_pos, m_->site_pos + 3 * m_->nsite);
        site_quat0_.assign(m_->site_quat, m_->site_quat + 4 * m_->nsite);
        site_sameframe0_.assign(m_->site_sameframe, m_->site_sameframe + m_->nsite);
        for (int i = 0; i < m_->nsite; i++)
        {
            const char* name = mj_id2name(m_, mjOBJ_SITE, i);
            const auto renamed = name ? scene.renamed_sites_.find(name) : scene.renamed_sites_.end();
            auto it = name ? site_poses.find(renamed != scene.renamed_sites_.end() ? renamed->second : name)
                           : site_poses.end();
            if (it == site_poses.end() || scene.was_removed(mjOBJ_SITE, name) || scene.attached_sites_.count(name))
                continue;  // a new site, or one with a new pose (attach_site())
            std::copy(it->second.pos.begin(), it->second.pos.end(), m_->site_pos + 3 * i);
            std::copy(it->second.quat.begin(), it->second.quat.end(), m_->site_quat + 4 * i);
            m_->site_sameframe[i] = it->second.sameframe;
        }

        // New elements start at their home configuration (new objects are already at their pose)
        const int home = mj_name2id(m_, mjOBJ_KEY, SceneBuilder::Impl::home_keyframe_name_);
        auto is_new_name = [&scene](const mjtObj& type, const std::set<std::string>& old_names, const char* name) {
            const auto elements = scene.renamed_elements_.find(type);
            const bool renamed = type == mjOBJ_BODY ? scene.renamed_bodies_.count(name) > 0
                                                    : elements != scene.renamed_elements_.end() && elements->second.count(name) > 0;
            return (!old_names.count(name) && !renamed) || scene.was_removed(type, name);
        };
        if (home >= 0 && !restored)
        {
            const mjtNum* key_qpos = m_->key_qpos + home * m_->nq;
            for (int j = 0; j < m_->njnt; j++)
            {
                const char* joint_name = mj_id2name(m_, mjOBJ_JOINT, j);
                const char* body_name = mj_id2name(m_, mjOBJ_BODY, m_->jnt_bodyid[j]);
                const bool is_new = m_->jnt_type[j] == mjJNT_FREE
                                    ? (body_name && is_new_name(mjOBJ_BODY, old_bodies, body_name))
                                    : (joint_name && is_new_name(mjOBJ_JOINT, old_joints, joint_name));
                if (!is_new)
                    continue;
                const int adr = m_->jnt_qposadr[j];
                const int size = m_->jnt_type[j] == mjJNT_FREE ? 7 : (m_->jnt_type[j] == mjJNT_BALL ? 4 : 1);
                std::copy(key_qpos + adr, key_qpos + adr + size, d_->qpos + adr);
            }
            for (int a = 0; a < m_->nu; a++)
            {
                const char* actuator_name = mj_id2name(m_, mjOBJ_ACTUATOR, a);
                if (actuator_name && is_new_name(mjOBJ_ACTUATOR, old_actuators, actuator_name))
                    d_->ctrl[a] = m_->key_ctrl[home * m_->nu + a];
            }
        }
        for (const auto& [name, piece] : scene.cut_pieces_)
            _place_piece(name, piece);
        mj_forward(m_, d_);
        if (state_recorder_)
            _continue_state_recording();
        if (simulation_running_)
            _publish_state();
        _update_sensor_layer();
        _update_measurement_layer();

        if (window_)
        {
            // The GPU context holds the textures, meshes, etc. of the model
            if (rebuild_gpu_context || scn_.maxgeom < _scene_capacity())
            {
                // The new scene keeps the rendering flags of the old one (set by the program or in the GUI)
                std::array<mjtByte, mjNRNDFLAG> flags;
                std::copy(scn_.flags, scn_.flags + mjNRNDFLAG, flags.begin());
                mjv_freeScene(&scn_);
                mjv_defaultScene(&scn_);
                mjv_makeScene(m_, &scn_, _scene_capacity());
                std::copy(flags.begin(), flags.end(), scn_.flags);
            }
            if (rebuild_gpu_context)
            {
                mjr_freeContext(&con_);
                mjr_defaultContext(&con_);
                mjr_makeContext(m_, &con_, mjFONTSCALE_150);
                preview_.make_textures(con_);
            }
            preview_.update(m_);
            auto follow_camera = [&](mjvCamera& camera, std::string& tracked) {
                for (const auto& [new_name, old_name] : scene.renamed_bodies_)
                    if (tracked == old_name)
                    {
                        tracked = new_name;
                        break;
                    }
                const int body_id = tracked.empty()
                                    ? -1 : mj_name2id(m_, mjOBJ_BODY, tracked.c_str());
                if (camera.type == mjCAMERA_TRACKING)
                {
                    if (body_id >= 0)
                        camera.trackbodyid = body_id;
                    else
                    {
                        camera.type = mjCAMERA_FREE;
                        camera.trackbodyid = -1;
                        tracked.clear();
                    }
                }
                else if (camera.type == mjCAMERA_FIXED)
                {
                    // A camera of the model, chosen in the GUI. If it was removed, the view is free again:
                    // MuJoCo exits the program when it draws from a camera that does not exist.
                    camera.fixedcamid = new_id(mjOBJ_CAMERA, m_->ncam, old_camera_names, camera.fixedcamid);
                    if (camera.fixedcamid < 0)
                        camera.type = mjCAMERA_FREE;
                }
            };
            follow_camera(cam_, camera_tracking_body_);
            if (local_view_)
                follow_camera(local_view_->camera, local_view_->tracked);
            if (gui_)
                gui_->update_body_ids([&](const int& body) {
                    for (const auto& [new_name, old_name] : scene.renamed_bodies_)
                        if (body < static_cast<int>(old_body_names.size()) && old_body_names[body] == old_name)
                            return mj_name2id(m_, mjOBJ_BODY, new_name.c_str());
                    return new_id(mjOBJ_BODY, m_->nbody, old_body_names, body);
                });
        }
    }

    /**
     * @brief _place_piece puts a piece of an object, which was just cut, where it was in the object, and with its velocity. The caller
     *        must hold physics_mutex_.
     */
    void _place_piece(const std::string& name, const SceneBuilder::Impl::CutPiece& piece)
    {
        const int id = mj_name2id(m_, mjOBJ_BODY, name.c_str());
        const int from = mj_name2id(m_, mjOBJ_BODY, piece.from.c_str());
        if (id < 0 || from < 0 || m_->body_jntnum[id] != 1 || m_->jnt_type[m_->body_jntadr[id]] != mjJNT_FREE)
            return;
        mj_kinematics(m_, d_);
        mj_comPos(m_, d_);
        mj_comVel(m_, d_);
        mjtNum offset[3], velocity[6];  // angular, linear
        mju_mulMatVec3(offset, d_->xmat + 9 * from, piece.position.data());
        mj_objectVelocity(m_, d_, mjOBJ_XBODY, from, velocity, 0);
        mjtNum* qpos = d_->qpos + m_->jnt_qposadr[m_->body_jntadr[id]];
        mjtNum* qvel = d_->qvel + m_->jnt_dofadr[m_->body_jntadr[id]];
        mju_add3(qpos, d_->xpos + 3 * from, offset);
        mju_copy4(qpos + 3, d_->xquat + 4 * from);
        mju_cross(qvel, velocity, offset);
        mju_addTo3(qvel, velocity + 3);
        mju_mulMatTVec3(qvel + 3, d_->xmat + 9 * from, velocity);  // the angular one is in the frame of the body
    }

    /**
     * @brief _cut_object cuts an object with a plane of the world (see Simulator::cut_object()). Main thread only.
     */
    std::string _cut_object(const std::string& name, const DQ& plane, const std::optional<Eigen::Vector4d>& inside)
    {
        const std::string function_name = "Bad call in Simulator::cut_object";
        if (!is_plane(plane))
            throw std::invalid_argument(function_name + ". The plane must be n + E_*d, with a unit normal n!");
        _check_not_replaying("cut_object");
        Eigen::Vector3d normal = plane.P().vec3();
        double distance = plane.D().q(0);
        {
            // The plane in the frame of the object, where get_body_pose() says that it is
            std::lock_guard<std::mutex> lock(physics_mutex_);
            const int id = mj_name2id(m_, mjOBJ_BODY, name.c_str());
            if (id <= 0)
                throw std::invalid_argument(function_name + ". There is no object \"" + name + "\" in the scene.");
            distance -= mju_dot3(normal.data(), d_->xpos + 3 * id);
            const Eigen::Vector3d in_world = normal;
            mju_mulMatTVec3(normal.data(), d_->xmat + 9 * id, in_world.data());
        }
        const auto cut = SceneBuilder::Impl::prepare_cut(m_, name, normal, distance, function_name);
        if (!cut)
            return "";

        // A piece can be cut again: it belongs to the same object
        const auto object = std::find_if(cut_objects_.begin(), cut_objects_.end(),
                                         [&](const auto& x) { return x.first == name || x.second.pieces.count(name); });
        const bool is_new = object == cut_objects_.end();
        const std::string whole_name = is_new ? name : object->first;
        SceneBuilder::Impl::WholeObject whole;
        std::string piece;
        _edit_scene([&](SceneBuilder& scene) {
            const int id = mj_name2id(m_, mjOBJ_BODY, name.c_str());
            piece = scene.impl_->cut_object(name, *cut, m_, inside, is_new ? &whole : nullptr);
            // Where it starts: in the place of the object that has it now
            mjtNum pos[3], quat[4];
            mju_copy3(pos, m_->body_pos + 3 * id);
            mju_copy4(quat, m_->body_quat + 4 * id);
            if (const auto home = scene.impl_->home_free_pose_.find(name); home != scene.impl_->home_free_pose_.end())
            {
                std::copy(home->second.begin(), home->second.begin() + 3, pos);
                std::copy(home->second.begin() + 3, home->second.end(), quat);
            }
            else if (m_->body_parentid[id] != 0)
            {
                std::lock_guard<std::mutex> lock(physics_mutex_);
                mju_copy3(pos, d_->xpos + 3 * id);
                mju_copy4(quat, d_->xquat + 4 * id);
            }
            mjsBody* body = mjs_findBody(spec_, piece.c_str());
            mjtNum offset[3];
            mju_rotVecQuat(offset, scene.impl_->cut_pieces_.at(piece).position.data(), quat);
            mju_add3(body->pos, pos, offset);
            mju_copy4(body->quat, quat);
        }, nullptr, false);
        if (is_new)
            cut_objects_.insert_or_assign(name, CutObject{std::move(whole), {}});
        cut_objects_[whole_name].pieces.insert(piece);
        has_cut_objects_ = true;
        _forget_history();
        return piece;
    }

    /**
     * @brief _follow_cut_objects gives the objects that were cut, and their pieces, the names that an edit gave them.
     */
    void _follow_cut_objects(const SceneBuilder::Impl& scene)
    {
        if (cut_objects_.empty())
            return;
        auto new_name_of = [&scene](const std::string& name) {
            for (const auto& [new_name, old_name] : scene.renamed_bodies_)
                if (old_name == name)
                    return new_name;
            return name;
        };
        // Another object can have the name of one that was removed. The others stay, since undoing it brings them back
        auto is_another = [&](const std::string& name) {
            return scene.was_removed(mjOBJ_BODY, name) && mj_name2id(m_, mjOBJ_BODY, name.c_str()) > 0;
        };
        std::map<std::string, CutObject> objects;
        for (auto& [name, object] : cut_objects_)
        {
            CutObject renamed{std::move(object.whole), {}};
            for (const std::string& piece : object.pieces)
                if (const std::string now = new_name_of(piece); !is_another(now))
                    renamed.pieces.insert(now);
            if (const std::string now = new_name_of(name); !is_another(now))
                objects.insert_or_assign(now, std::move(renamed));
        }
        cut_objects_ = std::move(objects);
        has_cut_objects_ = !cut_objects_.empty();
    }

    /**
     * @brief _restore_cut_objects makes whole again the objects that were cut, for a reset. It changes the scene, so the main thread
     *        does it: if it is called from another one, or by a plugin, it is done later, in should_close_window(). The caller cannot
     *        hold use_model().
     */
    void _restore_cut_objects()
    {
        if (!has_cut_objects_ || replaying_)
            return;
        if (std::this_thread::get_id() != main_thread_ || plugins_.is_in_a_call())
        {
            restore_cut_objects_ = true;
            return;
        }
        restore_cut_objects_ = false;
        std::map<std::string, CutObject> objects = std::exchange(cut_objects_, {});
        has_cut_objects_ = false;
        try
        {
            _edit_scene([&](SceneBuilder& scene) {
                for (const auto& [name, object] : objects)
                {
                    for (const std::string& piece : object.pieces)
                        if (mjs_findBody(spec_, piece.c_str()))
                            scene.impl_->remove(mjOBJ_BODY, piece);
                    scene.impl_->restore_object(name, object.whole);
                }
            }, nullptr, false);
        }
        catch (const std::exception& e)
        {
            // E.g., the program removed its material. The simulation starts again anyway
            report_warning(std::string("The objects that were cut could not be made whole again: ") + e.what());
        }
        _forget_history();
    }

    void update_fps()
    {
        frame_count_++;
        auto  now = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double> elapsed = now - last_time_;
        if (elapsed.count() >= 1.0)
        {
            fps_ = frame_count_/elapsed.count();
            frame_count_ = 0;
            last_time_ = now;
        }
    }



    /**
     * @brief _scene_capacity returns how many geoms the scene of the window can have: those of the model, its sites with
     *        their frames (three geoms each), and the decorations (reference frames, joints, contacts, ...), which are more
     *        in a model with many robots.
     */
    int _scene_capacity() const
    {
        return 2000 + 3 * m_->ngeom + 4 * m_->nsite;
    }

    /**
     * @brief _acquire_decoration_geom returns the next free geom of the scene, initialized as a
     *        decoration (it mirrors MuJoCo's internal acquireGeom). The caller must increment
     *        scn_.ngeom once the geom is filled.
     * @return nullptr if the scene is full.
     */
    mjvGeom* _acquire_decoration_geom()
    {
        if (scn_.ngeom >= scn_.maxgeom)
        {
            if (!scene_full_warned_)
            {
                report_warning("The scene is full (" + std::to_string(scn_.maxgeom)
                               + " geoms), so some reference frames are not drawn.");
                scene_full_warned_ = true;
            }
            return nullptr;
        }
        mjvGeom* geom = scn_.geoms + scn_.ngeom;
        std::memset(geom, 0, sizeof(mjvGeom));
        mjv_initGeom(geom, mjGEOM_NONE, nullptr, nullptr, nullptr, nullptr);
        geom->objtype = mjOBJ_UNKNOWN;
        geom->objid = -1;
        geom->category = mjCAT_DECOR;
        geom->segid = scn_.ngeom;
        return geom;
    }

    /**
     * @brief _draw_reference_frame adds the geoms of a reference frame to the scene: one arrow per
     *        axis (x: red, y: green, z: blue) and, if enabled, a small sphere at the origin with the
     *        name of the frame as label.
     */
    void _draw_reference_frame(const std::string& name, const ReferenceFrame& frame)
    {
        static const float axis_rgb[3][3] = {{0.9f, 0.1f, 0.1f},
                                             {0.1f, 0.8f, 0.1f},
                                             {0.1f, 0.3f, 0.9f}};
        for (int axis = 0; axis < 3; axis++)
        {
            mjvGeom* geom = _acquire_decoration_geom();
            if (!geom)
                return;
            // The axis direction is the corresponding column of the rotation matrix
            mjtNum to[3];
            for (int k = 0; k < 3; k++)
                to[k] = frame.pos[k] + frame.axis_length * frame.mat[3 * k + axis];
            mjv_connector(geom, mjGEOM_ARROW, frame.axis_width, frame.pos, to);
            for (int k = 0; k < 3; k++)
                geom->rgba[k] = axis_rgb[axis][k];
            geom->rgba[3] = frame.opacity;
            geom->transparent = frame.opacity < 1.0f;
            scn_.ngeom++;
        }

        if (frame.show_label)
        {
            mjvGeom* geom = _acquire_decoration_geom();
            if (!geom)
                return;
            const mjtNum size[3] = {1.5 * frame.axis_width, 0, 0};
            const float rgba[4] = {0.9f, 0.9f, 0.9f, frame.opacity};
            mjv_initGeom(geom, mjGEOM_SPHERE, size, frame.pos, frame.mat, rgba);
            geom->transparent = frame.opacity < 1.0f;
            std::strncpy(geom->label, name.c_str(), sizeof(geom->label) - 1);
            geom->label[sizeof(geom->label) - 1] = '\0';
            scn_.ngeom++;
        }
    }

    /**
     * @brief _get_center_of_mass_markers returns the centers of mass to draw: those of
     *        add_center_of_mass() and, with set_center_of_mass_view(), those of all the robots (the
     *        kinematic trees with hinge, slide or ball joints). The caller must hold viewer_mutex_
     *        and physics_mutex_.
     */
    std::vector<CenterOfMassMarker> _get_center_of_mass_markers(const HiddenBodies& hidden)
    {
        std::vector<CenterOfMassMarker> markers;
        auto add = [&](const CenterOfMass& c) {
            if (is_hidden(hidden, c.body))
                return;
            CenterOfMassMarker& marker = markers.emplace_back();
            mju_copy3(marker.position, d_->subtree_com + 3 * c.body);
            marker.radius = c.radius;
            marker.opacity = c.opacity;
            marker.projected = c.projected;
            marker.projection_radius = c.projection_radius > 0 ? c.projection_radius : 0.6 * c.radius;
            if (c.projected)
                project_on_ground(m_, d_, m_->body_rootid[c.body], marker.position, marker.ground, marker.normal);
        };
        std::set<int> bodies;
        {
            std::lock_guard<std::mutex> lock(centers_of_mass_mutex_);
            for (const auto& [name, c] : centers_of_mass_)
            {
                add(c);
                bodies.insert(c.body);
            }
        }
        if (opt_.flags[mjVIS_COM])
            for (const RobotSize& robot : robot_sizes_)
            {
                if (bodies.count(robot.root))
                    continue;
                const double radius = marker_radius(center_size_, robot.mean, m_, 1.0);
                const double disc = marker_radius(projection_size_, robot.mean, m_, 0.6);
                add({robot.root, radius, 0.6, center_of_mass_projection_, disc});
            }
        return markers;
    }

    /**
     * @brief _get_support_polygon_markers returns the support polygons to draw: those of
     *        add_support_polygon() and, with set_support_polygon_view(), those of all the robots with a
     *        floating base. The caller must hold viewer_mutex_ and physics_mutex_.
     */
    std::vector<SupportPolygonMarker> _get_support_polygon_markers(const HiddenBodies& hidden)
    {
        std::vector<SupportPolygonMarker> markers;
        std::map<int, double> opacities;  // by body
        {
            std::lock_guard<std::mutex> lock(support_polygons_mutex_);
            for (const auto& [name, p] : support_polygons_)
                opacities[p.body] = p.opacity;
        }
        if (support_polygon_view_)
            for (int j = 0; j < m_->njnt; j++)
            {
                const int root = m_->body_rootid[m_->jnt_bodyid[j]];
                const bool is_floating = m_->body_jntnum[root] > 0
                                         && m_->jnt_type[m_->body_jntadr[root]] == mjJNT_FREE;
                if (m_->jnt_type[j] != mjJNT_FREE && is_floating)
                    opacities.try_emplace(root, SUPPORT_POLYGON_OPACITY);
            }
        if (opacities.empty())
            return markers;
        std::vector<BodyContact> contacts;
        find_contacts(m_, d_, contacts);
        for (const auto& [body, opacity] : opacities)
        {
            if (is_hidden(hidden, body))
                continue;
            SupportPolygonMarker marker{support_polygon(m_, contacts, body), opacity, false};
            marker.stable = stability_margin(marker.vertices, d_->subtree_com + 3 * body) >= 0;
            if (!marker.vertices.empty())
                markers.push_back(std::move(marker));
        }
        return markers;
    }

    /**
     * @brief _get_contacts returns the contacts of the scene, with the data that read_state() gives.
     */
    std::vector<BodyContact> _get_contacts(const mjData* d) const
    {
        if (d == snapshot_)
            return snapshot_contacts_;
        std::vector<BodyContact> contacts;
        find_contacts(m_, d, contacts);
        return contacts;
    }

    // The last geometries of each measurement, by its bodies. If the model changed, those that are not of the bodies are ignored
    mutable std::mutex measured_geoms_mutex_;
    mutable std::map<std::tuple<int, int, bool, bool>, std::array<int, 2>> measured_geoms_;

    /**
     * @brief _get_distance returns the distance between two bodies, with the data that read_state() gives.
     * @param for_measurement Also allow visual geometries as a fallback and stabilize the closest points.
     */
    BodyDistance _get_distance(const mjData* d, const int& body, const int& other_body,
                               const std::string& function_name, const MeasurementScopes& scopes, bool for_measurement = false) const
    {
        // Never include the other endpoint in its own comparison.
        const bool from = scopes.from == BODY_SCOPE::BRANCH && !is_attached_to(m_, other_body, body);
        const bool to = scopes.to == BODY_SCOPE::BRANCH && !is_attached_to(m_, body, other_body);
        std::vector<int> geoms = distance_geoms(m_, body, from);
        std::vector<int> other_geoms = distance_geoms(m_, other_body, to);
        if (for_measurement && geoms.empty())
            geoms = distance_geoms(m_, body, from, true);
        if (for_measurement && other_geoms.empty())
            other_geoms = distance_geoms(m_, other_body, to, true);
        for (const auto& [id, list] : {std::pair(body, &geoms), std::pair(other_body, &other_geoms)})
            if (list->empty())
                throw std::runtime_error(function_name + ". The body \"" + mj_id2name(m_, mjOBJ_BODY, id)
                                         + (for_measurement ? "\" has no geometries." : "\" has no geometries that collide."));
        // MuJoCo writes in the stack of the data, which the lock of read_state() also protects
        mjData* data = d == snapshot_ ? snapshot_ : d_;
        if (data == snapshot_)  // it has only the poses of the bodies
        {
            update_geom_poses(m_, data, geoms);
            update_geom_poses(m_, data, other_geoms);
        }
        try
        {
            if (!for_measurement)
                return find_distance(m_, data, geoms, other_geoms);
            const std::lock_guard<std::mutex> lock(measured_geoms_mutex_);
            auto& last = measured_geoms_.try_emplace({body, other_body, from, to}, std::array<int, 2>{-1, -1}).first->second;
            return find_steady_distance(m_, data, geoms, other_geoms, last);
        }
        catch (const std::runtime_error& e)
        {
            throw std::runtime_error(function_name + ". " + e.what());
        }
    }

    /**
     * @brief _get_measurement returns what a measurement gives, with the data that read_state() gives, or with physics_mutex_ held.
     * @throws std::runtime_error if it cannot be computed.
     */
    BodyDistance _get_measurement(const mjData* d, const Particles::Measurement& measurement, const std::string& function_name) const
    {
        std::array<int, 2> bodies;
        for (int k = 0; k < 2; k++)
        {
            const std::string& name = k == 0 ? measurement.source_name : measurement.other_name;
            bodies[k] = mj_name2id(m_, mjOBJ_BODY, name.c_str());
            if (bodies[k] < 0)
                throw std::runtime_error(function_name + ". The body \"" + name + "\" does not exist in the model.");
        }
        if (measurement.type == MEASUREMENT::SURFACES)
            return _get_distance(d, bodies[0], bodies[1], function_name, measurement.scopes, true);
        BodyDistance measured{0, bodies, {}};
        for (int k = 0; k < 2; k++)
            mju_copy3(measured.points[k].data(), d->xpos + 3*bodies[k]);
        measured.distance = mju_dist3(measured.points[0].data(), measured.points[1].data());
        return measured;
    }

    // To draw it. The caller must hold physics_mutex_
    bool _measure(const Particles::Measurement& measurement, const mjData* d, ParticleSnapshot::Measurement& measured) const
    {
        try
        {
            const BodyDistance distance = _get_measurement(d, measurement, "");
            measured.distance = distance.distance;
            for (int k = 0; k < 2; k++)
                for (int i = 0; i < 3; i++)
                    measured.points[k][i] = static_cast<float>(distance.points[k][i]);
            return true;
        }
        catch (const std::runtime_error&)  // the shape of a body changed to one that MuJoCo cannot measure
        {
            return false;
        }
    }

    /**
     * @brief _get_support_polygon returns the support polygon of a body, with the data that read_state()
     *        gives.
     */
    std::vector<Point> _get_support_polygon(const mjData* d, const int& body) const
    {
        return support_polygon(m_, _get_contacts(d), body);
    }

    /**
     * @brief _for_each_trajectory calls a function with each trajectory and each trail.
     *        The caller must hold trajectories_mutex_.
     */
    template <typename Function>
    void _for_each_trajectory(Function&& function)
    {
        for (auto& [name, t] : trajectories_)
            function(t);
    }

    // Where the body or the site of a trail is. The caller must hold physics_mutex_.
    const mjtNum* _trail_position(const Trajectory& trail, const mjData* d) const
    {
        return (trail.source == TRAIL_SOURCE::BODY ? d->xpos : d->site_xpos) + 3 * trail.source_id;
    }

    /**
     * @brief _update_trails adds the current positions of the bodies and sites to their trails. The
     *        caller must hold physics_mutex_. (Those of the reference frames grow in
     *        set_reference_frame_pose().)
     */
    void _update_trails() { _update_trails(d_); }
    void _update_trails(const mjData* d)
    {
        std::lock_guard<std::mutex> lock(trajectories_mutex_);
        trails_time_ = d->time;
        _for_each_trajectory([this, d](Trajectory& t) {
            if (t.has_source && t.source != TRAIL_SOURCE::REFERENCE_FRAME)
                t.add_trail_point(_trail_position(t, d), d->time);
        });
    }

    // The trails of a reference frame, if any
    void _update_frame_trails(const std::string& name, const mjtNum p[3])
    {
        std::lock_guard<std::mutex> lock(trajectories_mutex_);
        for (auto& [trajectory_name, t] : trajectories_)
            if (t.has_source && t.source == TRAIL_SOURCE::REFERENCE_FRAME && t.source_name == name)
                t.add_trail_point(p, trails_time_);
    }

    /**
     * @brief _clear_trails removes the points of the trails, which start again. The other
     *        trajectories are kept.
     */
    void _clear_trails()
    {
        std::lock_guard<std::mutex> lock(trajectories_mutex_);
        _for_each_trajectory([](Trajectory& t) {
            if (t.is_trail)
                t.clear();
        });
    }

    /**
     * @brief _set_trajectory_style checks and sets the color and the line width of a trajectory.
     */
    static void _set_trajectory_style(Trajectory& trajectory, const Vector4d& rgba, const double& line_width,
                                      const std::string& function_name)
    {
        if (!(rgba.array() >= 0 && rgba.array() <= 1).all())
            throw std::invalid_argument(function_name + ". The color must be between 0 and 1.");
        if (!std::isfinite(line_width) || line_width <= 0)
            throw std::invalid_argument(function_name + ". The line width must be positive.");
        for (int k = 0; k < 4; k++)
            trajectory.rgba[k] = static_cast<float>(rgba(k));
        trajectory.line_width = static_cast<float>(line_width);
    }

    /**
     * @brief _set_trail_length checks and sets how many points a trail keeps, and their distance.
     */
    static void _set_trail_length(Trajectory& trail, const int& max_points, const double& min_distance,
                                  const std::string& function_name)
    {
        if (max_points < 2)
            throw std::invalid_argument(function_name + ". max_points must be at least 2.");
        if (!std::isfinite(min_distance) || min_distance < 0)
            throw std::invalid_argument(function_name + ". The minimum distance must be non-negative.");
        trail.max_points = static_cast<std::size_t>(max_points);
        trail.min_distance = min_distance;
        while (trail.points.size() > trail.max_points)
            trail.remove_first_point();
    }

    static void _set_trail_style(Trajectory& trail, const TRAIL_STYLE& style, const double& radius, const double& duration,
                                 const std::string& function_name)
    {
        for (const auto& [value, what] : {std::pair(radius, "radius"), std::pair(duration, "duration")})
            if (!std::isfinite(value) || value <= 0)
                throw std::invalid_argument(function_name + ". The " + what + " must be positive.");
        trail.style = style;
        trail.radius = static_cast<float>(radius);
        trail.duration = static_cast<float>(duration);
    }

    /**
     * @brief _get_wakes returns the trails with the style AIR, up to where their sources are. The caller must hold physics_mutex_.
     */
    std::vector<ParticleSnapshot::Wake> _get_wakes()
    {
        std::vector<ParticleSnapshot::Wake> wakes;
        std::lock_guard<std::mutex> lock(trajectories_mutex_);
        _for_each_trajectory([&](const Trajectory& t) {
            if (t.style != TRAIL_STYLE::AIR || t.points.empty() || t.hidden || !layers_.is_visible(t.layer))
                return;
            ParticleSnapshot::Wake wake;
            wake.travelled = t.travelled;
            wake.radius = t.radius;
            wake.rgba = t.rgba;
            auto add = [&](const mjtNum* p, const double& time) {
                wake.points.push_back({static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2])});
                wake.ages.push_back(static_cast<float>(std::max(0.0, d_->time - time) / t.duration));
            };
            for (std::size_t n = 0; n < t.points.size(); n++)
                add(t.points[n].data(), t.times[n]);
            // Its last point can be min_distance behind
            if (t.has_source && t.source != TRAIL_SOURCE::REFERENCE_FRAME)
                if (const mjtNum* p = _trail_position(t, d_); mju_dist3(p, t.points.back().data()) > 0)
                    add(p, d_->time);
            if (wake.points.size() > 1 && wake.ages.back() < 1)
                wakes.push_back(std::move(wake));
        });
        return wakes;
    }

    /**
     * @brief _keep_rings says how much a trail had travelled when its points are computed again, so that the rings of the air do not move.
     * @param before The same trail, with its previous points.
     */
    static void _keep_rings(Trajectory& trail, const Trajectory& before)
    {
        if (trail.points.empty() || before.points.empty())
            return;
        // The distance from a point to a path, and that along the path up to there. With no point, that of all the path
        auto along = [](const std::deque<std::array<mjtNum, 3>>& path, const mjtNum* p) {
            std::pair<double, double> nearest{p ? mju_dist3(path.front().data(), p) : 0, 0};
            double travelled = 0;
            for (std::size_t n = 1; n < path.size(); n++)
            {
                mjtNum segment[3], to_p[3];
                mju_sub3(segment, path[n].data(), path[n - 1].data());
                const double length = mju_norm3(segment);
                if (p && length > 0)
                {
                    mju_sub3(to_p, p, path[n - 1].data());
                    const double t = std::clamp(mju_dot3(to_p, segment) / (length*length), 0.0, 1.0);
                    mju_addToScl3(to_p, segment, -t);
                    if (const double distance = mju_norm3(to_p); distance < nearest.first)
                        nearest = {distance, travelled + t*length};
                }
                travelled += length;
            }
            return p ? nearest : std::pair(0.0, travelled);
        };
        const double near = std::max(0.05, 2*trail.min_distance);
        if (const auto [distance, length] = along(before.points, trail.points.back().data()); distance < near)
            trail.travelled = before.travelled + length - along(trail.points, nullptr).second;
        else if (const auto [other_distance, other_length] = along(trail.points, before.points.back().data()); other_distance < near)
            trail.travelled = before.travelled + along(before.points, nullptr).second - other_length;
    }

    // The caller must hold trajectories_mutex_
    void _insert_trajectory(const std::string& name, Trajectory&& trajectory, const std::string& function_name)
    {
        if (name.empty())
            throw std::invalid_argument(function_name + ". The name cannot be empty.");
        if (_is_replayed(&ReplayNames::trajectories, name))
            return;
        drawings_version_++;
        if (!trajectories_.try_emplace(name, std::move(trajectory)).second)
            throw std::invalid_argument(function_name + ". The trajectory \"" + name + "\" already exists.");
    }

    // The caller must hold trajectories_mutex_
    Trajectory& _trajectory(const std::string& name, const std::string& function_name)
    {
        const auto it = trajectories_.find(name);
        if (it == trajectories_.end())
            throw std::runtime_error(function_name + ". The trajectory \"" + name + "\" does not exist.");
        return it->second;
    }

    // A trajectory as the viewer draws it
    struct Polyline
    {
        std::vector<float> points;  // x, y, z of each point
        std::array<float, 4> rgba;
        float line_width;
        float through = 0;          // the opacity of the part that a geometry hides
    };
    // What is drawn while _replay_history() fills the trails again: they would blink. Protected by trajectories_mutex_
    std::optional<std::vector<Polyline>> polylines_before_;

    /**
     * @brief _get_polylines copies the trajectories, so that the physics thread and the user are not
     *        blocked while they are drawn.
     */
    std::vector<Polyline> _get_polylines()
    {
        std::lock_guard<std::mutex> lock(trajectories_mutex_);
        if (polylines_before_)
            return *polylines_before_;
        std::vector<Polyline> polylines;
        _for_each_trajectory([&](const Trajectory& t) {
            if (t.points.size() < 2 || t.style == TRAIL_STYLE::AIR || t.hidden || !layers_.is_visible(t.layer))
                return;
            Polyline& polyline = polylines.emplace_back();
            polyline.rgba = t.rgba;
            polyline.line_width = t.line_width;
            polyline.points.reserve(3 * t.points.size());
            for (const auto& p : t.points)
                polyline.points.insert(polyline.points.end(), {static_cast<float>(p[0]), static_cast<float>(p[1]),
                                                               static_cast<float>(p[2])});
        });
        return polylines;
    }

    // Main thread
    void _read_pixel_scale()
    {
        float scale_x = 1, scale_y = 1;
        glfwGetWindowContentScale(window_, &scale_x, &scale_y);
        pixel_scale_ = std::max(1.0f, scale_x);
    }

    /**
     * @brief _get_world_axes returns the lines of VIEW_OPTION::WORLD_AXES, for the camera of scn_. The caller must hold viewer_mutex_.
     */
    std::vector<Polyline> _get_world_axes() const
    {
        std::vector<Polyline> lines;
        if (!world_axes_)
            return lines;
        const float colors[2][3] = {{0.85f, 0.25f, 0.25f}, {0.35f, 0.70f, 0.20f}};
        const mjvGLCamera camera = mjv_averageCamera(scn_.camera, scn_.camera + 1);
        for (int axis = 0; axis < 2; axis++)
            for (const AxisSegment& segment : world_axis(camera, axis, haze_distance(camera, m_->vis.map.haze)))
                lines.push_back({{segment.points.begin(), segment.points.end()},
                                 {colors[axis][0], colors[axis][1], colors[axis][2], 0.9f*segment.opacity}, 1.5f*pixel_scale_});
        return lines;
    }

    /**
     * @brief _get_object_wires returns the lines of VIEW_OPTION::CAMERAS, LIGHTS, SENSORS and JOINT_AXES, for the camera of scn_: those of
     *        the cameras, lights, sensors and joints of the model, except the hidden ones and the camera that the window looks from. The caller must hold
     *        viewer_mutex_ and physics_mutex_.
     * @param hidden Those that are hidden on their own, by their type.
     * @param hidden_bodies A sensor or a joint is not seen without its body.
     */
    std::vector<Polyline> _get_object_wires(const std::map<mjtObj, std::vector<char>>& hidden, const HiddenBodies& hidden_bodies) const
    {
        std::vector<Polyline> lines;
        const mjvGLCamera eye = mjv_averageCamera(scn_.camera, scn_.camera + 1);
        auto add = [&](const std::vector<WireStrip>& strips, const std::array<float, 4>& color, const float& through = 0,
                       const float& width = 1.5f) {
            for (const WireStrip& strip : strips)
            {
                Polyline& line = lines.emplace_back();
                line.rgba = {color[0], color[1], color[2], color[3]};
                line.line_width = width*pixel_scale_;
                line.through = through;
                for (const auto& p : strip)
                    line.points.insert(line.points.end(), {static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2])});
            }
        };
        auto is_shown = [&hidden](const mjtObj& type, const int& i) {
            const std::vector<char>& ids = hidden.at(type);
            return ids.empty() || !ids[static_cast<std::size_t>(i)];
        };
        for (int i = 0; cameras_view_ && i < m_->ncam; i++)
            if (is_shown(mjOBJ_CAMERA, i) && !(cam_.type == mjCAMERA_FIXED && cam_.fixedcamid == i))
                add(camera_wires(m_, i, d_->cam_xpos + 3*i, d_->cam_xmat + 9*i, eye), {0.31f, 0.64f, 0.88f, 1});
        for (int i = 0; lights_view_ && i < m_->nlight; i++)
            if (is_shown(mjOBJ_LIGHT, i))
                add(light_wires(m_, i, d_->light_xpos + 3*i, d_->light_xdir + 3*i, eye), {0.90f, 0.81f, 0.35f, m_->light_active[i] ? 1.0f : 0.4f});
        if (sensors_view_)
        {
            const std::vector<std::set<SensorKind>> kinds = sensor_kinds(m_);
            for (int i = 0; i < m_->nsite; i++)
                if (is_shown(mjOBJ_SITE, i) && !is_hidden(hidden_bodies, m_->site_bodyid[i]))
                    for (const SensorKind& kind : kinds[static_cast<std::size_t>(i)])
                        add(sensor_wires(kind, d_->site_xpos + 3*i, d_->site_xmat + 9*i, eye), {0.37f, 0.75f, 0.43f, 1}, 0.55f);
        }
        for (int i = 0; joints_view_ && i < m_->njnt; i++)
            if (const int body = m_->jnt_bodyid[i]; !is_hidden(hidden_bodies, body))
            {
                // Nearly all are inside a robot, of any color: with a dark border, and hardly fainter there
                const std::vector<WireStrip> strips = joint_wires(m_, i, d_->xanchor + 3*i, d_->xaxis + 3*i, d_->xmat + 9*body, eye);
                add(strips, {0.10f, 0.08f, 0.06f, 0.55f}, 0.8f, 4.0f);
                add(strips, {1.0f, 0.58f, 0.25f, 1}, 0.85f, 2.0f);
            }
        return lines;
    }

    /**
     * @brief _get_move_guide_lines returns the lines of VIEW_OPTION::MOVE_GUIDE, for the camera of scn_: light ones over a dark border, to be seen on
     *        any floor. The caller must hold viewer_mutex_.
     */
    std::vector<Polyline> _get_move_guide_lines(const MoveGuide& guide) const
    {
        std::vector<Polyline> lines;
        const std::vector<WireStrip> strips = move_guide_wires(guide, mjv_averageCamera(scn_.camera, scn_.camera + 1));
        for (const bool border : {true, false})
            for (const WireStrip& strip : strips)
            {
                Polyline& line = lines.emplace_back();
                line.rgba = border ? std::array<float, 4>{0.05f, 0.05f, 0.05f, 0.6f} : std::array<float, 4>{0.96f, 0.96f, 0.96f, 1};
                line.line_width = (border ? 4.0f : 2.0f)*pixel_scale_;
                line.through = 0.35f;
                for (const auto& p : strip)
                    line.points.insert(line.points.end(), {static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2])});
            }
        return lines;
    }

    // With which MuJoCo draws the scene: it writes the names of the cameras and lights, and draws their frames, only with its own drawings of them
    mjvOption _with_objects(mjvOption options) const
    {
        options.flags[mjVIS_CAMERA] = cameras_view_ && (options.label == mjLABEL_CAMERA || options.frame == mjFRAME_CAMERA);
        options.flags[mjVIS_LIGHT] = lights_view_ && (options.label == mjLABEL_LIGHT || options.frame == mjFRAME_LIGHT);
        return options;
    }

    /**
     * @brief _draw_polylines draws the trajectories on the scene that mjr_render() just drew.
     *
     * Each one is a single OpenGL line strip, instead of a geom of the scene per segment
     * (mjv_connector() with mjGEOM_LINE), to be faster: about 0.2 ms instead of 4 ms with 2000 points
     * (Intel UHD 630, with shadows and reflections). mjr_render() leaves the matrices of the camera
     * loaded and the depth buffer of the scene, so the objects in front of the lines hide them.
     * The lines have no reflection on the floor.
     */
    void _draw_polylines(const std::vector<Polyline>& polylines) const
    {
        // Those views replace the colors of the scene
        if (polylines.empty() || scn_.flags[mjRND_DEPTH] || scn_.flags[mjRND_SEGMENT])
            return;
        glPushAttrib(GL_ENABLE_BIT | GL_LINE_BIT | GL_CURRENT_BIT | GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glPushClientAttrib(GL_CLIENT_VERTEX_ARRAY_BIT);
        glDisable(GL_LIGHTING);
        glDisable(GL_FOG);
        glDisable(GL_TEXTURE_2D);
        glEnable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDisableClientState(GL_NORMAL_ARRAY);
        glDisableClientState(GL_COLOR_ARRAY);
        glDisableClientState(GL_TEXTURE_COORD_ARRAY);
        glEnableClientState(GL_VERTEX_ARRAY);
        for (const Polyline& polyline : polylines)
        {
            glLineWidth(polyline.line_width);
            glVertexPointer(3, GL_FLOAT, 0, polyline.points.data());
            const GLsizei points = static_cast<GLsizei>(polyline.points.size() / 3);
            if (polyline.through > 0)
            {
                const auto& rgba = polyline.rgba;
                glDisable(GL_DEPTH_TEST);
                glColor4f(rgba[0], rgba[1], rgba[2], polyline.through*rgba[3]);
                glDrawArrays(GL_LINE_STRIP, 0, points);
                glEnable(GL_DEPTH_TEST);
            }
            glColor4fv(polyline.rgba.data());
            glDrawArrays(GL_LINE_STRIP, 0, points);
        }
        glPopClientAttrib();
        glPopAttrib();
    }

    /**
     * @brief _draw_harness adds a harness to the scene: a line from where it is attached to its
     *        anchor (amber when it pulls, gray when it is slack) and a small sphere at the anchor.
     */
    void _draw_harness(const Harness& harness, const mjtNum point[3])
    {
        if (!harness.enabled)
            return;
        mjtNum offset[3];
        mju_sub3(offset, harness.anchor, point);
        const bool pulls = harness.type == HARNESS_TYPE::SPRING || mju_norm3(offset) > harness.length;
        const float rgba[4] = {pulls ? 0.95f : 0.6f, pulls ? 0.65f : 0.6f, pulls ? 0.15f : 0.6f, 1.0f};

        mjvGeom* line = _acquire_decoration_geom();
        if (!line)
            return;
        mjv_connector(line, mjGEOM_CAPSULE, 0.006, point, harness.anchor);
        std::copy(rgba, rgba + 4, line->rgba);
        scn_.ngeom++;

        mjvGeom* anchor = _acquire_decoration_geom();
        if (!anchor)
            return;
        const mjtNum size[3] = {0.02, 0, 0};
        const mjtNum identity[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
        mjv_initGeom(anchor, mjGEOM_SPHERE, size, harness.anchor, identity, rgba);
        scn_.ngeom++;
    }

    // Of set_view_mode() and of the buttons of the GUI
    void _set_view_mode(const VIEW_MODE& mode)
    {
        if (mode == VIEW_MODE::REALISTIC)
        {
            if (display_ == DISPLAY::WINDOW)
                _prepare_filament();
            else if (const std::string reason = FilamentRenderer::unavailable_reason(); !reason.empty())
                throw std::runtime_error("Filament cannot be used: " + reason + ".");
        }
        const bool stop = view_mode_ == VIEW_MODE::REALISTIC && mode != VIEW_MODE::REALISTIC;
        _change_view_mode(mode);
        if (stop && !_uses_filament())
            _stop_filament();
    }

    void _change_view_mode(const VIEW_MODE& mode)
    {
        std::lock_guard<std::mutex> lock(viewer_mutex_);
        if (mode != VIEW_MODE::DYNAMIC)
        {
            if (dynamic_shows_centers_of_mass_)
                opt_.flags[mjVIS_COM] = 0;
            if (dynamic_shows_support_polygons_)
                support_polygon_view_ = false;
            dynamic_shows_centers_of_mass_ = dynamic_shows_support_polygons_ = false;
        }
        view_mode_ = mode;
        scn_.flags[mjRND_WIREFRAME] = mode == VIEW_MODE::WIREFRAME ? 1 : 0;
        _show_dynamic_options();
    }

    /**
     * @brief _show_dynamic_options shows the centers of mass and the support polygons, if the mode is DYNAMIC, until it
     *        ends or they are hidden with set_view_option(). The caller must hold viewer_mutex_.
     */
    void _show_dynamic_options()
    {
        if (view_mode_ != VIEW_MODE::DYNAMIC)
            return;
        if (!opt_.flags[mjVIS_COM])
            opt_.flags[mjVIS_COM] = dynamic_shows_centers_of_mass_ = true;
        if (!support_polygon_view_)
            support_polygon_view_ = dynamic_shows_support_polygons_ = true;
    }

    /**
     * @brief _camera_view returns the point of view of the window. The caller must hold viewer_mutex_.
     */
    CameraView _camera_view() const
    {
        return {DQ(0, cam_.lookat[0], cam_.lookat[1], cam_.lookat[2]), cam_.distance, cam_.azimuth, cam_.elevation};
    }

    /**
     * @brief _set_camera_view changes the point of view of the window. While it follows a body, the target is that body.
     *        The caller must hold viewer_mutex_.
     */
    void _set_camera_view(const CameraView& view)
    {
        view_transition_.reset();
        if (cam_.type != mjCAMERA_TRACKING)
        {
            cam_.type = mjCAMERA_FREE;
            const VectorXd target = view.target.vec3();
            mju_copy3(cam_.lookat, target.data());
        }
        cam_.distance = view.distance;
        cam_.azimuth = view.azimuth;
        cam_.elevation = view.elevation;
    }

    /**
     * @brief _move_view moves the view towards where fit_view() puts it. The caller must hold viewer_mutex_.
     */
    void _move_view()
    {
        if (!view_transition_)
            return;
        const ViewTransition& t = *view_transition_;
        const double time = std::chrono::duration<double>(steady_clock::now() - t.start).count()/t.duration;
        const double s = time < 1 ? time*time*(3 - 2*time) : 1;  // it starts and ends slowly
        if (cam_.type != mjCAMERA_TRACKING)
            for (int k = 0; k < 3; k++)
                cam_.lookat[k] = (1 - s)*t.from[k] + s*t.to[k];
        cam_.distance = s < 1 ? t.from_distance*std::pow(t.to_distance/t.from_distance, s) : t.to_distance;
        if (s >= 1)
            view_transition_.reset();
    }

    // The byte with the groups of a type of element that are drawn
    mjtByte* _view_groups(const VIEW_GROUP& type)
    {
        return type == VIEW_GROUP::GEOMETRIES ? opt_.geomgroup : type == VIEW_GROUP::SITES ? opt_.sitegroup : opt_.jointgroup;
    }

    static SceneBuilder::SITE_SHAPE _site_shape(const int& type)
    {
        using SITE_SHAPE = SceneBuilder::SITE_SHAPE;
        switch (type)
        {
        case mjGEOM_CAPSULE:   return SITE_SHAPE::CAPSULE;
        case mjGEOM_CYLINDER:  return SITE_SHAPE::CYLINDER;
        case mjGEOM_ELLIPSOID: return SITE_SHAPE::ELLIPSOID;
        case mjGEOM_BOX:       return SITE_SHAPE::BOX;
        default:               return SITE_SHAPE::SPHERE;
        }
    }

    //----------------------------------------------------------------------------------------------
    // Viewer thread
    //----------------------------------------------------------------------------------------------

    /**
     * @brief _viewer_tick draws one frame. It runs in the viewer thread, at 60 Hz.
     *
     * Only the copy of the simulation state into the scene (mjv_updateScene, a few microseconds)
     * holds the physics lock; the drawing does not, so it never delays the physics or the user.
     */
    void _viewer_tick()
    {
        const MessageScope scope(messages_);
        // _stop_viewer() asks the thread to release the OpenGL context before stopping it
        if (viewer_release_requested_)
        {
            if (viewer_has_context_)
            {
                glfwMakeContextCurrent(nullptr);
                viewer_has_context_ = false;
            }
            viewer_released_ = true;
            return;
        }
        const ContextUse use(window_);  // until the end of the frame
        if (!viewer_has_context_)
        {
            glfwMakeContextCurrent(window_);  // allowed from any thread
            glfwSwapInterval(0);              // the thread is paced by its clock, not by vsync
            viewer_has_context_ = true;
        }

        // Before the state is copied, so that a screenshot shows the changes made before it
        FrameCapture capture = _next_capture();

        // Copy the reference frames, so that the user is not blocked while they are drawn
        std::vector<std::pair<std::string, ReferenceFrame>> frames;
        {
            std::lock_guard<std::mutex> lock(reference_frames_mutex_);
            for (const auto& [name, frame] : reference_frames_)
                if (layers_.is_visible(frame.layer))
                    frames.emplace_back(name, frame);
        }
        std::vector<Polyline> polylines = _get_polylines();
        // And the harnesses
        std::vector<std::pair<std::string, Harness>> harnesses;
        {
            std::lock_guard<std::mutex> lock(command_mutex_);
            harnesses.assign(harnesses_.begin(), harnesses_.end());
        }

        {
            std::lock_guard<std::mutex> viewer_lock(viewer_mutex_);
            MujocoGui* gui = gui_enabled_ ? gui_.get() : nullptr;
            _move_view();
            const bool local = local_view_.has_value();
            const FLOOR_MODE floor = local ? FLOOR_MODE::GRID : _floor_mode();
            const VIEW_MODE mode = local && view_mode_ == VIEW_MODE::REALISTIC ? VIEW_MODE::NORMAL : view_mode_;
            const mjvOption view_options = view_mode_options(mode, _with_objects(opt_));
            double simulation_time;
            int model_geoms = 0;  // of the scene: those after them are drawn by this class
#ifdef MUJOCO_STAGE_HAS_FILAMENT
            std::unique_ptr<FilamentRenderer::Shot> shot;       // for the screenshots and the video
            std::unique_ptr<FilamentRenderer::Shot> view_shot;  // for the window (REALISTIC)
#endif
            std::vector<mjtNum> harness_points(3 * harnesses.size(), 0);
            std::vector<CenterOfMassMarker> centers_of_mass;
            std::vector<SupportPolygonMarker> support_polygons;
            ParticleSnapshot particles;
            // Keep the same background for the whole frame, even if / is pressed in begin_frame.
            const bool grid = floor == FLOOR_MODE::GRID && mode != VIEW_MODE::REALISTIC
                              && !scn_.flags[mjRND_DEPTH] && !scn_.flags[mjRND_SEGMENT];
            const bool tiles = floor == FLOOR_MODE::MUJOCO && mode != VIEW_MODE::COLLISION && mode != VIEW_MODE::REALISTIC;
            HiddenBodies hidden = _hidden_bodies();
            if (local && grid)
            {
                hidden.resize(m_->nbody);
                hidden[0] = true;  // the floor and other geometries attached directly to the world
            }
            std::map<mjtObj, std::vector<char>> hidden_carried;  // cameras, lights and sensors
            for (const mjtObj& type : CARRIED_TYPES)
                hidden_carried[type] = _hidden_carried(type);
            const std::vector<char>& hidden_sites = hidden_carried[mjOBJ_SITE];
            std::vector<Polyline> object_lines;
            std::optional<MoveGuide> move_guide;  // of what is dragged in the GUI
            const mjModel* seen = m_;
            {
                std::lock_guard<std::mutex> physics_lock(physics_mutex_);
                if (!hidden.empty() || !hidden_sites.empty())
                    seen = seen_model_.update(m_, hidden, hidden_sites);
                centers_of_mass = _get_center_of_mass_markers(hidden);
                support_polygons = _get_support_polygon_markers(hidden);
                mjvOption options = view_options;
                options.flags[mjVIS_COM] = 0;  // the markers replace the spheres of MuJoCo
                mjvOption without_site_frames = options;
                if (options.frame == mjFRAME_SITE)
                    without_site_frames.frame = mjFRAME_NONE;
                mjv_updateScene(seen, d_, &without_site_frames, &pert_, &cam_, mjCAT_ALL, &scn_);
                for (mjvGeom& geom : site_frames(seen, d_, options))
                    if (scn_.ngeom < scn_.maxgeom)
                    {
                        geom.segid = scn_.ngeom;
                        scn_.geoms[scn_.ngeom++] = geom;
                    }
                fit_near_plane(scn_, cam_, has_environment(m_));
                apply_view_mode(mode, m_, d_, options, scn_);
                remove_hidden_bodies(m_, d_, options, hidden, scn_);
                bool any_hidden = !hidden.empty();
                remove_hidden_rays(m_, hidden, hidden_sites, scn_);
                for (const auto& [type, ids] : hidden_carried)
                {
                    if (type != mjOBJ_SITE)  // it is transparent
                        remove_hidden_carried(m_, d_, options, type, ids, scn_);
                    any_hidden = any_hidden || !ids.empty();
                }
                object_lines = _get_object_wires(hidden_carried, hidden);
                if (MoveGuide guide; gui && move_guide_view_
                                     && find_move_guide(m_, d_, gui->moved_element(), preview_.floor_height(),
                                                        [&hidden](const int& body) { return is_hidden(hidden, body); }, guide))
                    move_guide = guide;
#ifdef MUJOCO_STAGE_HAS_FILAMENT
                // Its scene is also that of the cameras, which see the hidden bodies: it takes the frames, joints, etc. of this one
                std::vector<mjvGeom> decorations;
                if (any_hidden)
                    std::copy_if(scn_.geoms, scn_.geoms + scn_.ngeom, std::back_inserter(decorations),
                                 [](const mjvGeom& geom) { return geom.category == mjCAT_DECOR; });
#endif
                // COLLISION shows only what collides, and REALISTIC has its own light
                if (mode != VIEW_MODE::REALISTIC)
                    preview_.draw(m_, scn_, con_, preview_view_, tiles, options.flags[mjVIS_TEXTURE] != 0);
                if (grid && !local && !preview_.needs_floor())
                {
                    // Only replace a world plane coincident with the grid. Keep platforms, walls and terrain.
                    auto ground = [this](const mjvGeom& geom) {
                        return geom.type == mjGEOM_PLANE && geom.objtype == mjOBJ_GEOM && geom.objid >= 0
                               && m_->geom_bodyid[geom.objid] == 0 && geom.mat[8] > 0.999999f && std::abs(geom.pos[2]) < 1e-6f;
                    };
                    scn_.ngeom = static_cast<int>(std::remove_if(scn_.geoms, scn_.geoms + scn_.ngeom, ground) - scn_.geoms);
                }
                model_geoms = scn_.ngeom;
#ifdef MUJOCO_STAGE_HAS_FILAMENT
                mjvOption shot_options = _with_objects(opt_);
                shot_options.flags[mjVIS_COM] = 0;
                if (capture.filament)
                    shot = filament_->take_shot(d_, shot_options, cam_);
                if (mode == VIEW_MODE::REALISTIC && _wants_realistic_view(!capture.screenshots.empty()))
                {
                    view_shot = filament_->take_shot(d_, shot_options, cam_);
                    if (view_shot)
                        view_shot->perturb = pert_;
                }
                for (FilamentRenderer::Shot* s : {shot.get(), view_shot.get()})
                    if (s && any_hidden)
                    {
                        s->hidden = hidden;
                        s->hidden_sites = hidden_sites;
                        s->own_decorations = false;
                        s->geoms = decorations;
                    }
#endif
                simulation_time = d_->time;
                particles = particles_.snapshot(m_, d_, true, true, true);
                particles.wakes = _get_wakes();
                std::erase_if(particles.inks, [&hidden](const ParticleSnapshot::Ink& ink) { return is_hidden(hidden, ink.body); });
                std::erase_if(particles.captions, [&hidden](const ScreenCaption& caption) { return caption.body > 0 && is_hidden(hidden, caption.body); });
                for (std::size_t i = 0; i < harnesses.size(); i++)
                    if (harnesses[i].second.body < m_->nbody)
                        _harness_point(harnesses[i].second, harness_points.data() + 3 * i);
                if (gui)
                {
                    gui_state_.copy(m_, d_);  // the panels are drawn without the physics lock
                    gui_state_.step_times = step_times_;
                    step_times_ = MujocoGui::StepTimes();
                }
            }
            {
                std::vector<Polyline> axes = _get_world_axes();  // below the trajectories
                axes.insert(axes.end(), std::make_move_iterator(object_lines.begin()), std::make_move_iterator(object_lines.end()));
                polylines.insert(polylines.begin(), std::make_move_iterator(axes.begin()), std::make_move_iterator(axes.end()));
                if (move_guide)
                    for (Polyline& line : _get_move_guide_lines(*move_guide))
                        polylines.push_back(std::move(line));
            }
            for (const auto& [name, frame] : frames)
                _draw_reference_frame(name, frame);
            for (std::size_t i = 0; i < harnesses.size(); i++)
                if (!is_hidden(hidden, harnesses[i].second.body))
                    _draw_harness(harnesses[i].second, harness_points.data() + 3 * i);
#ifdef MUJOCO_STAGE_HAS_FILAMENT
            for (FilamentRenderer::Shot* s : {shot.get(), view_shot.get()})
                if (s)
                {
                    s->geoms.insert(s->geoms.end(), scn_.geoms + model_geoms, scn_.geoms + scn_.ngeom);
                    s->wireframe = view_mode_ == VIEW_MODE::WIREFRAME;
                    s->shadows = scn_.flags[mjRND_SHADOW] != 0;
                    s->reflections = scn_.flags[mjRND_REFLECTION] != 0;
                    s->skybox = scn_.flags[mjRND_SKYBOX] != 0;
                    s->haze = scn_.flags[mjRND_HAZE] != 0;
                }
            if (shot)
                for (const Polyline& polyline : polylines)
                {
                    if (polyline.through > 0)
                        shot->lines.push_back({polyline.points, {polyline.rgba[0], polyline.rgba[1], polyline.rgba[2], polyline.through*polyline.rgba[3]},
                                               polyline.line_width, true});
                    shot->lines.push_back({polyline.points, polyline.rgba, polyline.line_width});
                }
            if (view_shot && gui)
                gui->selection(view_shot->selected_type, view_shot->selected_id, view_shot->selected_children);
            // A hidden link may still have visible children. Filament already omits the hidden renderables.
            if (view_shot && !view_shot->selected_children)
            {
                const int body = view_shot->selected_type == mjOBJ_BODY ? view_shot->selected_id
                                 : body_of_object(m_, view_shot->selected_type, view_shot->selected_id);
                if (is_hidden(hidden, body))
                    view_shot->selected_id = -1;
            }
            const bool screenshot_of_window = !capture.screenshots.empty() && !capture.filament;
#endif
            if (gui)
                gui->highlight_selection(m_, scn_);

            // The 3D view, without the GUI
            auto draw_view = [&](const mjrRect& rect) {
                if (rect.width > 0 && rect.height > 0)
                {
                    view_aspect_ratio_ = static_cast<float>(rect.width)/static_cast<float>(rect.height);
                    const float window_width = static_cast<float>(std::max(rect.width, framebuffer_width_.load()));
                    const float window_height = static_cast<float>(std::max(rect.height, framebuffer_height_.load()));
                    view_height_ = static_cast<float>(rect.height)/window_height;
                    view_width_ = static_cast<float>(rect.width)/window_width;
                    view_left_ = static_cast<float>(rect.left)/window_width;
                    view_bottom_ = static_cast<float>(rect.bottom)/window_height;
                }
#ifdef MUJOCO_STAGE_HAS_FILAMENT
                if (mode == VIEW_MODE::REALISTIC)
                    _draw_realistic_view(rect, std::move(view_shot), screenshot_of_window ? &capture : nullptr);
                else
#endif
                if (grid)
                {
                    const mjtByte sky = std::exchange(scn_.flags[mjRND_SKYBOX], 0);
                    mjr_render(rect, &scn_, &con_);
                    scn_.flags[mjRND_SKYBOX] = sky;
                    draw_floor_grid(scn_, rect, pixel_scale_);
                }
                else
                    mjr_render(rect, &scn_, &con_);
                _draw_polylines(polylines);
                draw_support_polygons(scn_, support_polygons);
                draw_centers_of_mass(scn_, centers_of_mass);
                particle_painter_.draw(scn_, con_, particles);
                caption_painter_.draw(scn_, rect, particles.captions);
                _read_window(capture, CAPTURE_AREA::VIEW_3D, rect);
            };

            const mjrRect window_rect = {0, 0, framebuffer_width_.load(), framebuffer_height_.load()};
            mjrRect viewport = window_rect;
            bool gui_drawn = false;
            if (gui)
            {
                // The GUI fills the window and leaves the 3D view in the middle. The statistics
                // replace the text overlay.
                const MujocoGui::Statistics statistics{simulation_running_ && !_replay_ended(), stepped_by_program_.load(),
                                                       real_time_factor_.load(), fps_,
                                                       avg_computation_time_microseconds_.load()};
                const std::vector<MujocoGui::Harness> gui_harnesses = _gui_harnesses(harnesses, harness_points);
                signals_.take(signal_samples_);
                gui->add_samples(signal_samples_, [this](const int& id) { return signals_.program_name(id); });
                viewport = gui->begin_frame({m_, gui_state_, opt_, scn_, cam_,
                                             center_size_, projection_size_, center_of_mass_projection_, support_polygon_view_, statistics,
                                             screen_width_.load(), screen_height_.load(),
                                             viewport.width, viewport.height, gui_harnesses, cameras_.get(),
                                             _gui_trajectories(), _gui_effects(particles_.smokes()), _gui_effects(particles_.flames()),
                                             _gui_effects(particles_.lasers()), _gui_annotations(particles_.pens()), _gui_annotations(particles_.arrows()), _gui_annotations(particles_.texts()),
                                             _gui_captions(),
                                             _gui_zones(), _gui_annotations(particles_.ghosts()),
                                             _gui_annotations(particles_.clouds()), _gui_measurements(particles), _gui_layers(),
                                             _local_body(), scene_eyes_, hidden, _is_recording(),
                                             capture_busy_ && capture.screenshots.empty(), !capture.screenshots.empty(),
                                             mode, floor, preview_view_, (tiles || grid) && preview_.needs_floor(), world_axes_, cameras_view_, lights_view_, sensors_view_, joints_view_, move_guide_view_, move_guide, large_tools_,
                                             _gui_replay(), image_renderer_ == RENDERER::FILAMENT, camera_renderers_,
                                             thumbnails_.get()});
                SceneEyeAction action;
                if (const int b = gui->take_scene_eye(action); b >= 0 && b < m_->nbody)
                    toggle_scene_eye(m_, scene_eyes_, b, action, _local_body());
                if (const int b = gui->take_local_view(); b >= 0 && b < m_->nbody)
                {
                    if (local_view_)
                        _leave_local_view();
                    else if (b && !_enter_local_view(b))
                        gui->show_message("Local View", "The selected branch is hidden by Layers.", false);
                }
                // A click in the 3D view selects the body under the cursor, in the scene as drawn
                MujocoGui::Pick pick;
                if (gui->take_pick(pick))
                {
                    // MuJoCo documents geomid, flexid and skinid as nullable, but mjv_select()
                    // writes them unconditionally
                    mjtNum point[3] = {0, 0, 0};
                    int geom_id = -1, flex_id = -1, skin_id = -1;
                    std::lock_guard<std::mutex> physics_lock(physics_mutex_);
                    int body = mjv_select(seen, d_, &view_options, pick.aspect_ratio, pick.relx, pick.rely,
                                          &scn_, point, &geom_id, &flex_id, &skin_id);
                    if (is_hidden(hidden, body))  // a deformable object
                        body = -1;
                    // The clicked point in the body frame: where a drag holds the body
                    mjtNum local_point[3] = {0, 0, 0};
                    if (body > 0)
                    {
                        mjtNum offset[3];
                        mju_sub3(offset, point, d_->xpos + 3 * body);
                        mju_mulMatTVec3(local_point, d_->xmat + 9 * body, offset);
                    }
                    // A site in front of it is selected instead, but not with the ruler
                    if (gui->is_measuring() && body == 0)
                        mju_copy3(local_point, point);
                    const int site = gui->is_measuring() ? -1 : MujocoGui::pick_site(seen, d_, opt_, scn_, pick, body >= 0 ? point : nullptr);
                    if (gui->is_measuring())
                        gui->pick_to_measure(m_, body, local_point);
                    else if (site >= 0)
                        gui->select_site(m_, site);
                    else
                        gui->select_body(body, local_point);
                }
                // What the ruler would measure with a click
                if (gui->take_measure_query(pick))
                {
                    mjtNum point[3] = {0, 0, 0};
                    int geom_id = -1, flex_id = -1, skin_id = -1;
                    std::lock_guard<std::mutex> physics_lock(physics_mutex_);
                    const int body = mjv_select(seen, d_, &view_options, pick.aspect_ratio, pick.relx, pick.rely,
                                                &scn_, point, &geom_id, &flex_id, &skin_id);
                    gui->set_measure_target(m_, is_hidden(hidden, body) ? -1 : body, geom_id);
                }
                // Where an object that is dragged from the Library panel would be
                MujocoGui::DropQuery drop;
                if (gui->take_drop_query(drop))
                {
                    mjtNum start[3], ray[3], pos[3];
                    ray_of_view(scn_, drop.pick.relx, drop.pick.rely, drop.pick.aspect_ratio, start, ray);
                    bool placed = false;
                    {
                        std::lock_guard<std::mutex> physics_lock(physics_mutex_);
                        placed = place_on_scene(m_, d_, view_options.geomgroup, start, ray, drop.low, drop.high, pos);
                    }
                    gui->set_drop_place(cam_, placed ? pos : nullptr);
                }
                _perturb(gui->perturb_input());
                _gizmo(gui->gizmo_input());
                _site(gui->site_input());
                _joint(gui->joint_input());
                _harness(gui->harness_input());
                _trajectory_input(gui->trajectory_input());
                if (gui->smoke_input().changed && !_is_replayed(&ReplayNames::smokes, gui->smoke_input().name))
                    particles_.set_smoke_intensity(gui->smoke_input().name, gui->smoke_input().intensity);
                if (gui->flame_input().changed && !_is_replayed(&ReplayNames::flames, gui->flame_input().name))
                    particles_.change_flame(gui->flame_input().name, [&](Particles::Flame& flame) {
                        flame.intensity = gui->flame_input().intensity;
                    });
                if (gui->laser_input().changed && !_is_replayed(&ReplayNames::lasers, gui->laser_input().name))
                    particles_.change_laser(gui->laser_input().name, [&](Particles::Laser& laser) {
                        laser.intensity = gui->laser_input().intensity;
                    });
                _camera_input(gui->camera_input());
                if (gui->plots_changed())
                {
                    std::lock_guard<std::mutex> physics_lock(physics_mutex_);
                    plot_sources_ = gui->update_plots(m_);
                }
                draw_view(viewport);
                gui->render();
                gui_drawn = true;
                gui_frames_++;
            }
            else
            {
                draw_view(viewport);
            }

            if (show_profiler_ && !gui_drawn)
            {
                std::string text = "t: " + std::to_string(simulation_time) + "s";
                mjr_overlay(mjFONT_NORMAL, mjGRID_TOPRIGHT, {viewport.width - 310, viewport.height - 210, 300, 200},
                            text.c_str(), nullptr, &con_);
                text = "FPS: " + std::to_string(fps_);
                mjr_overlay(mjFONT_NORMAL, mjGRID_TOPRIGHT, {viewport.width - 310, viewport.height - 250, 300, 200},
                            text.c_str(), nullptr, &con_);
                text = "ct: " + std::to_string(avg_computation_time_microseconds_.load()) + " us";
                mjr_overlay(mjFONT_NORMAL, mjGRID_TOPRIGHT, {viewport.width - 310, viewport.height - 290, 300, 200},
                            text.c_str(), nullptr, &con_);
                if (simulation_running_)
                {
                    text = "RTF: " + std::to_string(real_time_factor_.load());
                    mjr_overlay(mjFONT_NORMAL, mjGRID_TOPRIGHT, {viewport.width - 310, viewport.height - 330, 300, 200},
                                text.c_str(), nullptr, &con_);
                }
            }
            _read_window(capture, CAPTURE_AREA::WINDOW, window_rect);
#ifdef MUJOCO_STAGE_HAS_FILAMENT
            if (capture.filament)
                _render_capture(capture, std::move(shot), viewport);
#endif
        }

        glfwSwapBuffers(window_);  // allowed from any thread
        update_fps();
    }

    //----------------------------------------------------------------------------------------------
    // Screenshots and videos
    //----------------------------------------------------------------------------------------------

    /**
     * @brief FrameCapture is what must be read of a frame of the viewer: the screenshots asked before it, and the
     *        frame of the video.
     */
    struct FrameCapture
    {
        std::vector<std::shared_ptr<Screenshot>> screenshots;
        std::shared_ptr<VideoRecorder> recorder;
        CAPTURE_AREA recording_area = CAPTURE_AREA::WINDOW;
        bool filament = false;  // they are rendered with Filament, instead of read from the window
    };

#ifdef MUJOCO_STAGE_HAS_FILAMENT
    /**
     * @brief _wants_realistic_view returns whether the image of this frame must be rendered: not while the last one is, unless
     *        a screenshot waits for it. Viewer thread only.
     */
    bool _wants_realistic_view(const bool& screenshot)
    {
        std::lock_guard<std::mutex> lock(realistic_view_.mutex);
        return screenshot || !realistic_view_.pending;
    }

    /**
     * @brief _draw_realistic_view draws the 3D view with Filament (REALISTIC). Viewer thread only.
     * @param shot nullptr if there is no new image.
     * @param capture If it is given, it has screenshots of the window, which need the image of this frame. If there is none
     *        (the scene is being edited), they wait for the next frame.
     *
     * The classic renderer draws it first, without effects: it gives the depth, which hides what is drawn later (e.g., the
     * trajectories), and it is what is seen until the first image is ready. The window waits for the image of its frame if they
     * are fast enough, so that it does not lag behind the gizmos. Otherwise, it draws the last one.
     */
    void _draw_realistic_view(const mjrRect& rect, std::unique_ptr<FilamentRenderer::Shot> shot, FrameCapture* capture)
    {
        using std::chrono::milliseconds;
        RealisticView& view = realistic_view_;
        std::unique_lock<std::mutex> lock(view.mutex);
        auto wait = [&](const milliseconds& time) {
            return view.condition.wait_for(lock, time, [&]() { return !view.pending; });
        };
        const bool rendered = shot && rect.width > 0 && rect.height > 0 && (!capture || wait(milliseconds(5000)));
        if (rendered)
        {
            view.pending = true;
            shot->width = rect.width;
            shot->height = rect.height;
            shot->bottom_up = true;
            const auto start = steady_clock::now();
            lock.unlock();
            filament_->render(std::move(shot), [&view, rect, start](std::vector<unsigned char>&& rgb) {
                {
                    std::lock_guard<std::mutex> view_lock(view.mutex);
                    view.pending = false;
                    view.slow = steady_clock::now() - start > milliseconds(12);
                    if (!rgb.empty())
                    {
                        view.rgb = std::move(rgb);
                        view.width = rect.width;
                        view.height = rect.height;
                    }
                }
                view.condition.notify_all();
            });
        }
        else
            lock.unlock();

        std::array<mjtByte, mjNRNDFLAG> flags;
        std::copy(scn_.flags, scn_.flags + mjNRNDFLAG, flags.begin());
        for (const int flag : {mjRND_SHADOW, mjRND_REFLECTION, mjRND_SKYBOX, mjRND_HAZE, mjRND_FOG})
            scn_.flags[flag] = 0;
        mjr_render(rect, &scn_, &con_);
        std::copy(flags.begin(), flags.end(), scn_.flags);

        lock.lock();
        if (capture || !view.slow)
            wait(milliseconds(capture ? 5000 : 10));
        if (!view.rgb.empty())
        {
            draw_image(rect, view.width, view.height, view.rgb.data());
            draw_labels(rect, scn_, con_);
        }
        lock.unlock();
        if (capture && !rendered && rect.width > 0 && rect.height > 0)
        {
            std::lock_guard<std::mutex> capture_lock(capture_mutex_);
            screenshots_.insert(screenshots_.end(), capture->screenshots.begin(), capture->screenshots.end());
            capture->screenshots.clear();
        }
    }
#endif

    /**
     * @brief _next_capture returns what must be read of the frame that starts. Viewer thread only.
     */
    FrameCapture _next_capture()
    {
        FrameCapture capture;
        std::lock_guard<std::mutex> lock(capture_mutex_);
        // The panels need a few frames to take their places
        if (gui_enabled_ && gui_frames_ < 5)
            return capture;
        const bool filament = image_renderer_ == RENDERER::FILAMENT;
        capture.screenshots.swap(screenshots_);
        if (recorder_ && recorder_->wants_frame() && !(filament && filament_frame_pending_))
        {
            capture.recorder = recorder_;
            capture.recording_area = recording_area_;
        }
        capture.filament = filament && (capture.recorder || !capture.screenshots.empty());
        return capture;
    }

#ifdef MUJOCO_STAGE_HAS_FILAMENT
    /**
     * @brief _render_capture renders the 3D view with Filament, in its thread, for what was asked of the frame. If it
     *        cannot now (the scene is being edited), the screenshots wait for the next frame. Viewer thread only.
     */
    void _render_capture(FrameCapture& capture, std::unique_ptr<FilamentRenderer::Shot> shot, const mjrRect& viewport)
    {
        if (shot)
        {
            shot->width = viewport.width;
            shot->height = viewport.height;
            shot->bottom_up = true;
        }
        if (capture.recorder)
            filament_frame_pending_ = true;
        const bool empty = viewport.width <= 0 || viewport.height <= 0;  // e.g., the window is minimized
        filament_->render(std::move(shot), [this, capture, viewport, empty](std::vector<unsigned char>&& rgb) {
            if (!empty && rgb.empty())
            {
                std::lock_guard<std::mutex> lock(capture_mutex_);
                screenshots_.insert(screenshots_.end(), capture.screenshots.begin(), capture.screenshots.end());
            }
            else
            {
                {
                    std::lock_guard<std::mutex> lock(capture_mutex_);
                    for (const auto& screenshot : capture.screenshots)
                    {
                        screenshot->image = {viewport.width, viewport.height, rgb};
                        screenshot->done = true;
                    }
                }
                capture_condition_.notify_all();
                if (capture.recorder && !rgb.empty())
                {
                    WindowImage image = capture.recorder->buffer();
                    image.width = viewport.width;
                    image.height = viewport.height;
                    image.rgb = std::move(rgb);
                    capture.recorder->add_frame(std::move(image));
                }
            }
            if (capture.recorder)
                filament_frame_pending_ = false;
        });
    }
#endif

    /**
     * @brief _read_window reads the pixels of an area of the frame being drawn, for what was asked of that area.
     *        Viewer thread only.
     */
    void _read_window(FrameCapture& capture, const CAPTURE_AREA& area, const mjrRect& rect)
    {
        if (capture.filament)
            return;  // see _render_capture()
        auto read = [&](WindowImage& image) {
            image.width = std::max(0, rect.width);
            image.height = std::max(0, rect.height);
            image.rgb.resize(3 * static_cast<std::size_t>(image.width) * image.height);
            if (!image.rgb.empty())
                mjr_readPixels(image.rgb.data(), nullptr, rect, &con_);
        };
        for (const auto& screenshot : capture.screenshots)
        {
            if (screenshot->area != area)
                continue;
            read(screenshot->image);
            {
                std::lock_guard<std::mutex> lock(capture_mutex_);
                screenshot->done = true;
            }
            capture_condition_.notify_all();
        }
        if (capture.recorder && capture.recording_area == area)
        {
            WindowImage image = capture.recorder->buffer();
            read(image);
            capture.recorder->add_frame(std::move(image));
        }
    }

    /**
     * @brief _take_screenshot returns the next frame that the viewer draws. It cannot be called with a lock that
     *        the viewer needs.
     */
    WindowImage _take_screenshot(const CAPTURE_AREA& area)
    {
        if (display_ != DISPLAY::WINDOW)
            throw std::runtime_error("There is no window in HEADLESS mode.");
        auto screenshot = std::make_shared<Screenshot>();
        screenshot->area = area;
        std::unique_lock<std::mutex> lock(capture_mutex_);
        screenshots_.push_back(screenshot);
        const auto done = [&]() { return screenshot->done || closing_; };
        if constexpr (FilamentRenderer::needs_main_thread)
            for (const auto start = steady_clock::now();
                 !capture_condition_.wait_for(lock, std::chrono::milliseconds(2), done)
                 && steady_clock::now() - start < std::chrono::seconds(10);)
            {
                lock.unlock();
                FilamentRenderer::serve_main_thread();
                lock.lock();
            }
        else
            capture_condition_.wait_for(lock, std::chrono::seconds(10), done);
        if (!screenshot->done)
        {
            screenshots_.erase(std::remove(screenshots_.begin(), screenshots_.end(), screenshot), screenshots_.end());
            throw std::runtime_error("The window was not drawn.");
        }
        if (screenshot->image.rgb.empty())
            throw std::runtime_error("The window is minimized, or too small.");
        return std::move(screenshot->image);
    }

    void _save_screenshot(const std::string& file, const CAPTURE_AREA& area)
    {
        check_capture_file(file, {".png"});
        write_png(file, _take_screenshot(area));
    }

    void _start_recording(const std::string& file, const double& fps, const CAPTURE_AREA& area)
    {
        if (!(fps > 0 && fps <= 60))
            throw std::invalid_argument("The frames per second must be greater than 0 and at most 60.");
        check_capture_file(file, {".mp4", ".gif"});
        std::lock_guard<std::mutex> recording_lock(recording_mutex_);
        if (_is_recording())
            throw std::runtime_error("The window is already being recorded.");
        // The size of the video is that of the window now
        auto recorder = std::make_shared<VideoRecorder>(file, fps, _take_screenshot(area));
        std::lock_guard<std::mutex> lock(capture_mutex_);
        recorder_ = std::move(recorder);
        recording_area_ = area;
    }

    /**
     * @brief _stop_recording completes the video, if the window is being recorded.
     * @return Its file, or an empty string.
     */
    std::string _stop_recording()
    {
        std::lock_guard<std::mutex> recording_lock(recording_mutex_);
        std::shared_ptr<VideoRecorder> recorder;
        {
            std::lock_guard<std::mutex> lock(capture_mutex_);
            recorder.swap(recorder_);
        }
        if (!recorder)
            return "";
        recorder->finish();
        return recorder->file();
    }

    bool _is_recording()
    {
        std::lock_guard<std::mutex> lock(capture_mutex_);
        return recorder_ != nullptr;
    }

    /**
     * @brief _finish_captures completes the video, if the window is being recorded, before it is closed.
     */
    void _finish_captures()
    {
        {
            std::lock_guard<std::mutex> lock(capture_mutex_);
            closing_ = true;
        }
        capture_condition_.notify_all();
        if (capture_thread_.joinable())
            capture_thread_.join();
        try
        {
            _stop_recording();
        }
        catch (const std::exception& e)
        {
            std::cerr << "mujoco_stage: " << e.what() << std::endl;
        }
    }

    /**
     * @brief _capture_file returns the file of a screenshot, a video or the plots of the GUI: in the folder captures
     *        of the working directory, with the name of the model and the time.
     */
    std::string _capture_file(const std::string& extension) const
    {
        const std::filesystem::path folder = std::filesystem::current_path() / "captures";
        std::filesystem::create_directories(folder);
        const std::time_t now = std::time(nullptr);
        std::tm local{};
#ifdef _WIN32
        localtime_s(&local, &now);
#else
        localtime_r(&now, &local);
#endif
        char time[32];
        std::strftime(time, sizeof(time), "%Y-%m-%d_%H-%M-%S", &local);
        const std::string name = capture_name_ + "_" + time;
        std::filesystem::path file = folder / (name + extension);
        for (int i = 2; std::filesystem::exists(file); i++)  // in the same second
            file = folder / (name + "_" + std::to_string(i) + extension);
        return file.string();
    }

    /**
     * @brief _run_gui_recording starts or completes the recording of the simulation, as asked in the GUI. Main thread only.
     */
    void _run_gui_recording(const bool& start)
    {
        try
        {
            if (start)
            {
                interface_->start_state_recording(_capture_file(".mjrec"));
                return;
            }
            interface_->stop_state_recording();
            if (!last_state_recording_.empty())
                gui_->show_message("Saved in captures", last_state_recording_, false);
        }
        catch (const std::exception& e)
        {
            std::cerr << "mujoco_stage: " << e.what() << std::endl;
            gui_->show_message("The simulation was not recorded", e.what(), true);
        }
    }

    MujocoGui::Replay _gui_replay()
    {
        MujocoGui::Replay replay;
        replay.active = replaying_;
        replay.timestep = replay_timestep_;
        replay.time = static_cast<double>(replay_step_) * replay.timestep;
        replay.duration = static_cast<double>(replay_steps_) * replay.timestep;
        replay.speed = replay_speed_;
        if (const auto recorder = _state_recorder())
        {
            replay.recording = true;
            replay.recorded_time = static_cast<double>(recorder->steps()) * recorder->timestep();
        }
        return replay;
    }

    /**
     * @brief _run_gui_capture runs a screenshot, a recording or the saving of the plots asked in the GUI, in its thread,
     *        and shows the result in the status bar. Main thread only.
     */
    void _run_gui_capture(const MujocoGui::CaptureRequest& request)
    {
        using Action = MujocoGui::CaptureRequest::Action;
        if (request.action == Action::NONE || capture_busy_)
            return;
        if (capture_thread_.joinable())
            capture_thread_.join();  // it already ended
        capture_name_.clear();
        for (const char c : std::string(m_->names))  // the name of the model, without what a file cannot have
            capture_name_ += std::isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '_' ? c : '_';
        if (capture_name_.empty())
            capture_name_ = "mujoco";
        if (request.action == Action::RECORD_SIMULATION || request.action == Action::STOP_RECORDING_SIMULATION)
        {
            _run_gui_recording(request.action == Action::RECORD_SIMULATION);
            return;
        }
        const std::string replay_file = replay_ ? replay_->file() : "";
        capture_busy_ = true;
        capture_thread_ = std::thread([this, request, replay_file]() {
            const CAPTURE_AREA area = request.only_view ? CAPTURE_AREA::VIEW_3D : CAPTURE_AREA::WINDOW;
            try
            {
                std::string file;
                if (request.action == Action::SCREENSHOT)
                {
                    file = _capture_file(".png");
                    _save_screenshot(file, area);
                }
                else if (request.action == Action::STOP_RECORDING)
                    file = _stop_recording();
                else if (request.action == Action::SAVE_PLOTS)
                {
                    file = _capture_file(".csv");
                    request.save(file);
                }
                else if (request.action == Action::EXPORT_REPLAY)
                {
                    file = _capture_file(".csv");
                    Simulator::export_state_recording(replay_file, file);
                }
                else
                    _start_recording(_capture_file(request.action == Action::RECORD_GIF ? ".gif" : ".mp4"),
                                     request.action == Action::RECORD_GIF ? 20 : 30, area);
                if (!file.empty())
                    gui_->show_message("Saved in captures", file, false);  // short, for narrow windows
            }
            catch (const std::exception& e)
            {
                std::cerr << "mujoco_stage: " << e.what() << std::endl;
                gui_->show_message(request.action == Action::SCREENSHOT ? "The screenshot failed"
                                   : request.action == Action::SAVE_PLOTS ? "The plots were not saved"
                                   : request.action == Action::EXPORT_REPLAY ? "The replay was not saved"
                                                                          : "The recording failed", e.what(), true);
            }
            capture_busy_ = false;
        });
    }

    /**
     * @brief _start_viewer moves the OpenGL context to a new viewer thread. Main thread only.
     */
    void _start_viewer()
    {
        if (!window_ || viewer_thread_)
            return;
        glfwMakeContextCurrent(nullptr);  // a context can only be current in one thread
        viewer_release_requested_ = false;
        viewer_released_ = false;
        viewer_thread_ = std::make_unique<ThreadManager>("mujoco_viewer", 1.0 / 60.0,
                                                         [this]() { _viewer_tick(); },
                                                         ThreadManager::PRIORITY::BACKGROUND);
        viewer_thread_->start();
    }

    /**
     * @brief _stop_viewer stops the viewer thread and makes the OpenGL context current in the
     *        calling (main) thread again, e.g., to free it or to make the scene of a new model.
     */
    void _stop_viewer()
    {
        if (!viewer_thread_)
            return;
        // The context must be released by the thread that holds it
        viewer_release_requested_ = true;
        const auto deadline = steady_clock::now() + std::chrono::seconds(2);
        while (!viewer_released_ && steady_clock::now() < deadline)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        if (!viewer_released_)
            std::cerr << "mujoco_stage: the viewer thread did not release the OpenGL context." << std::endl;
        viewer_thread_->stop();
        viewer_thread_.reset();
        if (window_)
            glfwMakeContextCurrent(window_);
    }

    /**
     * @brief poll_events processes the window events (mouse, resize, close). Main thread only
     *        (GLFW requirement). Polled at most every 4 ms, since a poll takes tens of microseconds.
     */
    void poll_events()
    {
        if (!window_)
            return;
        const auto now = steady_clock::now();
        if (now - last_event_poll_ < std::chrono::milliseconds(4))
            return;
        last_event_poll_ = now;
        glfwPollEvents();
        int width, height;
        glfwGetFramebufferSize(window_, &width, &height);
        framebuffer_width_ = width;
        framebuffer_height_ = height;
        _read_pixel_scale();
        glfwGetWindowSize(window_, &width, &height);
        screen_width_ = width;
        screen_height_ = height;
        if (gui_)
        {
            _run_gui_requests();
            _keep_changes();
            try
            {
                _update_moved_links();
            }
            catch (const std::exception& e)
            {
                report_warning(std::string("The inertias of the robot were not updated: ") + e.what());
            }
            _update_document();
        }
    }

    // The scene of File > New
    static Model _new_scene()
    {
        SceneBuilder scene("scene");
        scene.add_floor();
        return scene.build();
    }

    /**
     * @brief _run_file_request runs an action of the File menu. Main thread only.
     */
    void _run_file_request(const MujocoGui::FileRequest& request)
    {
        using Action = MujocoGui::FileRequest::Action;
        if (request.action == Action::NONE)
            return;
        struct Opening
        {
            bool& flag;
            ~Opening() { flag = false; }
        } opening{opening_document_};
        opening_document_ = editor_enabled_ && (request.action == Action::NEW || request.action == Action::OPEN);
        try
        {
            switch (request.action)
            {
            case Action::NEW:
                interface_->load_model(_new_scene());
                break;
            case Action::OPEN:
                if (std::filesystem::path(request.file).extension() == ".mjrec")
                    interface_->load_state_recording(request.file);
                else
                    interface_->load_model(request.file);
                break;
            case Action::SAVE:
                interface_->save_model(request.file);
                document_file_ = std::filesystem::absolute(request.file).lexically_normal().string();
                document_saved_ = true;
                _mark_saved();
                gui_->show_message("Saved " + std::filesystem::path(request.file).filename().string(), document_file_, false);
                break;
            case Action::SAVE_ROBOT:
                interface_->save_robot(request.body, request.file);
                gui_->show_message("Saved " + request.body + " in " + std::filesystem::path(request.file).filename().string(), request.file, false);
                break;
            case Action::QUIT:
                _mark_saved();
                interface_->close_window();
                break;
            case Action::ADD:  // they are a SceneEdit
            case Action::ADD_MESH:
            case Action::TEXTURE:
            case Action::LIBRARY_FOLDER:
            case Action::PLUGIN:
            case Action::SETTING:
            case Action::FONT:
            case Action::NONE:
                break;
            }
            _update_document();
            if (request.action == Action::SAVE)
                gui_->file_saved(true);
        }
        catch (const std::exception& e)
        {
            std::cerr << "mujoco_stage: " << e.what() << std::endl;
            if (request.action == Action::SAVE)
                gui_->file_saved(false);
            gui_->show_message(request.action == Action::SAVE ? "The model was not saved" : "The model was not opened",
                               e.what(), true);
        }
    }

    std::vector<MujocoGui::LoadedPlugin> _plugins_of_menu() const
    {
        std::vector<MujocoGui::LoadedPlugin> plugins;
        for (const std::string& name : plugins_.names())
        {
            const auto file = plugin_files_.find(name);
            plugins.push_back({name, file != plugin_files_.end() ? file->second : "", plugins_.settings(name), {}, plugins_.items(name)});
        }
        for (const auto& [file, names] : mujoco_plugin_files_)
            plugins.push_back({plugin_name(file), file, {}, names, {}});
        return plugins;
    }

    /**
     * @brief _update_document tells the GUI what is the file of the model, and whether it has changes. In the editor, the
     *        title of the window shows them, and the window asks before it is closed with changes. Main thread only.
     */
    void _update_document()
    {
        const bool modified = revision_ != saved_revision_ || (editor_enabled_ && _has_new_drawings());
        gui_->set_document({document_file_, document_saved_, modified, editor_enabled_,
                            history_position_ > 0 ? history_[history_position_ - 1].label : "",
                            history_position_ < history_.size() ? history_[history_position_].label : "",
                            last_state_recording_, _plugins_of_menu()});
        if (!editor_enabled_)
            return;
        if (modified && glfwWindowShouldClose(window_))
        {
            glfwSetWindowShouldClose(window_, GLFW_FALSE);
            gui_->ask_to_quit();
        }
        const std::string name = std::filesystem::path(replay_ ? replay_->file() : document_file_).filename().string();
        const std::string title = (name.empty() ? "New scene" : name) + (modified ? " *" : "")
                                  + " - " + (window_title_.empty() ? "mujoco_stage" : window_title_);
        if (title != document_title_)
            glfwSetWindowTitle(window_, title.c_str());
        document_title_ = title;
    }
    std::string document_title_;

    /**
     * @brief _perturb drives MuJoCo's perturbation of the selected body with the mouse (Ctrl + drag
     *        in the GUI). While the simulation steps, _step() pulls the body towards the mouse with
     *        a spring force, so the dynamics respond (contacts, joints, controllers). While it does
     *        not run in real time, free and kinematic bodies are also moved to the mouse at once,
     *        as in a paused simulation. Viewer thread, with viewer_mutex_ held.
     */
    void _perturb(const MujocoGui::PerturbInput& input)
    {
        const bool moved = input.dx != 0 || input.dy != 0;
        if ((!input.start && !input.end && !moved && !pert_.active) || _ignore_in_replay())
            return;
        std::lock_guard<std::mutex> lock(physics_mutex_);
        if (input.start && input.body > 0 && input.body < m_->nbody)
        {
            pert_.select = input.body;
            mju_copy3(pert_.localpos, input.localpos);
            mjv_initPerturb(m_, d_, &scn_, &pert_);  // the reference is the current pose
            pert_.active = input.active;
        }
        if (input.end)
        {
            pert_.active = 0;
            pert_.select = 0;
            return;
        }
        if (!pert_.active)
            return;
        if (moved)
            drag_object(m_, d_, input.action, input.dx, input.dy, scn_, pert_);
        if (!simulation_running_)
        {
            mjv_applyPerturbPose(m_, d_, &pert_, 1);
            mj_forward(m_, d_);
            _update_trails();
        }
    }

    /**
     * @brief _gizmo moves the body dragged with the gizmo (GUI) to the pose of the gizmo, and holds
     *        it there while it is dragged: _step() applies the pose before each step, so the
     *        dynamics do not move the body away. Free bodies are released with zero velocity.
     *        Viewer thread, with viewer_mutex_ held.
     */
    void _gizmo(const MujocoGui::GizmoInput& input)
    {
        if ((!input.moved && !input.end) || _ignore_in_replay())
            return;
        std::lock_guard<std::mutex> lock(physics_mutex_);
        if (input.moved && input.body > 0 && input.body < m_->nbody)
        {
            const Movable type = movable(m_, input.body);
            if (type != Movable::NONE)
            {
                if (!gizmo_hold_.active || gizmo_hold_.body != input.body)
                    gizmo_hold_.before = _read_values(mjOBJ_BODY, input.body);
                gizmo_hold_.active = true;
                gizmo_hold_.body = input.body;
                gizmo_hold_.movable = type;
                // Before the simulation starts, free and kinematic bodies are placed where they will start
                if (has_own_pose(type) && !simulation_running_ && d_->time == 0)
                {
                    _move_initial_pose(input.body, d_->xpos + 3 * input.body, d_->xquat + 4 * input.body,
                                       input.pos, input.quat);
                    gizmo_hold_.initial = true;
                }
                mju_copy3(gizmo_hold_.pos, input.pos);
                mju_copy4(gizmo_hold_.quat, input.quat);
                _apply_gizmo_hold();
                if (simulation_running_)
                    _publish_state();
                else
                {
                    mj_forward(m_, d_);
                    _update_trails();
                }
            }
        }
        if (input.end && gizmo_hold_.active)
        {
            if (!has_own_pose(gizmo_hold_.movable) || gizmo_hold_.initial)
            {
                moved_link_ |= gizmo_hold_.movable == Movable::LINK;
                const int body = gizmo_hold_.body;
                const char* name = mj_id2name(m_, mjOBJ_BODY, body);
                moved_bodies_.push_back(body);
                value_changes_.push_back({mjOBJ_BODY, name ? name : "", body, -1, gizmo_hold_.before,
                                          _read_values(mjOBJ_BODY, body)});
            }
            gizmo_hold_ = GizmoHold();
        }
    }

    /**
     * @brief _site moves a site, a camera or a light, or changes its shape, field of view, etc., as asked in the GUI. As
     *        with the fixed bodies, reset() does not put it back. Viewer thread, with viewer_mutex_ held.
     */
    void _site(const ElementValues& input)
    {
        const int i = input.id;
        if ((!input.moved && !input.new_shape) || i < 0
            || i >= (input.type == mjOBJ_SITE ? m_->nsite : input.type == mjOBJ_CAMERA ? m_->ncam
                     : input.type == mjOBJ_LIGHT ? m_->nlight : 1)
            || (input.type == mjOBJ_SITE && _ignore_in_replay()))
            return;
        std::lock_guard<std::mutex> lock(physics_mutex_);
        const char* name = _element_name(input.type, i);
        if (!name)
            return;
        const int interaction = gui_->interaction();
        if (value_changes_.empty() || value_changes_.back().type != input.type || value_changes_.back().name != name
            || value_changes_.back().interaction != interaction)
            value_changes_.push_back({input.type, name, i, interaction, _read_values(input.type, i), {}});
        ValueChange& change = value_changes_.back();
        _set_element_values(input);
        const bool new_shape = change.before.new_shape || input.new_shape;
        change.after = _read_values(input.type, i);
        change.before.new_shape = change.after.new_shape = new_shape;
    }

    /**
     * @brief _joint moves the joint dragged with its slider (GUI) to the position of the slider, and
     *        holds it there while it is dragged (with zero velocity), as set_joint_positions() does.
     *        When it is released, its actuator (and the program) move it again. Viewer thread,
     *        with viewer_mutex_ held.
     */
    void _joint(const MujocoGui::JointInput& input)
    {
        if ((!input.moved && !input.end) || _ignore_in_replay())
            return;
        std::lock_guard<std::mutex> lock(physics_mutex_);
        const int j = input.joint;
        if (input.moved && j >= 0 && j < m_->njnt && (m_->jnt_type[j] == mjJNT_HINGE || m_->jnt_type[j] == mjJNT_SLIDE))
        {
            joint_hold_.active = true;
            joint_hold_.joint = j;
            joint_hold_.value = input.value;
            _apply_joint_hold();
            if (simulation_running_)
                _publish_state();
            else
            {
                mj_forward(m_, d_);
                _update_trails();
            }
        }
        if (input.end)
            joint_hold_.active = false;
    }

    /**
     * @brief _gui_harnesses returns the harnesses as the GUI shows them, from a copy of harnesses_
     *        and the points where they are attached.
     */
    std::vector<MujocoGui::Harness> _gui_harnesses(const std::vector<std::pair<std::string, Harness>>& harnesses,
                                                   const std::vector<mjtNum>& points) const
    {
        std::vector<MujocoGui::Harness> gui_harnesses;
        for (std::size_t i = 0; i < harnesses.size(); i++)
        {
            const Harness& h = harnesses[i].second;
            MujocoGui::Harness g;
            g.body = h.body;
            mju_copy3(g.anchor, h.anchor);
            mju_copy3(g.point, points.data() + 3 * i);
            g.length = h.length;
            g.stiffness = h.stiffness;
            g.damping = h.damping;
            g.swing_damping = h.swing_damping;
            g.spring = h.type == HARNESS_TYPE::SPRING;
            g.enabled = h.enabled;
            gui_harnesses.push_back(g);
        }
        return gui_harnesses;
    }

    /**
     * @brief _harness applies the changes of a harness made in the GUI, as the methods of the
     *        harnesses do. Viewer thread, with viewer_mutex_ held.
     */
    void _harness(const MujocoGui::HarnessInput& input)
    {
        if (!input.changed || _ignore_in_replay())
            return;
        const MujocoGui::Harness& g = input.harness;
        drawings_version_++;
        std::lock_guard<std::mutex> lock(command_mutex_);
        for (auto& [name, h] : harnesses_)
        {
            if (h.body != g.body)
                continue;
            Simulator::Harness values = _harness_values(h);
            values.anchor = DQ(0, g.anchor[0], g.anchor[1], g.anchor[2]);
            values.length = std::max(0.0, g.length);
            values.stiffness = std::max(0.0, g.stiffness);
            values.damping = std::max(0.0, g.damping);
            values.swing_damping = std::max(0.0, g.swing_damping);
            values.type = g.spring ? HARNESS_TYPE::SPRING : HARNESS_TYPE::ROPE;
            values.enabled = g.enabled;
            _set_harness_values(h, values, "Bad harness in the GUI");
        }
    }

    /**
     * @brief _gui_trajectories returns the trajectories and the trails as the GUI lists them: first those of the
     *        program.
     */
    std::vector<MujocoGui::Trajectory> _gui_trajectories()
    {
        std::vector<MujocoGui::Trajectory> trajectories;
        std::lock_guard<std::mutex> lock(trajectories_mutex_);
        for (const bool of_gui : {false, true})
            for (const auto& [name, t] : trajectories_)
            {
                if (is_gui_trail(name) != of_gui)
                    continue;
                MujocoGui::Trajectory& g = trajectories.emplace_back();
                g.name = name;
                g.of_gui = of_gui;
                g.is_trail = t.is_trail;
                g.of_site = t.source == TRAIL_SOURCE::SITE;
                if (t.has_source && t.source != TRAIL_SOURCE::REFERENCE_FRAME)
                    g.source_id = t.source_id;
                g.rgba = t.rgba;
                g.line_width = t.line_width;
                g.length = static_cast<float>(t.is_trail ? (t.max_points - 1) * t.min_distance : 0);
                g.hidden = t.hidden;
                g.style = t.style;
                g.radius = t.radius;
                g.duration = t.duration;
            }
        return trajectories;
    }

    // The viewer lock is held. Local eyes are temporary, even when the user resets them with Alt+H. From another Local View, the view
    // to restore is still the one before both. Returns false, without changes, if the layers hide the whole branch.
    bool _enter_local_view(int body)
    {
        SceneEyes eyes(m_->nbody);
        update_scene_eyes(m_, eyes, body);
        HiddenBodies hidden = _hidden_by_layers();
        apply_scene_visibility(m_, eyes, hidden);
        std::unique_ptr<ScenePoses> poses;
        mjtNum forward[3] = {0, 0, 0};  // where the camera of the model looks, if the view is that of one
        {
            std::lock_guard<std::mutex> lock(physics_mutex_);
            poses = std::make_unique<ScenePoses>(m_, d_);
            if (cam_.type == mjCAMERA_FIXED)
                for (int k = 0; k < 3; k++)
                    forward[k] = -d_->cam_xmat[9*cam_.fixedcamid + 3*k + 2];
        }
        FitTarget target;
        if (!find_fit_target(m_, *poses, mjOBJ_BODY, body, opt_.geomgroup, hidden, target, true))
            return false;

        if (local_view_)
            local_view_->body = body;
        else
            local_view_ = LocalView{body, cam_, camera_tracking_body_, std::move(scene_eyes_)};
        scene_eyes_ = std::move(eyes);
        view_transition_.reset();
        if (cam_.type == mjCAMERA_FIXED)
        {
            cam_.azimuth = mju_atan2(forward[1], forward[0])*180/mjPI;
            cam_.elevation = std::asin(std::clamp<double>(forward[2], -1, 1))*180/mjPI;
        }
        cam_.type = mjCAMERA_FREE;
        cam_.trackbodyid = cam_.fixedcamid = -1;
        camera_tracking_body_.clear();
        mju_copy3(cam_.lookat, target.center);
        cam_.distance = fit_distance(target.points, cam_, target.center, m_->vis.global.fovy, view_aspect_ratio_);
        return true;
    }

    void _leave_local_view()
    {
        view_transition_.reset();
        cam_ = local_view_->camera;
        camera_tracking_body_ = std::move(local_view_->tracked);
        scene_eyes_ = std::move(local_view_->eyes);
        local_view_.reset();
    }

    int _local_body() const { return local_view_ ? local_view_->body : 0; }

    // The caller holds viewer_mutex_
    void _check_scene_eye(const int& body, const std::string& function) const
    {
        if (body == 0)
            throw std::invalid_argument(interface_->error_msg_layout_ + function + ". The world has no eye.");
        if (!scene_eyes_.empty() && scene_eyes_[body].outside_local)
            throw std::runtime_error(interface_->error_msg_layout_ + function + ". The body is out of the Local View.");
    }

    // The viewer and fit_view use the same mask. The caller holds viewer_mutex_.
    HiddenBodies _hidden_bodies() const
    {
        HiddenBodies hidden = _hidden_by_layers();
        apply_scene_visibility(m_, scene_eyes_, hidden);
        return hidden;
    }

    HiddenBodies _hidden_by_layers() const
    {
        const std::map<std::string, bool> layers = layers_.all();
        if (!m_ || std::all_of(layers.begin(), layers.end(), [](const auto& layer) { return layer.second; }))
            return {};
        const std::vector<std::string> all = body_layers_.of_all(m_);
        HiddenBodies hidden(all.size(), false);
        bool any = false;
        for (std::size_t b = 1; b < all.size(); b++)
            if (const auto it = layers.find(all[b]); it != layers.end() && !it->second)
                hidden[b] = any = true;
        return any ? hidden : HiddenBodies();
    }

    // The same with the cameras, the lights or the sensors of the model. Those of a hidden body are not here
    std::vector<char> _hidden_carried(const mjtObj& type) const
    {
        const std::map<std::string, bool> layers = layers_.all();
        const bool all = type == mjOBJ_SITE && _hides_sensors();
        if (!m_ || (!all && std::all_of(layers.begin(), layers.end(), [](const auto& layer) { return layer.second; })))
            return {};
        const std::vector<char> valid = in_layers(m_, type);
        if (all)
            return std::find(valid.begin(), valid.end(), true) != valid.end() ? valid : std::vector<char>();
        std::vector<char> hidden(valid.size(), false);
        bool any = false;
        for (int i = 0; i < count_of(m_, type); i++)
            if (!valid[static_cast<std::size_t>(i)])
                continue;
            else if (const auto it = layers.find(body_layers_.of_carried(m_, type, i)); it != layers.end() && !it->second)
                hidden[static_cast<std::size_t>(i)] = any = true;
        return any ? hidden : std::vector<char>();
    }

    // Removes those of some layers that have nothing. The locks are those of _layer_elements()
    void _remove_unused_layers(std::set<std::string> layers)
    {
        layers.erase(Layers::DEFAULT);
        if (layers.empty())
            return;
        for (const LayerElement& element : _layer_elements())
            layers.erase(element.layer);
        for (const std::string& layer : layers)
            layers_.remove(layer);
    }

    /**
     * @brief _update_sensor_layer adds the layer of the sensors when the first one needs it, and removes it when nothing is in it, if it was
     *        not hidden nor added by the program. The locks are those of _layer_elements().
     */
    void _update_sensor_layer()
    {
        bool used = false;
        const std::vector<char> sensors = in_layers(m_, mjOBJ_SITE);
        for (int i = 0; i < m_->nsite && !used; i++)
            used = sensors[static_cast<std::size_t>(i)] && body_layers_.of_carried(m_, mjOBJ_SITE, i) == Layers::SENSORS;
        if (used)
            sensor_layer_added_ = layers_.add(Layers::SENSORS) || sensor_layer_added_;
        else if (sensor_layer_added_ && layers_.is_visible(Layers::SENSORS))
        {
            _remove_unused_layers({Layers::SENSORS});
            sensor_layer_added_ = layers_.exists(Layers::SENSORS);
        }
        layers_version_++;
    }

    /**
     * @brief _update_measurement_layer removes the layer of the measurements when nothing is in it, if the program did not add it. The locks
     *        are those of _layer_elements().
     */
    void _update_measurement_layer()
    {
        if (!measurement_layer_added_)
            return;
        _remove_unused_layers({Layers::MEASUREMENTS});
        measurement_layer_added_ = layers_.exists(Layers::MEASUREMENTS);
        layers_version_++;
    }

    /**
     * @brief _load_body_layers takes the layers that the file of a new model has, instead of those of the bodies of the previous one.
     */
    void _load_body_layers(const SceneTexts& texts)
    {
        std::set<std::string> unused = {};  // the layers of the previous model
        const BodyLayers::Given previous = body_layers_.given();
        for (const mjtObj& type : LAYER_TYPES)
            for (const auto& [name, layer] : previous.of(type))
                unused.insert(layer);
        body_layers_.assign({});
        _remove_unused_layers(std::move(unused));

        SavedLayers saved = read_layers(texts);
        std::set<std::string> layers = {Layers::DEFAULT};
        for (const mjtObj& type : LAYER_TYPES)
        {
            std::map<std::string, std::string>& elements = saved.given.of(type);
            for (auto it = elements.begin(); it != elements.end();)
            {
                if (find_in_layers(m_, type, it->first) >= 0)
                {
                    layers.insert(it->second);
                    ++it;
                    continue;
                }
                saved.ignored.push_back("the " + std::string(layer_type_name(type)) + " \"" + it->first + "\", in the layer \"" + it->second + "\"");
                it = elements.erase(it);
            }
        }
        for (const std::string& layer : layers)
        {
            layers_.add(layer);
            layers_.set_visible(layer, std::find(saved.hidden.begin(), saved.hidden.end(), layer) == saved.hidden.end());
        }
        body_layers_.assign(saved.given);
        layers_.set_visible(Layers::SENSORS, true);  // that of the previous model, if it exists
        _update_sensor_layer();
        layers_.set_visible(Layers::SENSORS, std::find(saved.hidden.begin(), saved.hidden.end(), Layers::SENSORS) == saved.hidden.end());
        if (saved.ignored.empty())
            return;
        std::string list;
        for (const std::string& name : saved.ignored)
            list += (list.empty() ? "" : ", ") + name;
        report_warning("Some of what the layers of the file have is not in the model, and is ignored: " + list + ".");
    }

    //----------------------------------------------------------------------------------------------
    // The callouts, the texts on the screen, the measurements and the view, in the file of the scene
    //----------------------------------------------------------------------------------------------

    SceneTexts saved_drawings_;  // those of the file, without the view: see _has_new_drawings()
    std::array<long, 3> compared_drawings_{-1, -1, -1};
    bool has_new_drawings_ = false;
    std::set<std::string> file_layers_;  // that were added for those of the file
    // What the file changed of the view that is kept with another model: it gets back what it had, unless it changed meanwhile
    std::vector<std::function<void()>> file_view_changes_;
    mjvCamera first_camera_{};  // the view when the model was loaded: that of MuJoCo changes when the scene is edited
    bool opening_document_ = false;  // in File > New and File > Open: what is on the screen is of the other file

    /**
     * @brief _saved_view returns what the view has that is not as usual. Main thread only.
     */
    SavedView _saved_view()
    {
        std::lock_guard<std::mutex> lock(viewer_mutex_);
        SavedView view;
        if (view_mode_ != VIEW_MODE::NORMAL)
            view.mode = view_mode_;
        mjvOption usual;
        mjv_defaultOption(&usual);
        const bool is_dynamic = view_mode_ == VIEW_MODE::DYNAMIC;
        for (const VIEW_OPTION& option : view_options())
        {
            const ViewFlag place = view_flag(option);
            if (const EditorOption* editor_option = _editor_option(option))
            {
                if (editor_option->chosen)
                    view.options[option] = editor_option->shown;
                continue;
            }
            bool shown, expected;
            if (place.is_effect)
            {
                shown = effects_[place.index] != 0;
                expected = mjRNDSTRING[place.index][1][0] == '1';
            }
            else if (place.index >= 0)
            {
                shown = opt_.flags[place.index] != 0;
                expected = usual.flags[place.index] != 0 || (is_dynamic && option == VIEW_OPTION::CENTERS_OF_MASS);
            }
            else
            {
                const bool projections = option == VIEW_OPTION::GROUND_PROJECTIONS;
                shown = projections ? center_of_mass_projection_ : support_polygon_view_;
                expected = projections || is_dynamic;
            }
            if (shown != expected)
                view.options[option] = shown;
        }
        if (editor_enabled_ ? frames_chosen_ : opt_.frame != mjFRAME_SITE)
            view.frames = static_cast<VIEW_FRAMES>(opt_.frame);
        if (opt_.label != usual.label)
            view.labels = static_cast<VIEW_LABELS>(opt_.label);
        const auto save_groups = [&](const VIEW_GROUP& type, const mjtByte* groups, const mjtByte* usual_groups) {
            if (!std::equal(groups, groups + mjNGROUP, usual_groups))
                std::transform(groups, groups + mjNGROUP, view.groups[type].begin(), [](const mjtByte& g) { return g != 0; });
        };
        save_groups(VIEW_GROUP::GEOMETRIES, opt_.geomgroup, usual.geomgroup);
        save_groups(VIEW_GROUP::SITES, opt_.sitegroup, usual.sitegroup);
        save_groups(VIEW_GROUP::JOINTS, opt_.jointgroup, usual.jointgroup);
        mjvCamera start;
        mjv_defaultCamera(&start);
        mjv_defaultFreeCamera(m_, &start);
        const mjvCamera& camera = local_view_ ? local_view_->camera : cam_;
        if ((camera.orthographic != 0) != (start.orthographic != 0))
            view.orthographic = camera.orthographic != 0;
        view.followed_body = local_view_ ? local_view_->tracked : camera_tracking_body_;
        const auto camera_of = [](const mjvCamera& c) {
            return SavedView::Camera{{c.lookat[0], c.lookat[1], c.lookat[2]}, c.distance, c.azimuth, c.elevation};
        };
        if (!same_camera(camera_of(camera), camera_of(start)) && !same_camera(camera_of(camera), camera_of(first_camera_)))
            view.camera = camera_of(camera);
        if (const char* name = camera.type == mjCAMERA_FIXED ? mj_id2name(m_, mjOBJ_CAMERA, camera.fixedcamid) : nullptr)
            view.model_camera = name;
        return view;
    }

    /**
     * @brief _saved_drawings returns the callouts, the texts on the screen and the measurements, without what the file cannot have: the
     *        callouts of the reference frames, which are of the program. From any thread.
     */
    SavedDrawings _saved_drawings()
    {
        SavedDrawings drawings;
        for (const CAPTION type : {CAPTION::CALLOUT, CAPTION::SCREEN_TEXT})
            for (const auto& [name, caption] : particles_.captions(type))
                if (type == CAPTION::SCREEN_TEXT || caption.source != TRAIL_SOURCE::REFERENCE_FRAME)
                    (type == CAPTION::CALLOUT ? drawings.callouts : drawings.screen_texts)[name] = {caption, caption.font->id()};
        drawings.measurements = particles_.measurements();
        return drawings;
    }
    SceneTexts _drawing_texts() { return write_drawings(_saved_drawings()); }

    /**
     * @brief _has_new_drawings tells whether they are not those of the file. What a recording shows does not count. Main thread only.
     */
    bool _has_new_drawings()
    {
        const std::array<long, 3> version = {particles_.version(), particles_.words_version(), layers_version_};
        if (replaying_)
            saved_drawings_ = version != compared_drawings_ ? _drawing_texts() : saved_drawings_;
        if (std::exchange(compared_drawings_, version) != version)
            has_new_drawings_ = _drawing_texts() != saved_drawings_;
        return has_new_drawings_;
    }

    // The file has everything now
    void _mark_saved()
    {
        saved_revision_ = revision_;
        saved_drawings_ = _drawing_texts();
        has_new_drawings_ = false;
    }

    /**
     * @brief _forget_file_drawings removes what the file of the previous model had, and gives the view what it had before it. Main thread only.
     */
    void _forget_file_drawings()
    {
        std::set<std::string> removed;
        for (const auto& [name, caption] : particles_.captions(CAPTION::SCREEN_TEXT))
            if (caption.from_file || opening_document_)
                removed.insert(name);
        particles_.replace_captions(CAPTION::SCREEN_TEXT, removed, {});
        _remove_unused_layers(std::exchange(file_layers_, {}));
        for (const auto& change_back : std::exchange(file_view_changes_, {}))
            change_back();
    }

    /**
     * @brief _load_drawings adds what the file of the new model has, except what the program already has with the same name. What cannot be used
     *        is ignored, with a warning. Main thread only.
     */
    void _load_drawings(const SceneTexts& texts)
    {
        SavedDrawings saved = read_drawings(texts);
        const std::vector<std::string> hidden = read_layers(texts).hidden;
        const auto use_layer = [&](const std::string& layer) {
            if (layers_.add(layer))
                file_layers_.insert(layer);
            layers_.set_visible(layer, std::find(hidden.begin(), hidden.end(), layer) == hidden.end());
            layers_version_++;
        };
        const auto load = [&](const std::string& what, const std::function<void()>& add) {
            try
            {
                add();
            }
            catch (const std::exception& e)
            {
                const std::string reason = e.what();
                saved.ignored.push_back(what + " (" + reason.substr(std::min(reason.find_first_not_of(". "), reason.size())) + ")");
            }
        };
        for (const CAPTION type : {CAPTION::CALLOUT, CAPTION::SCREEN_TEXT})
        {
            const bool is_callout = type == CAPTION::CALLOUT;
            const auto present = particles_.captions(type);
            for (const auto& [name, element] : is_callout ? saved.callouts : saved.screen_texts)
            {
                if (present.count(name))
                    continue;
                const std::string what = (is_callout ? "the callout \"" : "the text \"") + name + "\"";
                Particles::Caption caption = element.caption;
                caption.from_file = true;
                load("the font of " + what, [&, &font = element.font] {
                    const bool is_relative = !font.empty() && font[0] != ':' && !model_folder_.empty();
                    caption.font = ScreenFont::from_id(is_relative ? (model_folder_ / font).lexically_normal().string() : font);
                });
                load(what, [&, &name = name] {
                    const auto& c = caption.rgba;
                    for (const auto& other : {caption.line_rgba, caption.text_rgba})
                        if (other)
                            _color({(*other)[0], (*other)[1], (*other)[2], (*other)[3]}, "");
                    _add_caption(type, name, caption, {caption.position[0], caption.position[1]}, caption.size, {c[0], c[1], c[2], c[3]}, "");
                    use_layer(caption.layer);
                });
            }
        }
        const auto present = particles_.measurements();
        for (const auto& [name, element] : saved.measurements)
            if (!present.count(name))
                load("the measurement \"" + name + "\"", [&, &name = name, &element = element] {
                    Particles::Measurement measurement = element;
                    measurement.from_file = true;
                    _color({measurement.rgba[0], measurement.rgba[1], measurement.rgba[2], measurement.rgba[3]}, "");
                    if (measurement.source_name == measurement.other_name)
                        throw std::invalid_argument("Both are the same body");
                    _check_measurement(measurement);
                    particles_.add_measurement(name, measurement);
                    use_layer(measurement.layer);
                    if (measurement.layer == Layers::MEASUREMENTS)
                        measurement_layer_added_ = measurement_layer_added_ || file_layers_.erase(Layers::MEASUREMENTS) > 0;
                });
        _load_view(saved.view, load);
        saved_drawings_ = _drawing_texts();
        compared_drawings_ = {-1, -1, -1};
        if (saved.ignored.empty())
            return;
        std::string list;
        for (const std::string& what : saved.ignored)
            list += (list.empty() ? "" : ", ") + what;
        report_warning("Some of what the file says about what is only drawn cannot be used, and is ignored: " + list + ".");
    }

    void _load_view(const SavedView& view, const std::function<void(const std::string&, const std::function<void()>&)>& load)
    {
        Simulator& sim = *interface_;
        // These are kept with other models
        if (view.mode)
            load("the mode of the view", [&] {
                const VIEW_MODE previous = view_mode_, mode = *view.mode;
                sim.set_view_mode(mode);
                file_view_changes_.push_back([this, previous, mode] {
                    if (view_mode_ == mode)
                        _change_view_mode(previous);
                });
            });
        for (const auto& [option, shown] : view.options)
        {
            if (EditorOption* const place = _editor_option(option))
                file_view_changes_.push_back([place, previous = *place, shown = shown] {
                    if (place->chosen && place->shown == shown)
                        *place = previous;
                });
            else if (const ViewFlag flag = view_flag(option); flag.is_effect)
                file_view_changes_.push_back([this, i = flag.index, previous = effects_[flag.index], shown = shown] {
                    if ((effects_[i] != 0) == shown)
                        effects_[i] = scn_.flags[i] = previous;
                });
            sim.set_view_option(option, shown);
        }
        if (view.frames)
        {
            file_view_changes_.push_back([this, frame = opt_.frame, chosen = frames_chosen_, now = static_cast<int>(*view.frames)] {
                if (opt_.frame != now)
                    return;
                opt_.frame = frame;
                frames_chosen_ = chosen;
            });
            sim.set_view_frames(*view.frames);
        }
        // And these are not
        if (view.labels)
            sim.set_view_labels(*view.labels);
        for (const auto& [type, groups] : view.groups)
            for (int i = 0; i < mjNGROUP; i++)
                sim.set_view_group(type, i, groups[static_cast<std::size_t>(i)]);
        if (view.orthographic)
            sim.set_orthographic_view(*view.orthographic);
        if (!view.followed_body.empty())
            load("the body that the view follows", [&] { sim.set_camera_tracking(view.followed_body); });
        if (view.camera)
            load("the point of view", [&] {
                const auto& [target, distance, azimuth, elevation] = *view.camera;
                sim.set_camera_view({DQ(0, target[0], target[1], target[2]), distance, azimuth, elevation});
            });
        if (!view.model_camera.empty())
            load("the camera of the view", [&] { sim.set_view_camera(view.model_camera); });
    }

    /**
     * @brief _copy_fonts changes the files of the fonts for their paths from the folder of the scene. Those that are not in it are copied to
     *        its assets, as the meshes.
     * @return What must be written.
     */
    SceneBuilder::Impl::Files _copy_fonts(SavedDrawings& drawings, const std::filesystem::path& folder)
    {
        namespace fs = std::filesystem;
        SceneBuilder::Impl::Files files;
        const auto find_path = [&](const ScreenFont& font) -> std::string {
            std::error_code error;
            const fs::path file = fs::absolute(font.file());
            const fs::path relative = fs::weakly_canonical(file, error).lexically_relative(fs::weakly_canonical(folder, error));
            if (fs::is_regular_file(file, error) && !relative.empty() && *relative.begin() != "..")
                return relative.generic_string();
            for (int i = 1;; i++)  // another file can have that name
            {
                const std::string path = "assets/" + file.stem().string() + (i > 1 ? "_" + std::to_string(i) : "") + file.extension().string();
                if (const auto it = files.find(path); it != files.end())
                {
                    if (it->second == font.bytes())
                        return path;
                    continue;
                }
                if (fs::exists(folder / path, error))
                {
                    std::ifstream stream(folder / path, std::ios::binary);
                    if (!std::equal(font.bytes().begin(), font.bytes().end(), std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>(),
                                    [](const unsigned char& a, const char& b) { return a == static_cast<unsigned char>(b); }))
                        continue;
                }
                files[path] = font.bytes();
                return path;
            }
        };
        for (auto* captions : {&drawings.callouts, &drawings.screen_texts})
            for (auto& [name, caption] : *captions)
                if (caption.caption.font->type() == FONT::CUSTOM)
                    caption.font = find_path(*caption.caption.font);
        return files;
    }

    /**
     * @brief _layer_texts returns what save_model() writes: the layers of the bodies, the cameras, the lights and the sensors, and those of them that are hidden. Main thread only.
     */
    SceneTexts _layer_texts()
    {
        if (!m_)
            return {};
        SavedLayers saved;
        saved.given = body_layers_.needed(m_);
        std::set<std::string> layers;
        const std::vector<std::string> all = body_layers_.of_all(m_);
        for (std::size_t b = 1; b < all.size(); b++)
            layers.insert(all[b]);
        for (const mjtObj& type : CARRIED_TYPES)
        {
            const std::vector<char> valid = in_layers(m_, type);
            for (int i = 0; i < count_of(m_, type); i++)
                if (valid[static_cast<std::size_t>(i)])
                    layers.insert(body_layers_.of_carried(m_, type, i));
        }
        for (const CAPTION type : {CAPTION::CALLOUT, CAPTION::SCREEN_TEXT})
            for (const auto& [name, caption] : particles_.captions(type))
                layers.insert(caption.layer);
        for (const auto& [name, measurement] : particles_.measurements())
            layers.insert(measurement.layer);
        for (const std::string& layer : layers)
            if (!layers_.is_visible(layer))
                saved.hidden.push_back(layer);
        return write_layers(saved);
    }

    // Everything that is in the layers. The caller must hold viewer_mutex_ or physics_mutex_, or be the main thread.
    std::vector<LayerElement> _layer_elements(const bool& for_gui = false)
    {
        std::vector<LayerElement> elements;
        if (m_)
        {
            // Each parent is before its children
            const std::vector<std::string> layers = body_layers_.of_all(m_);
            const std::map<std::string, std::string> given = body_layers_.given().bodies;
            const std::vector<char> collide = bodies_that_collide(m_);
            for (int b = 1; b < m_->nbody; b++)
                if (const char* name = mj_id2name(m_, mjOBJ_BODY, b))
                {
                    LayerElement& element = elements.emplace_back(LayerElement{LAYER_ELEMENT::BODY, name, layers[b], true});
                    if (for_gui && !scene_eyes_.empty())
                        element.shown = !scene_eyes_[b].hidden();
                    element.collides = collide[b];
                    element.listed = m_->body_parentid[b] == 0 || given.count(name) > 0;
                }
            for (const mjtObj& type : CARRIED_TYPES)
            {
                const std::vector<char> valid = in_layers(m_, type);
                const bool is_shown = type == mjOBJ_CAMERA ? cameras_view_ : type == mjOBJ_LIGHT ? lights_view_ : !_hides_sensors();
                for (int i = 0; i < count_of(m_, type); i++)
                    if (const char* name = valid[static_cast<std::size_t>(i)] ? mj_id2name(m_, type, i) : nullptr)
                    {
                        LayerElement& element = elements.emplace_back(LayerElement{layer_element(type), name, body_layers_.of_carried(m_, type, i), is_shown});
                        element.listed = type != mjOBJ_LIGHT || m_->light_type[i] != mjLIGHT_IMAGE;  // which is not drawn
                    }
            }
        }
        for (LayerElement& element : _drawn_layer_elements())
            elements.push_back(std::move(element));
        return elements;
    }

    // Those that are only drawn. From any thread.
    std::vector<LayerElement> _drawn_layer_elements()
    {
        std::vector<LayerElement> elements;
        {
            std::lock_guard<std::mutex> lock(reference_frames_mutex_);
            for (const auto& [name, frame] : reference_frames_)
                elements.push_back({LAYER_ELEMENT::REFERENCE_FRAME, name, frame.layer, true});
        }
        {
            std::lock_guard<std::mutex> lock(trajectories_mutex_);
            for (const auto& [name, t] : trajectories_)
                elements.push_back({LAYER_ELEMENT::TRAJECTORY, name, t.layer, !t.hidden});
        }
        particles_.for_each_in_layers([&elements](const LAYER_ELEMENT& type, const std::string& name, const std::string& layer, bool shown, bool listed) {
            elements.push_back({type, name, layer, shown, false, listed});
        });
        return elements;
    }

    // Of the Layers and Properties panels. The caller must hold viewer_mutex_.
    MujocoGui::LayerList _gui_layers()
    {
        if (!gui_->panel(PANEL::LAYERS) && !(gui_->panel(PANEL::PROPERTIES) && (gui_->selected_body() > 0 || gui_->has_selected_element())))
            return {};
        return {layers_.all(), _layer_elements(true)};
    }

    // The arrows, the texts, the zones, the ghosts or the point clouds
    template<typename T>
    static std::vector<MujocoGui::Effect> _gui_annotations(const std::map<std::string, T>& annotations)
    {
        std::vector<MujocoGui::Effect> list;
        for (const auto& [name, annotation] : annotations)
            list.push_back({name, annotation.enabled, 0});
        return list;
    }

    std::vector<MujocoGui::Measurement> _gui_measurements(const ParticleSnapshot& seen)
    {
        std::vector<MujocoGui::Measurement> list;
        for (const auto& [name, m] : particles_.measurements())
        {
            const auto it = std::find_if(seen.measurements.begin(), seen.measurements.end(), [&name = name](const auto& s) { return s.name == name; });
            list.push_back({name, m.source_name, m.other_name, m.enabled, m.type, m.rgba, m.scopes});
            if (it == seen.measurements.end())
                continue;
            list.back().distance = it->distance;
            for (int k = 0; k < 2; k++)
                std::copy_n(it->points[k].begin(), 3, list.back().points[k].begin());
        }
        return list;
    }

    // The callouts and the texts on the screen, with the place where they were drawn in the last frame
    std::vector<MujocoGui::Caption> _gui_captions()
    {
        std::vector<MujocoGui::Caption> list;
        for (const CAPTION type : {CAPTION::CALLOUT, CAPTION::SCREEN_TEXT})
            for (const auto& [name, c] : particles_.captions(type))
            {
                const bool is_callout = type == CAPTION::CALLOUT;
                list.push_back({{is_callout, name}, c.text, c.position, c.size, c.rgba, c.font->type(), c.font->file(), c.enabled,
                                c.source, is_callout ? c.source_name : "", c.with_children, c.style,
                                c.line_color(), c.text_color(), c.line_rgba || c.text_rgba});
                for (const CaptionPainter::Seen& seen : caption_painter_.seen())
                    if (seen.is_callout == is_callout && seen.name == name)
                        list.back().place = {seen.left, seen.top, seen.right, seen.bottom};
            }
        return list;
    }

    std::vector<MujocoGui::Effect> _gui_zones()
    {
        std::map<std::string, Particles::Zone> zones = particles_.zones();
        std::erase_if(zones, [](const auto& zone) { return !zone.second.listed; });
        return _gui_annotations(zones);
    }

    template<typename T>
    static std::vector<MujocoGui::Effect> _gui_effects(const std::map<std::string, T>& effects)
    {
        std::vector<MujocoGui::Effect> list;
        for (const auto& [name, effect] : effects)
            list.push_back({name, effect.enabled, effect.intensity});
        return list;
    }

    /**
     * @brief _trajectory_input applies the style of a trail while it is changed in the GUI, as set_trajectory_style(),
     *        set_trail_length() and set_trail_style(). Viewer thread, with viewer_mutex_ held.
     */
    void _trajectory_input(const MujocoGui::TrajectoryInput& input)
    {
        if (!input.changed)
            return;
        const MujocoGui::Trajectory& g = input.trajectory;
        std::lock_guard<std::mutex> lock(trajectories_mutex_);
        const auto it = trajectories_.find(g.name);
        if (it == trajectories_.end() || !it->second.is_trail)
            return;
        const std::string function_name = "Bad trail in the GUI";
        const Vector4d rgba(g.rgba[0], g.rgba[1], g.rgba[2], g.rgba[3]);
        _set_trajectory_style(it->second, rgba.cwiseMax(0).cwiseMin(1), g.line_width, function_name);
        int max_points;
        double min_distance;
        MujocoGui::trail_points(g.length, max_points, min_distance);
        _set_trail_length(it->second, max_points, min_distance, function_name);
        _set_trail_style(it->second, g.style, g.radius, g.duration, function_name);
    }

    /**
     * @brief _camera_input turns the view as the navigation gizmo of the GUI. Viewer thread, with viewer_mutex_ held.
     */
    void _camera_input(const MujocoGui::CameraInput& input)
    {
        if (!input.changed)
            return;
        CameraView view = _camera_view();
        view.azimuth = input.azimuth;
        view.elevation = input.elevation;
        _set_camera_view(view);
    }

    /**
     * @brief _apply_joint_hold puts the joint dragged with its slider at its position, with zero
     *        velocity. The caller holds physics_mutex_.
     */
    void _apply_joint_hold()
    {
        const int j = joint_hold_.joint;
        d_->qpos[m_->jnt_qposadr[j]] = joint_hold_.value;
        d_->qvel[m_->jnt_dofadr[j]] = 0;
    }

    /**
     * @brief _apply_gizmo_hold puts the body dragged with the gizmo at its pose: in the state (free
     *        bodies, with zero velocity, and kinematic bodies) or in the model (fixed bodies
     *        attached to the world). The caller holds physics_mutex_.
     */
    void _apply_gizmo_hold()
    {
        const int body = gizmo_hold_.body;
        switch (gizmo_hold_.movable)
        {
        case Movable::FREE:
        {
            const int joint = m_->body_jntadr[body];
            mjtNum* qpos = d_->qpos + m_->jnt_qposadr[joint];
            mju_copy3(qpos, gizmo_hold_.pos);
            mju_copy4(qpos + 3, gizmo_hold_.quat);
            mju_zero(d_->qvel + m_->jnt_dofadr[joint], 6);
            break;
        }
        case Movable::KINEMATIC:
        {
            const int mocap = m_->body_mocapid[body];
            mju_copy3(d_->mocap_pos + 3 * mocap, gizmo_hold_.pos);
            mju_copy4(d_->mocap_quat + 4 * mocap, gizmo_hold_.quat);
            break;
        }
        case Movable::FIXED:  // its parent is the world: the pose in the world
            mju_copy3(m_->body_pos + 3 * body, gizmo_hold_.pos);
            mju_copy4(m_->body_quat + 4 * body, gizmo_hold_.quat);
            break;
        case Movable::LINK:  // its joints stay where they are
            place_link(m_, d_, body, gizmo_hold_.pos, gizmo_hold_.quat);
            break;
        case Movable::NONE:
            break;
        }
    }


    //----------------------------------------------------------------------------------------------
    // Changes of the model without recompiling it, of the program or of the GUI
    //----------------------------------------------------------------------------------------------

    // The name of an element whose values can change, and its id (-1: there is none)
    const char* _element_name(const mjtObj& type, const int& id) const
    {
        return type == HEADLIGHT ? "headlight" : mj_id2name(m_, type, id);
    }

    int _element_id(const mjtObj& type, const std::string& name) const
    {
        return type == HEADLIGHT ? 0 : mj_name2id(m_, type, name.c_str());
    }

    /**
     * @brief _element_values returns the values of a site, a camera or a light, by its name.
     * @throws std::invalid_argument if it does not exist.
     */
    ElementValues _element_values(const mjtObj& type, const std::string& name, const std::string& function_name)
    {
        std::lock_guard<std::mutex> lock(physics_mutex_);
        const int id = name.empty() ? -1 : mj_name2id(m_, type, name.c_str());
        if (id < 0)
            throw std::invalid_argument(function_name + ". There is no " + mju_type2Str(type) + " \"" + name
                                        + "\" in the scene.");
        return _read_values(type, id);
    }

    /**
     * @brief _change_model runs a change of the model, which does not recompile it. Main thread only.
     * @param of_program False: the user made it in the window, and the caller adds it to the history.
     */
    template <typename F>
    void _change_model(F&& change, const bool& of_program = true)
    {
        if (of_program)
            _keep_changes();  // those of the GUI until now
        {
            std::lock_guard<std::mutex> viewer_lock(viewer_mutex_);
            std::lock_guard<std::mutex> lock(physics_mutex_);
            change();
        }
        if (of_program)
            _forget_history();  // undoing what was changed in the window before could undo this too
    }

    /**
     * @brief _set_initial_pose places a body where it starts, in the model. The caller must hold physics_mutex_.
     */
    void _set_initial_pose(const std::string& bodyname, const DQ& pose, const std::string& function_name)
    {
        _check_not_replaying("set_initial_pose");
        const int body = mj_name2id(m_, mjOBJ_BODY, bodyname.c_str());
        if (body < 0)
            throw std::invalid_argument(function_name + ". There is no body \"" + bodyname + "\" in the scene.");
        const Movable type = movable(m_, body);
        if (type == Movable::NONE)
            throw std::invalid_argument(function_name + ". The world cannot be moved.");
        mjtNum pos[3], quat[4];
        pose_to_mujoco(pose, pos, quat);
        if (type == Movable::FIXED)
        {
            mju_copy3(m_->body_pos + 3 * body, pos);
            mju_copy4(m_->body_quat + 4 * body, quat);
        }
        else if (type == Movable::LINK)
        {
            mj_kinematics(m_, d_);  // the body that carries it can have been moved
            place_link(m_, d_, body, pos, quat);
            moved_link_ = true;
        }
        else
            _move_initial_pose(body, m_->body_pos + 3 * body, m_->body_quat + 4 * body, pos, quat,
                               !simulation_running_ && d_->time == 0);
        if (std::find(moved_bodies_.begin(), moved_bodies_.end(), body) == moved_bodies_.end())
            moved_bodies_.push_back(body);
        if (simulation_running_)
            _publish_state();
        else
        {
            mj_forward(m_, d_);
            _update_trails();
        }
    }

    /**
     * @brief _move_initial_pose changes where a free or a kinematic body starts, after a reset too: with the motion from
     *        a pose, where it is now, to a new one. In the keyframes, where it can start somewhere else, it moves in the
     *        same way. The caller must hold physics_mutex_.
     * @param move_state Move also the current state, in the same way.
     */
    void _move_initial_pose(const int& body, const mjtNum from_pos[3], const mjtNum from_quat[4],
                            const mjtNum pos[3], const mjtNum quat[4], const bool& move_state = false)
    {
        // The motion from the previous pose to the new one, in the world
        mjtNum inverse_pos[3], inverse_quat[4], motion_pos[3], motion_quat[4];
        mju_negPose(inverse_pos, inverse_quat, from_pos, from_quat);
        mju_mulPose(motion_pos, motion_quat, pos, quat, inverse_pos, inverse_quat);
        auto move = [&](mjtNum* p, mjtNum* q) {
            mjtNum new_pos[3], new_quat[4];
            mju_mulPose(new_pos, new_quat, motion_pos, motion_quat, p, q);
            mju_normalize4(new_quat);
            mju_copy3(p, new_pos);
            mju_copy4(q, new_quat);
        };
        const int mocap = m_->body_mocapid[body];
        if (mocap >= 0)
        {
            move(m_->body_pos + 3 * body, m_->body_quat + 4 * body);
            for (int k = 0; k < m_->nkey; k++)
                move(m_->key_mpos + 3 * (k * m_->nmocap + mocap), m_->key_mquat + 4 * (k * m_->nmocap + mocap));
            if (move_state)
                move(d_->mocap_pos + 3 * mocap, d_->mocap_quat + 4 * mocap);
            return;
        }
        const int adr = m_->jnt_qposadr[m_->body_jntadr[body]];
        move(m_->qpos0 + adr, m_->qpos0 + adr + 3);
        mju_copy3(m_->body_pos + 3 * body, m_->qpos0 + adr);
        mju_copy4(m_->body_quat + 4 * body, m_->qpos0 + adr + 3);
        for (int k = 0; k < m_->nkey; k++)
            move(m_->key_qpos + k * m_->nq + adr, m_->key_qpos + k * m_->nq + adr + 3);
        if (move_state)
            move(d_->qpos + adr, d_->qpos + adr + 3);
    }

    /**
     * @brief _read_values the pose and the shape of a site, a camera or a light in the model, or the pose of a body.
     */
    ElementValues _read_values(const mjtObj& type, const int& id) const
    {
        if (type == HEADLIGHT)
            return read_headlight(m_->vis);
        ElementValues values;
        values.moved = true;
        values.type = type;
        values.id = id;
        if (type == mjOBJ_LIGHT)
        {
            mju_copy3(values.pos, m_->light_pos + 3 * id);
            light_quat(m_->light_dir + 3 * id, values.quat);
            values.light_type = m_->light_type[id];
            values.active = m_->light_active[id];
            values.shadows = m_->light_castshadow[id];
            values.cutoff = m_->light_cutoff[id];
            std::copy(m_->light_diffuse + 3 * id, m_->light_diffuse + 3 * id + 3, values.rgba);
            std::copy(m_->light_ambient + 3 * id, m_->light_ambient + 3 * id + 3, values.ambient);
            std::copy(m_->light_specular + 3 * id, m_->light_specular + 3 * id + 3, values.specular);
            return values;
        }
        const mjtNum* pos = type == mjOBJ_BODY ? m_->body_pos : (type == mjOBJ_SITE ? m_->site_pos : m_->cam_pos);
        const mjtNum* quat = type == mjOBJ_BODY ? m_->body_quat : (type == mjOBJ_SITE ? m_->site_quat : m_->cam_quat);
        mju_copy3(values.pos, pos + 3 * id);
        mju_copy4(values.quat, quat + 4 * id);
        if (type == mjOBJ_CAMERA)
            values.fovy = m_->cam_fovy[id];
        if (type == mjOBJ_SITE)
        {
            values.shape = m_->site_type[id];
            mju_copy3(values.size, m_->site_size + 3 * id);
            std::copy(m_->site_rgba + 4 * id, m_->site_rgba + 4 * id + 4, values.rgba);
        }
        return values;
    }

    /**
     * @brief _set_element_values gives a site, a camera or a light, which has a name, its pose and its shape, etc. The caller
     *        must hold viewer_mutex_ and physics_mutex_.
     */
    void _set_element_values(const ElementValues& input)
    {
        if (input.type == HEADLIGHT)
        {
            write_headlight(input, m_->vis);
            changed_elements_[{HEADLIGHT, _element_name(HEADLIGHT, 0)}] = true;
            return;
        }
        const bool is_site = input.type == mjOBJ_SITE;
        const int i = input.id;
        if (input.type == mjOBJ_LIGHT)
            _set_light_values(input);
        else if (input.moved && !is_site)
        {
            const int body = m_->cam_bodyid[i];
            mjtNum quat[4];
            mju_copy3(m_->cam_pos + 3 * i, input.pos);
            mju_copy4(m_->cam_quat + 4 * i, input.quat);
            mju_mulPose(d_->cam_xpos + 3 * i, quat, d_->xpos + 3 * body, d_->xquat + 4 * body, input.pos, input.quat);
            mju_quat2Mat(d_->cam_xmat + 9 * i, quat);
        }
        else if (input.moved)
        {
            // As _set_site_pose(), with the pose in the frame of its body
            mju_copy3(m_->site_pos + 3 * i, input.pos);
            mju_copy4(m_->site_quat + 4 * i, input.quat);
            m_->site_sameframe[i] = mjSAMEFRAME_NONE;
            mju_copy3(site_pos0_.data() + 3 * i, input.pos);
            mju_copy4(site_quat0_.data() + 4 * i, input.quat);
            site_sameframe0_[i] = mjSAMEFRAME_NONE;
            const int body = m_->site_bodyid[i];
            mjtNum quat[4];
            mju_mulPose(d_->site_xpos + 3 * i, quat, d_->xpos + 3 * body, d_->xquat + 4 * body, input.pos, input.quat);
            mju_quat2Mat(d_->site_xmat + 9 * i, quat);
        }
        if (input.new_shape && input.type == mjOBJ_CAMERA)
            m_->cam_fovy[i] = input.fovy;
        else if (input.new_shape && is_site)
        {
            m_->site_type[i] = input.shape;
            mju_copy3(m_->site_size + 3 * i, input.size);
            std::copy(input.rgba, input.rgba + 4, m_->site_rgba + 4 * i);
        }
        changed_elements_[{input.type, mj_id2name(m_, input.type, i)}] |= input.new_shape;
        if (simulation_running_)
            _publish_state();
        else
        {
            mj_forward(m_, d_);
            _update_trails();
        }
    }

    void _set_light_values(const ElementValues& input)
    {
        const int i = input.id;
        if (input.moved)
        {
            const int body = m_->light_bodyid[i];
            mju_copy3(m_->light_pos + 3 * i, input.pos);
            light_direction(input.quat, m_->light_dir + 3 * i);
            mju_rotVecQuat(d_->light_xpos + 3 * i, input.pos, d_->xquat + 4 * body);
            mju_addTo3(d_->light_xpos + 3 * i, d_->xpos + 3 * body);
            mju_rotVecQuat(d_->light_xdir + 3 * i, m_->light_dir + 3 * i, d_->xquat + 4 * body);
        }
        if (input.new_shape)
        {
            m_->light_type[i] = input.light_type;
            m_->light_active[i] = input.active;
            m_->light_castshadow[i] = input.shadows;
            m_->light_cutoff[i] = input.cutoff;
            std::copy(input.rgba, input.rgba + 3, m_->light_diffuse + 3 * i);
            std::copy(input.ambient, input.ambient + 3, m_->light_ambient + 3 * i);
            std::copy(input.specular, input.specular + 3, m_->light_specular + 3 * i);
        }
    }

    /**
     * @brief _keep_changes writes the bodies, the sites, the cameras and the lights changed without recompiling in
     *        the specification, so that edit_scene() (which compiles it) keeps them. Main thread only (it owns the
     *        specification).
     */
    void _keep_changes()
    {
        struct Change
        {
            std::string name;
            mjtObj type = mjOBJ_BODY;
            int id = -1;  // of a body, which can have no name
            bool new_shape = false;
            mjtNum pos[3], quat[4], size[3], fovy = 0;
            int shape = 0;
            float rgba[4];
            ElementValues light;
        };
        std::vector<Change> changes;
        bool new_keyframes = false;  // the bodies start at other poses
        std::vector<double> key_qpos, key_mpos, key_mquat;
        std::vector<ValueChange> value_changes;
        {
            std::lock_guard<std::mutex> lock(physics_mutex_);
            value_changes.swap(value_changes_);
            for (const int& body : moved_bodies_)
            {
                Change& change = changes.emplace_back();
                change.id = body;
                const char* name = mj_id2name(m_, mjOBJ_BODY, body);
                change.name = name ? name : "";
                mju_copy3(change.pos, m_->body_pos + 3 * body);
                mju_copy4(change.quat, m_->body_quat + 4 * body);
                if (has_own_pose(movable(m_, body)))
                    new_keyframes = true;
            }
            if (new_keyframes)
            {
                key_qpos.assign(m_->key_qpos, m_->key_qpos + m_->nkey * m_->nq);
                key_mpos.assign(m_->key_mpos, m_->key_mpos + 3 * m_->nkey * m_->nmocap);
                key_mquat.assign(m_->key_mquat, m_->key_mquat + 4 * m_->nkey * m_->nmocap);
            }
            for (const auto& [object, new_shape] : changed_elements_)
            {
                const auto& [type, name] = object;
                const int id = _element_id(type, name);
                if (id < 0)
                    continue;
                const bool is_site = type == mjOBJ_SITE;
                Change& change = changes.emplace_back();
                change.name = name;
                change.type = type;
                change.new_shape = new_shape;
                if (type == mjOBJ_LIGHT || type == HEADLIGHT)
                {
                    change.light = _read_values(type, id);
                    mju_copy3(change.pos, change.light.pos);
                    mju_copy4(change.quat, change.light.quat);
                    continue;
                }
                mju_copy3(change.pos, (is_site ? m_->site_pos : m_->cam_pos) + 3 * id);
                mju_copy4(change.quat, (is_site ? m_->site_quat : m_->cam_quat) + 4 * id);
                if (!is_site)
                {
                    change.fovy = m_->cam_fovy[id];
                    continue;
                }
                mju_copy3(change.size, m_->site_size + 3 * id);
                change.shape = m_->site_type[id];
                std::copy(m_->site_rgba + 4 * id, m_->site_rgba + 4 * id + 4, change.rgba);
            }
            moved_bodies_.clear();
            changed_elements_.clear();
        }
        for (ValueChange& change : value_changes)
            _remember_values(change);
        int key = 0;
        for (mjsElement* e = mjs_firstElement(spec_, mjOBJ_KEY); new_keyframes && e; e = mjs_nextElement(spec_, e), key++)
        {
            auto part = [&](mjDoubleVec* values, const std::vector<double>& all) {
                const int size = m_->nkey > 0 ? static_cast<int>(all.size() / m_->nkey) : 0;
                if (size > 0 && key < m_->nkey)
                    mjs_setDouble(values, all.data() + key * size, size);
            };
            part(mjs_asKey(e)->qpos, key_qpos);
            part(mjs_asKey(e)->mpos, key_mpos);
            part(mjs_asKey(e)->mquat, key_mquat);
        }
        for (Change& change : changes)
        {
            if (change.type == HEADLIGHT)
            {
                write_headlight(change.light, spec_->visual);
                continue;
            }
            mjsElement* element = change.id < 0 ? mjs_findElement(spec_, change.type, change.name.c_str())
                                                : mjs_firstElement(spec_, change.type);
            while (change.id >= 0 && element && mjs_getId(element) != change.id)
                element = mjs_nextElement(spec_, element);
            if (!element || !_to_spec_frame(element, change.name, change.pos, change.quat))
                continue;
            auto set_pose = [&change](auto* object) {
                mju_copy3(object->pos, change.pos);
                mju_copy4(object->quat, change.quat);
                object->alt.type = mjORIENTATION_QUAT;
            };
            if (change.type == mjOBJ_BODY)
                set_pose(mjs_asBody(element));
            if (change.type == mjOBJ_CAMERA)
            {
                set_pose(mjs_asCamera(element));
                if (change.new_shape)
                    mjs_asCamera(element)->fovy = change.fovy;
            }
            if (change.type == mjOBJ_LIGHT)
            {
                mjsLight* light = mjs_asLight(element);
                mju_copy3(light->pos, change.pos);
                light_direction(change.quat, light->dir);
                if (change.new_shape)
                {
                    light->type = static_cast<mjtLightType>(change.light.light_type);
                    light->active = change.light.active;
                    light->castshadow = change.light.shadows;
                    light->cutoff = change.light.cutoff;
                    std::copy(change.light.rgba, change.light.rgba + 3, light->diffuse);
                    std::copy(change.light.ambient, change.light.ambient + 3, light->ambient);
                    std::copy(change.light.specular, change.light.specular + 3, light->specular);
                }
            }
            if (change.type != mjOBJ_SITE)
                continue;
            mjsSite* site = mjs_asSite(element);
            set_pose(site);
            // Its ends (fromto), if it had them, are now its pose and its size
            if (change.new_shape || std::isfinite(site->fromto[0]))
            {
                site->type = static_cast<mjtGeom>(change.shape);
                mju_copy3(site->size, change.size);
                std::copy(change.rgba, change.rgba + 4, site->rgba);
            }
            site->fromto[0] = std::numeric_limits<double>::quiet_NaN();
        }
    }

    /**
     * @brief _update_moved_links compiles the scene again if a link of a robot was moved, for what MuJoCo computes with its place. The state
     *        stays the same. Main thread only.
     */
    void _update_moved_links()
    {
        {
            std::lock_guard<std::mutex> lock(physics_mutex_);
            if (replaying_ || !std::exchange(moved_link_, false))
                return;
        }
        _edit_scene([](SceneBuilder&) {});
    }

    /**
     * @brief _to_spec_frame converts a pose in the frame of a body to the frame of the specification: a body or a site
     *        of a robot placed with SceneBuilder::add_robot() can be in one.
     */
    static bool _to_spec_frame(mjsElement* element, const std::string& name, mjtNum pos[3], mjtNum quat[4])
    {
        const mjsFrame* frame = mjs_getFrame(element);
        if (!frame)
            return true;
        if (mjs_getFrame(frame->element) || frame->alt.type != mjORIENTATION_QUAT)
        {
            report_warning("The new pose of \"" + name + "\" is not kept by edit_scene() (it is in a nested or rotated "
                           "frame).");
            return false;
        }
        mjtNum frame_quat[4], inverse[4], offset[3], q[4];
        mju_copy4(frame_quat, frame->quat);
        mju_normalize4(frame_quat);
        mju_negQuat(inverse, frame_quat);
        mju_sub3(offset, pos, frame->pos);
        mju_rotVecQuat(pos, offset, inverse);
        mju_mulQuat(q, inverse, quat);
        mju_copy4(quat, q);
        return true;
    }

    /**
     * @brief _named_keyframes the keyframes of the model (their names and values), to keep them when a joint is added or
     *        removed, with _set_named_keyframes().
     */
    std::vector<std::pair<std::string, NamedState>> _named_keyframes()
    {
        std::lock_guard<std::mutex> lock(physics_mutex_);
        const std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(m_), &mj_deleteData);
        std::vector<std::pair<std::string, NamedState>> keyframes;
        for (int k = 0; k < m_->nkey; k++)
        {
            const char* name = mj_id2name(m_, mjOBJ_KEY, k);
            mj_resetDataKeyframe(m_, data.get(), k);
            keyframes.emplace_back(name ? name : "", _named_state(m_, data.get()));
        }
        return keyframes;
    }

    void _set_named_keyframes(const std::vector<std::pair<std::string, NamedState>>& keyframes)
    {
        std::lock_guard<std::mutex> lock(physics_mutex_);
        const std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(m_), &mj_deleteData);
        std::size_t unnamed = 0;  // these are found by their order
        mjsElement* e = mjs_firstElement(spec_, mjOBJ_KEY);
        for (int k = 0; k < m_->nkey && e; k++, e = mjs_nextElement(spec_, e))
        {
            const char* id_name = mj_id2name(m_, mjOBJ_KEY, k);
            const std::string name = id_name ? id_name : "";
            std::size_t i = name.empty() ? unnamed : 0;
            while (i < keyframes.size() && keyframes[i].first != name)
                i++;
            if (name.empty())
                unnamed = i + 1;
            if (i >= keyframes.size())
                continue;
            mj_resetDataKeyframe(m_, data.get(), k);
            _set_named_state(m_, data.get(), keyframes[i].second);
            const mjsKey* key = mjs_asKey(e);
            auto set = [&](mjDoubleVec* part, mjtNum* values, const mjtNum* from, const int& size) {
                mju_copy(values + k * size, from, size);
                mjs_setDouble(part, from, size);
            };
            set(key->qpos, m_->key_qpos, data->qpos, m_->nq);
            set(key->qvel, m_->key_qvel, data->qvel, m_->nv);
            set(key->mpos, m_->key_mpos, data->mocap_pos, 3 * m_->nmocap);
            set(key->mquat, m_->key_mquat, data->mocap_quat, 4 * m_->nmocap);
            set(key->ctrl, m_->key_ctrl, data->ctrl, m_->nu);
            set(key->act, m_->key_act, data->act, m_->na);
        }
    }

    /**
     * @brief A change of the scene to a model that was checked (compiled) before. While it exists, it pauses only what
     *        must be paused (and at the end that continues, also if the change fails): the viewer if the GPU context must
     *        be rebuilt, the physics thread if its period (the timestep) changes, and the cameras (their scenes are
     *        remade). Otherwise the threads only wait for the locks while the model is recompiled. Main thread only.
     */
    struct SceneChange
    {
        Impl& impl;
        const bool gpu_resources_change;
        const bool rebuild_gpu_context;
        const bool restart_physics;
        SceneChange(Impl& simulator, const mjModel* checked)
            : impl(simulator), gpu_resources_change(!same_gpu_resources(checked, simulator.m_)),
              rebuild_gpu_context(simulator.window_ && gpu_resources_change),
              restart_physics(simulator.simulation_running_ && checked->opt.timestep != simulator.m_->opt.timestep)
        {
            if (restart_physics)
                impl._stop_simulation(true);
            if (rebuild_gpu_context)
                impl._stop_viewer();  // the OpenGL context is now current in this thread
            if (impl.cameras_)
                impl.cameras_->pause();
            impl._stop_filament();
        }
        SceneChange(const SceneChange&) = delete;
        SceneChange& operator=(const SceneChange&) = delete;
        ~SceneChange()
        {
            impl._change_camera_renderers([this](auto& renderers) {
                std::erase_if(renderers, [this](const auto& x) { return mj_name2id(impl.m_, mjOBJ_CAMERA, x.first.c_str()) < 0; });
            });
            impl._start_filament();
            if (impl.cameras_)
            {
                try
                {
                    impl.cameras_->model_changed(gpu_resources_change);
                }
                catch (const std::exception& e)
                {
                    report_warning(std::string("The cameras could not be updated: ") + e.what());
                }
            }
            if (impl.gui_)  // a camera removed and added again is shown again
                impl.gui_->request_camera_windows();
            if (rebuild_gpu_context)
                impl._start_viewer();
            if (restart_physics)
                impl._start_simulation(true);
        }
    };

    /**
     * @brief _edit_scene edits the scene (see Simulator::edit_scene()). Main thread only.
     * @param previous If given, it gets the scene before the edit. The caller then owns it.
     * @param ends_recording False: the recording of the simulation goes on with the new scene.
     */
    void _edit_scene(const std::function<void(SceneBuilder&)>& edit, mjSpec** previous = nullptr, const bool& ends_recording = true)
    {
        Impl& impl = *this;
        _check_not_replaying("edit_scene");
        const MessageScope plugin_scope(messages_);
        std::optional<PluginList::Change> plugin_change;  // it ends when the scene is complete, or as it was
        if (ends_recording)
            _end_state_recording("the scene was edited");
        const MessageScope scope(messages_, true);  // it compiles again what was already loaded
        _keep_changes();  // what was moved in the GUI, or with set_initial_pose(), etc., stays where it is

        // Edit the specification, and check the result before changing the model, since a failed
        // mj_recompile() would leave the model and the data invalid. The checks compile a copy: the
        // specification itself must only be compiled by mj_recompile(), which maps the state of the
        // previous compilation to the new model.
        mjSpec* backup = mj_copySpec(impl.spec_);
        if (!backup)
            throw std::runtime_error(std::string("Bad call in Simulator::edit_scene. Failed to copy the scene."));
        struct Compiled
        {
            mjSpec* spec = nullptr;
            mjModel* model = nullptr;
            ~Compiled()
            {
                if (model) mj_deleteModel(model);
                if (spec) mj_deleteSpec(spec);
            }
        };
        std::vector<std::string> added_files;
        try
        {
            SceneBuilder scene(std::make_unique<SceneBuilder::Impl>(impl.spec_, impl.m_));
            edit(scene);

            // An object with another type of body (set_body()) stays where it is now
            for (const std::string& name : scene.impl_->retyped_bodies_)
            {
                const auto renamed = scene.impl_->renamed_bodies_.find(name);
                std::lock_guard<std::mutex> lock(physics_mutex_);
                const int id = mj_name2id(m_, mjOBJ_BODY,
                                          (renamed != scene.impl_->renamed_bodies_.end() ? renamed->second : name).c_str());
                mjsBody* body = mjs_findBody(spec_, name.c_str());
                if (id < 0 || !body || scene.impl_->was_removed(mjOBJ_BODY, name))
                    continue;
                mjtNum pos[3], quat[4];
                mju_copy3(pos, d_->xpos + 3 * id);
                mju_copy4(quat, d_->xquat + 4 * id);
                if (!_to_spec_frame(body->element, name, pos, quat))
                    continue;
                mju_copy3(body->pos, pos);
                mju_copy4(body->quat, quat);
            }
            // MuJoCo does not adapt the keyframes to a joint that is added to a body, or removed from it
            std::vector<std::pair<std::string, NamedState>> keyframes;
            if (scene.impl_->new_body_types_)
            {
                keyframes = _named_keyframes();
                scene.impl_->add_empty_keyframes(scene.impl_->take_keyframes());
            }

            // The files of the robots added by the edit (meshes, textures). A model loaded from a file
            // has no virtual file system: the one created here falls back to the file system.
            if (!scene.impl_->assets_.empty() && !impl.vfs_)
            {
                impl.vfs_.reset(new mjVFS);
                mj_defaultVFS(impl.vfs_.get());
            }
            for (const auto& [name, content] : scene.impl_->assets_)
            {
                const int result = content.size() > static_cast<std::size_t>(std::numeric_limits<int>::max())
                    ? -1 : mj_addBufferVFS(impl.vfs_.get(), name.c_str(), content.data(),
                                           static_cast<int>(content.size()));
                if (result == 0)
                    added_files.push_back(name);
                else if (result != 2)  // 2: already there, the same file (its path has the hash of its content)
                    throw std::runtime_error(std::string("Bad call in Simulator::edit_scene. Failed to add the file \"")
                                             + name + "\" to the scene.");
            }

            // Check the edited scene
            Compiled check;
            check.spec = mj_copySpec(impl.spec_);
            check.model = check.spec ? mj_compile(check.spec, impl.vfs_.get()) : nullptr;
            if (!check.model)
                throw std::runtime_error(std::string("Bad call in Simulator::edit_scene. Invalid scene: ")
                                         + mjs_getError(check.spec ? check.spec : impl.spec_));

            plugin_change.emplace(plugins_, *interface_);
            const SceneChange change(impl, check.model);
            impl.recompile(*scene.impl_, change.rebuild_gpu_context);
            if (scene.impl_->new_body_types_)
                _set_named_keyframes(keyframes);
            _follow_cut_objects(*scene.impl_);
            impl.memory_files_.insert(scene.impl_->assets_.begin(), scene.impl_->assets_.end());
        }
        catch (...)
        {
            mj_deleteSpec(impl.spec_);
            impl.spec_ = backup;
            for (const auto& name : added_files)
                mj_deleteFileVFS(impl.vfs_.get(), name.c_str());
            throw;
        }
        if (previous)
            *previous = backup;
        else
            mj_deleteSpec(backup);
    }

    /**
     * @brief _file_to_write checks the name of a file to save a model, and returns its path. It ends in .xml.
     */
    static std::filesystem::path _file_to_write(const std::string& file_name, const std::string& function_name)
    {
        namespace fs = std::filesystem;
        fs::path file = file_name;
        if (file.extension().empty())
            file += ".xml";
        const fs::path folder = fs::absolute(file).parent_path();
        if (file.filename().empty() || file.extension() != ".xml")
            throw std::invalid_argument(function_name + ". The name of the file \"" + file_name + "\" must end in .xml.");
        if (!fs::is_directory(folder))
            throw std::invalid_argument(function_name + ". There is no folder \"" + folder.string() + "\".");
        return folder / file.filename();
    }

    /**
     * @brief _write_model writes a specification and its files (see Simulator::save_model()). Main thread only.
     */
    void _write_model(const mjSpec* spec, const std::filesystem::path& file, SceneTexts texts, const std::string& function_name,
                      const SceneBuilder::Impl::Files& other_files = {})
    {
        namespace fs = std::filesystem;
        const fs::path folder = file.parent_path();
        // Saving changes for a moment the attached models, which the copy that is being recorded also has
        if (const auto recorder = _state_recorder())
            recorder->wait_for_model();
        add_version(texts, get_version());
        SceneBuilder::Impl::SavedScene scene = SceneBuilder::Impl::save(spec, memory_files_, model_folder_, folder, texts);
        scene.xml = with_comment(scene.xml, get_version());
        scene.files.insert(other_files.begin(), other_files.end());

        auto write = [&](const fs::path& path, const void* content, const std::size_t& size) {
            std::ofstream stream(path, std::ios::binary);
            stream.write(static_cast<const char*>(content), static_cast<std::streamsize>(size));
            stream.close();
            if (!stream)
                throw std::runtime_error(function_name + ". Failed to write the file \"" + path.string() + "\".");
        };
        std::error_code error;
        for (const auto& [name, content] : scene.files)
        {
            const fs::path path = folder / name;
            fs::create_directories(path.parent_path(), error);
            if (!fs::exists(path))  // otherwise it is the same file
                write(path, content.data(), content.size());
        }
        // The model at the end, and at once: if something fails, the previous file is still there
        fs::path unfinished = file;
        unfinished += ".part";
        write(unfinished, scene.xml.data(), scene.xml.size());
        fs::rename(unfinished, file, error);
        if (error)
        {
            const std::string reason = error.message();
            fs::remove(unfinished, error);
            throw std::runtime_error(function_name + ". Failed to write the file \"" + file.string() + "\": " + reason);
        }
        file_history_.add_recent(file.string());
    }

    /**
     * @brief _save_model saves the scene (see Simulator::save_model()). Main thread only.
     */
    void _save_model(const std::string& file_name)
    {
        const std::string function_name = "Bad call in Simulator::save_model";
        const std::filesystem::path file = _file_to_write(file_name, function_name);
        _keep_changes();
        SceneTexts texts = _layer_texts();
        texts.merge(write_plugin_settings(plugins_.all_settings()));
        SavedDrawings drawings = _saved_drawings();
        drawings.view = _saved_view();
        const SceneBuilder::Impl::Files fonts = _copy_fonts(drawings, file.parent_path());
        texts.merge(write_drawings(drawings));
        _write_model(spec_, file, std::move(texts), function_name, fonts);
    }

    /**
     * @brief _save_robot saves a body of the world, with what hangs from it (see Simulator::save_robot()). Main thread only.
     */
    void _save_robot(const std::string& body, const std::string& file_name)
    {
        const std::string function_name = "Bad call in Simulator::save_robot";
        const std::filesystem::path file = _file_to_write(file_name, function_name);
        _keep_changes();
        const std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> robot(
            SceneBuilder::Impl::only_robot(spec_, m_, vfs_.get(), body, function_name), &mj_deleteSpec);
        _write_model(robot.get(), file, {}, function_name);
        if (!gui_)
            return;
        // The library shows it, if its folder is in it
        for (const std::string& folder : file_history_.library_folders())
        {
            const std::filesystem::path relative = file.lexically_relative(folder);
            if (!relative.empty() && *relative.begin() != "..")
                gui_->read_library_folder(folder);
        }
    }

    /**
     * @brief _run_scene_edits adds, removes, renames or moves to another body what was asked in the GUI. Main thread only.
     */
    void _run_scene_edits()
    {
        for (const MujocoGui::SceneEdit& edit : gui_->take_scene_edits())
        {
            try
            {
                _keep_changes();  // they are before this one in the history
                HistoryEntry entry = _run_scene_edit(edit);
                _add_to_history(std::move(entry));
            }
            catch (const std::exception& e)
            {
                std::cerr << "mujoco_stage: " << e.what() << std::endl;
                const bool is_setting = edit.action == MujocoGui::SceneEdit::Action::SET_PLUGIN_SETTING;
                gui_->show_message(is_setting ? "The setting was not changed" : "The scene was not changed", e.what(), true);
                std::lock_guard<std::mutex> lock(viewer_mutex_);
                gui_->scene_edit_failed();
            }
        }
    }

    /**
     * @brief _run_scene_edit runs a change of the scene, and returns how to undo it. Main thread only.
     */
    HistoryEntry _run_scene_edit(const MujocoGui::SceneEdit& edit)
    {
        using Action = MujocoGui::SceneEdit::Action;
        using Sensor = MujocoGui::SceneEdit::Sensor;
        using ELEMENT = SceneBuilder::ELEMENT;
        auto element_of = [](const mjtObj& type) {
            return type == mjOBJ_BODY || type == mjOBJ_GEOM ? ELEMENT::BODY : type == mjOBJ_SITE ? ELEMENT::SITE
                   : type == mjOBJ_CAMERA ? ELEMENT::CAMERA : type == mjOBJ_JOINT ? ELEMENT::JOINT
                   : type == mjOBJ_ACTUATOR ? ELEMENT::ACTUATOR : type == mjOBJ_EQUALITY ? ELEMENT::CONSTRAINT : ELEMENT::LIGHT;
        };
        // Moves the camera away if what was added does not fit in the view
        auto show_up_to = [this](const double& reach) {
            std::lock_guard<std::mutex> lock(viewer_mutex_);
            CameraView view = _camera_view();
            if (view.distance >= 2.2 * reach || cam_.type == mjCAMERA_FIXED)
                return;
            view.distance = 2.2 * reach;
            _set_camera_view(view);
        };
        // The farthest corner of its box, if it has a pose
        auto reach_of_box = [&]() {
            double square = 0;
            for (int k = 0; k < 3; k++)
                square += std::pow(std::max(std::abs(edit.low[k]), std::abs(edit.high[k])), 2);
            return std::sqrt(square);
        };
        std::string name = edit.name;
        HistoryEntry entry;
        // Its renderer is forgotten with its old name
        std::optional<RENDERER> renamed_camera;
        if (edit.action == Action::RENAME && edit.type == mjOBJ_CAMERA)
            renamed_camera = _get_camera_renderer(edit.name);
        entry.body_layers = body_layers_.given();
        entry.redo = entry.undo = edit;
        mjSpec* previous = nullptr;
        switch (edit.action)
        {
        // They do not recompile the scene, so the GUI has nothing to find again
        case Action::SET_INTEGRATOR:
            entry.label = "change the integrator";
            entry.undo.integrator = _integrator();
            _set_integrator(edit.integrator, false);
            return entry;
        case Action::CHANGE_LAYERS:
        {
            const SceneTexts before = _layer_texts();
            entry.layers = std::make_shared<LayerChange>(edit.layers);
            entry.label = entry.layers->label();
            entry.layers->run(*interface_, _layer_elements());
            entry.in_file = _layer_texts() != before;
            return entry;
        }
        case Action::SET_PLUGIN_SETTING:
        {
            // To undo it, the plugin can have been removed
            const std::vector<PluginSetting> settings = plugins_.settings(edit.plugin);
            const auto setting = std::find_if(settings.begin(), settings.end(), [&](const auto& s) { return s.name == edit.setting; });
            if (setting != settings.end())
                entry.undo.value = setting->value;
            entry.label = "change " + edit.setting + " of the plugin " + edit.plugin;
            const MessageScope scope(messages_);
            plugins_.restore_setting(edit.plugin, edit.setting, edit.value, *interface_);
            return entry;
        }
        case Action::SET_TIMESTEP:
            entry.label = "change the timestep";
            entry.undo.timestep = m_->opt.timestep;
            _set_timestep(edit.timestep, false);
            return entry;
        case Action::ADD:
        {
            // The first free name: sphere, sphere_2, ... Its sensors, and the body of a rangefinder of the
            // world, are named after it
            auto is_used = [&]() {
                for (const mjtObj& type : {mjOBJ_SITE, mjOBJ_BODY, mjOBJ_GEOM, mjOBJ_CAMERA, mjOBJ_LIGHT, mjOBJ_JOINT, mjOBJ_ACTUATOR})
                    if (mj_name2id(m_, type, name.c_str()) >= 0)
                        return true;
                for (const char* suffix : SceneBuilder::Impl::sensor_suffixes_)
                    if (edit.sensor != Sensor::NONE && mj_name2id(m_, mjOBJ_SENSOR, (name + suffix).c_str()) >= 0)
                        return true;
                // Those that add_floor() adds
                if (edit.type == mjOBJ_GEOM && (mj_name2id(m_, mjOBJ_TEXTURE, (name + "_texture").c_str()) >= 0
                                                || mj_name2id(m_, mjOBJ_MATERIAL, (name + "_material").c_str()) >= 0))
                    return true;
                return false;
            };
            for (int k = 2; is_used(); k++)
                name = edit.name + "_" + std::to_string(k);
            entry.redo.name = entry.undo.name = name;
            entry.undo.action = Action::REMOVE;
            entry.label = "add " + name;
            const Vector4d rgba(edit.rgba[0], edit.rgba[1], edit.rgba[2], edit.rgba[3]);
            const bool is_mesh = edit.type == mjOBJ_BODY && edit.shape == mjGEOM_MESH;
            double reach = 0;
            if (is_mesh && !edit.has_pose)
            {
                // The center of its base is placed
                const mjtNum base[3] = {0.5 * (edit.low[0] + edit.high[0]), 0.5 * (edit.low[1] + edit.high[1]), edit.low[2]};
                Box box;
                mju_sub3(box.low, edit.low, base);
                mju_sub3(box.high, edit.high, base);
                reach = _find_free_place(box, entry.redo.pos);
                mju_subFrom3(entry.redo.pos, base);
                entry.redo.has_pose = true;
            }
            const DQ pose = pose_from_mujoco(entry.redo.pos, entry.redo.quat);
            const Vector3d size(edit.size[0], edit.size[1], edit.size[2]);
            // A joint fixes first a free body to the world, where it is now. It is undone with the scene before it
            bool is_fixed = false;
            if (edit.type == mjOBJ_JOINT)
            {
                std::lock_guard<std::mutex> lock(physics_mutex_);
                const int body = mj_name2id(m_, mjOBJ_BODY, edit.parent.c_str());
                is_fixed = body > 0 && m_->body_jntnum[body] > 0 && m_->jnt_type[m_->body_jntadr[body]] == mjJNT_FREE;
                if (is_fixed)
                    entry.state = _named_state(m_, d_);
            }
            _edit_scene([&](SceneBuilder& scene) {
                if (is_fixed)
                    scene.set_body(edit.parent, SceneBuilder::BODY::FIXED);
                if (edit.type == mjOBJ_CAMERA)
                    scene.add_camera(name, pose, edit.parent, edit.fovy, edit.resolution[0], edit.resolution[1]);
                else if (edit.type == mjOBJ_JOINT)
                    scene.add_joint(name, edit.parent, edit.joint.type, _vector_of(edit.pos), _vector_of(edit.joint.axis));
                else if (edit.type == mjOBJ_ACTUATOR)
                    scene.add_actuator(name, edit.parent, edit.actuator.type, edit.actuator.gain, edit.actuator.damping);
                else if (edit.type == mjOBJ_LIGHT)
                {
                    scene.add_light(name, translation(pose), _light_direction(pose), edit.directional, edit.parent);
                    // Inside a body, its shadow would cover everything
                    if (edit.parent != "world")
                        mjs_asLight(mjs_findElement(scene.impl_->spec_, mjOBJ_LIGHT, name.c_str()))->castshadow = 0;
                }
                else if (edit.sensor == Sensor::IMU)
                    scene.add_imu(name, pose, edit.parent);
                else if (edit.sensor == Sensor::FORCE_TORQUE)
                    scene.add_force_torque_sensor(name, pose, edit.parent);
                else if (edit.sensor == Sensor::TOUCH)
                    scene.add_touch_sensor(name, pose, size, edit.parent);
                else if (edit.sensor == Sensor::RANGEFINDER)
                    scene.add_rangefinder(name, pose, edit.parent == "world" ? "" : edit.parent);
                else if (edit.type == mjOBJ_SITE)
                    scene.add_site(name, pose, _site_shape(edit.shape), size, rgba, edit.parent);
                else if (edit.type == mjOBJ_GEOM)
                    scene.add_floor(name);
                else if (is_mesh)
                    scene.add_mesh(name, pose, edit.file, SceneBuilder::BODY::FREE, rgba, 1.0, edit.scale, "",
                                   DQ(0, edit.origin[0], edit.origin[1], edit.origin[2]));
                else
                {
                    scene.add_box(name, pose, size, SceneBuilder::BODY::FREE, rgba, 1.0);
                    scene.set_shape(name, _site_shape(edit.shape), size);
                }
            }, is_fixed ? &previous : nullptr);
            if (is_mesh)
                show_up_to(reach);
            break;
        }
        case Action::ADD_MODEL:
        {
            // The first free name, also for what is in the model: ur5e, ur5e_2, ...
            auto is_used = [&]() {
                const std::string prefix = name + "_";
                for (const char* text = m_->names; text < m_->names + m_->nnames; text += std::strlen(text) + 1)
                    if (std::strncmp(text, prefix.c_str(), prefix.size()) == 0)
                        return true;
                return false;
            };
            for (int k = 2; is_used(); k++)
                name = edit.name + "_" + std::to_string(k);
            entry.label = "add " + name;
            // An environment has only one place, and replaces the other one, the floor and the lights, as when it is an asset
            const bool is_environment = !edit.robot && is_environment_file(edit.file);
            const std::set<std::string> replaced = is_environment ? _replaced_surroundings(true) : std::set<std::string>();
            double reach = is_environment ? 0 : reach_of_box();
            if (is_environment)
                mju_zero3(entry.redo.pos);
            else if (!edit.has_pose && edit.robot)
            {
                CompiledModel compiled;
                compile_model(edit.robot->model, compiled);
                reach = _find_free_place(_box_of(compiled.model), entry.redo.pos);
            }
            else if (!edit.has_pose)
                reach = _find_free_place(_box_of(edit.file), entry.redo.pos);
            entry.redo.has_pose = true;
            const DQ pose = pose_from_mujoco(entry.redo.pos, entry.redo.quat);
            const std::string prefix = name + "_";
            // It is undone with the scene before it: what it brings is much more than its bodies
            _edit_scene([&](SceneBuilder& scene) {
                if (is_environment)
                    _remove_surroundings(scene, replaced, true);
                if (edit.robot)
                    scene.add_robot(*edit.robot, prefix, pose);
                else
                    entry.redo.bodies = scene.add_model_from_file(edit.file, prefix, pose);
            }, &previous);
            for (int b = 1; b < m_->nbody && edit.robot; b++)  // the only one of a robot in the world
                if (const char* body = m_->body_parentid[b] == 0 ? mj_id2name(m_, mjOBJ_BODY, b) : nullptr)
                    if (std::string(body).rfind(prefix, 0) == 0)
                        entry.redo.bodies = {body};
            name = entry.redo.bodies.empty() ? prefix : entry.redo.bodies.front();
            const std::size_t count = entry.redo.bodies.size();
            const std::string label = prefix.substr(0, prefix.size() - 1);
            if (is_environment)
                _show_environment(name, label);
            else
                gui_->show_message("Added " + label + (count > 1 ? ": " + std::to_string(count) + " bodies" : ""),
                                   edit.robot ? edit.robot->model.name : edit.file, false);
            show_up_to(reach);
            break;
        }
        case Action::ADD_ASSET:
        {
            // A floor replaces those of the scene: the planes of its world, at the same height and looking up. An environment
            // has its floor and its lights: it also replaces the other environment, and the lights of the world
            const bool is_floor = edit.type == mjOBJ_GEOM, is_environment = edit.asset.rfind("environment_", 0) == 0;
            const std::set<std::string> replaced = is_floor || is_environment ? _replaced_surroundings(is_environment)
                                                                              : std::set<std::string>();
            // The first free name: chair, chair_2, ...
            auto is_used = [&]() {
                for (const mjtObj& type : {mjOBJ_SITE, mjOBJ_BODY, mjOBJ_GEOM, mjOBJ_CAMERA, mjOBJ_LIGHT})
                    if (mj_name2id(m_, type, name.c_str()) >= 0)
                        return true;
                return false;
            };
            for (int k = 2; is_used(); k++)
                name = edit.name + "_" + std::to_string(k);
            entry.label = "add " + name;
            double reach = is_floor || is_environment ? 0 : reach_of_box();
            if (is_floor || is_environment)
                mju_zero3(entry.redo.pos);
            else if (!edit.has_pose)
            {
                SceneBuilder alone;
                alone.add_asset(name, edit.asset);
                CompiledModel compiled;
                compile_model(alone.build(), compiled);
                reach = _find_free_place(_box_of(compiled.model), entry.redo.pos);
            }
            entry.redo.has_pose = true;
            const DQ pose = pose_from_mujoco(entry.redo.pos, entry.redo.quat);
            _edit_scene([&](SceneBuilder& scene) {
                _remove_surroundings(scene, replaced, is_environment);
                scene.add_asset(name, edit.asset, pose);
            }, &previous);
            if (is_environment)
                _show_environment(name, name);
            show_up_to(reach);
            break;
        }
        case Action::REMOVE:
        {
            entry.label = "delete " + name;
            {
                std::lock_guard<std::mutex> lock(physics_mutex_);
                entry.state = _named_state(m_, d_);
            }
            _edit_scene([&](SceneBuilder& scene) {
                scene.remove(name, element_of(edit.type));
            }, &previous);
            break;
        }
        case Action::DUPLICATE:
        {
            const DQ pose = edit.has_pose ? pose_from_mujoco(edit.pos, edit.quat) : _pose_of_copy(edit.type, name);
            entry.redo.has_pose = true;
            const VectorXd p = translation(pose).vec3(), q = rotation(pose).vec4();
            mju_copy3(entry.redo.pos, p.data());
            mju_copy4(entry.redo.quat, q.data());
            entry.label = "duplicate " + name;
            std::set<std::string> old_actuators;
            for (int a = 0; a < m_->nu; a++)
                if (const char* actuator = mj_id2name(m_, mjOBJ_ACTUATOR, a))
                    old_actuators.insert(actuator);
            _edit_scene([&](SceneBuilder& scene) { name = scene.duplicate(edit.name, pose, element_of(edit.type)); });
            if (edit.type == mjOBJ_BODY)
                _copy_joint_positions(name, old_actuators);
            entry.undo.action = Action::REMOVE;
            entry.undo.name = name;
            break;
        }
        case Action::EDIT:
        {
            entry.label = "change " + name;
            SceneBuilder::Impl::ObjectEdit object;
            object.new_shape = edit.new_shape;
            object.new_color = edit.new_color;
            object.new_mass = edit.new_mass;
            object.new_friction = edit.new_friction;
            object.new_collisions = edit.new_collisions;
            object.new_body = edit.new_body;
            object.shape = edit.shape;
            std::copy(edit.size, edit.size + 3, object.size);
            std::copy(edit.rgba, edit.rgba + 4, object.rgba);
            object.mass = edit.mass;
            object.friction = edit.friction;
            object.collides = edit.collides;
            object.body = edit.body == Movable::FREE        ? SceneBuilder::BODY::FREE
                          : edit.body == Movable::KINEMATIC ? SceneBuilder::BODY::KINEMATIC
                                                                       : SceneBuilder::BODY::FIXED;
            {
                std::lock_guard<std::mutex> lock(physics_mutex_);
                const int body = mj_name2id(m_, mjOBJ_BODY, name.c_str());
                if (body < 0 || m_->body_geomnum[body] != 1)
                    throw std::runtime_error("There is no object \"" + name + "\" in the scene.");
                const int geom = m_->body_geomadr[body];
                mju_copy3(object.geom_pos, m_->geom_pos + 3 * geom);
                mju_copy4(object.geom_quat, m_->geom_quat + 4 * geom);
                // An object with another type of body stays where it is now
                object.pose = edit.has_pose ? pose_from_mujoco(edit.pos, edit.quat)
                                            : pose_from_mujoco(d_->xpos + 3 * body, d_->xquat + 4 * body);
                if (edit.new_body)
                    entry.state = _named_state(m_, d_);
            }
            const VectorXd p = translation(object.pose).vec3(), q = rotation(object.pose).vec4();
            mju_copy3(entry.redo.pos, p.data());
            mju_copy4(entry.redo.quat, q.data());
            entry.redo.has_pose = true;
            auto values = std::make_shared<SceneBuilder::Impl::ObjectValues>();
            _edit_scene([&](SceneBuilder& scene) {
                *values = scene.impl_->object_values(name);
                scene.impl_->edit_object(name, object);
            }, edit.new_body ? &previous : nullptr);
            if (!edit.new_body)
                entry.object = values;
            break;
        }
        case Action::SET_MASS:
        {
            entry.label = "change the mass of " + name;
            {
                std::lock_guard<std::mutex> lock(physics_mutex_);
                const int body = mj_name2id(m_, mjOBJ_BODY, name.c_str());
                if (body < 0)
                    throw std::runtime_error("There is no object \"" + name + "\" in the scene.");
                entry.undo.mass = has_joints(m_, body) ? m_->body_mass[body] : m_->body_subtreemass[body];
            }
            _edit_scene([&](SceneBuilder& scene) { scene.set_mass(name, edit.mass); });
            break;
        }
        case Action::SCALE:
        {
            entry.label = "scale " + name;
            {
                std::lock_guard<std::mutex> lock(physics_mutex_);
                entry.state = _named_state(m_, d_);
            }
            _edit_scene([&](SceneBuilder& scene) {
                scene.scale(name, Vector3d(edit.size[0], edit.size[1], edit.size[2]), ELEMENT::BODY);
            }, &previous);
            break;
        }
        case Action::SET_MATERIAL:
        case Action::SET_TEXTURE:
        {
            const bool is_texture = edit.action == Action::SET_TEXTURE;
            const bool is_relief = edit.map == mjTEXROLE_NORMAL, is_roughness = edit.map == mjTEXROLE_ROUGHNESS;
            entry.label = std::string(!is_texture    ? "change the material of "
                                      : is_relief    ? "change the relief of "
                                      : is_roughness ? "change the roughness map of "
                                                     : "change the image of ") + name;
            const ELEMENT element = edit.type == mjOBJ_SITE ? ELEMENT::SITE : ELEMENT::BODY;  // or a geometry
            _edit_scene([&](SceneBuilder& scene) {
                entry.undo.materials = scene.impl_->materials_of(name, element);
                entry.undo.colors = scene.impl_->colors_of(name, element);
                if (!edit.materials.empty())
                {
                    scene.impl_->restore_materials(name, element, edit.materials);
                    scene.impl_->restore_colors(name, element, edit.colors);
                }
                else if (is_texture && edit.new_texture && is_relief)
                    scene.set_normal_map(name, edit.file, element);
                else if (is_texture && edit.new_texture && is_roughness)
                    scene.set_roughness_map(name, edit.file, element);
                else if (is_texture && edit.new_texture)
                    scene.set_texture(name, edit.file, {edit.repeat[0], edit.repeat[1]}, element);
                else if (is_texture)
                    scene.set_texture_repeat(name, {edit.repeat[0], edit.repeat[1]}, element);
                else if (edit.material)
                    scene.set_material(name, *edit.material, element);
                else
                    scene.set_material(name, edit.metallic, edit.roughness, element);
            });
            break;
        }
        case Action::SET_COLOR:
        {
            entry.label = "change the color of " + name;
            const Vector4d rgba(edit.rgba[0], edit.rgba[1], edit.rgba[2], edit.rgba[3]);
            _edit_scene([&](SceneBuilder& scene) {
                entry.undo.colors = scene.impl_->colors_of(name, ELEMENT::BODY);
                if (!edit.colors.empty())
                    scene.impl_->restore_colors(name, ELEMENT::BODY, edit.colors);
                else if (edit.geometries.empty())
                    scene.set_color(name, rgba);
                for (const int& geometry : edit.colors.empty() ? edit.geometries : std::vector<int>())
                    scene.set_color(name, rgba, geometry);
            });
            break;
        }
        case Action::EDIT_JOINT:
        {
            entry.label = "change " + name;
            {
                std::lock_guard<std::mutex> lock(physics_mutex_);
                const int id = mj_name2id(m_, mjOBJ_JOINT, name.c_str());
                if (id < 0)
                    throw std::runtime_error("There is no joint \"" + name + "\" in the scene.");
                MujocoGui::read_joint(m_, id, entry.undo);
            }
            _edit_scene([&](SceneBuilder& scene) {
                const MujocoGui::SceneEdit::Joint& joint = edit.joint;
                constexpr double infinity = std::numeric_limits<double>::infinity();
                if (joint.new_axis)
                    scene.set_joint_axis(name, _vector_of(edit.pos), _vector_of(joint.axis));
                if (joint.new_limits)
                    scene.set_joint_limits(name, joint.limited ? joint.range[0] : -infinity, joint.limited ? joint.range[1] : infinity);
                if (joint.new_damping)
                    scene.set_joint_damping(name, joint.damping);
                if (joint.new_friction)
                    scene.set_joint_friction(name, joint.friction);
                if (joint.new_armature)
                    scene.set_joint_armature(name, joint.armature);
            });
            break;
        }
        case Action::EDIT_ACTUATOR:
        {
            entry.label = "change " + name;
            {
                std::lock_guard<std::mutex> lock(physics_mutex_);
                const int id = mj_name2id(m_, mjOBJ_ACTUATOR, name.c_str());
                const auto gains = id >= 0 ? actuator_gains(m_, id) : std::nullopt;
                if (!gains)
                    throw std::runtime_error("The gains of \"" + name + "\" cannot be changed.");
                entry.undo.actuator = *gains;
            }
            _edit_scene([&](SceneBuilder& scene) { scene.set_actuator_gains(name, edit.actuator.gain, edit.actuator.damping); });
            break;
        }
        case Action::ADD_GEOMETRY:
        {
            entry.label = "add a geometry to " + name;
            const Vector4d rgba(edit.rgba[0], edit.rgba[1], edit.rgba[2], edit.rgba[3]);
            int geometry = 0;
            _edit_scene([&](SceneBuilder& scene) {
                geometry = scene.add_geometry(name, _site_shape(edit.shape), Vector3d(edit.size[0], edit.size[1], edit.size[2]),
                                              pose_from_mujoco(edit.pos, edit.quat), rgba, edit.mass);
            });
            entry.undo.action = Action::REMOVE_GEOMETRY;
            entry.undo.geometries = entry.redo.geometries = {geometry};
            std::lock_guard<std::mutex> lock(viewer_mutex_);
            gui_->scene_edited(entry.redo, name, m_);
            return entry;
        }
        case Action::EDIT_GEOMETRY:
        {
            entry.label = "change a geometry of " + name;
            {
                std::lock_guard<std::mutex> lock(physics_mutex_);
                const int body = mj_name2id(m_, mjOBJ_BODY, name.c_str());
                if (body < 0 || edit.geometries.size() != 1 || edit.geometries[0] < 0 || edit.geometries[0] >= m_->body_geomnum[body])
                    throw std::runtime_error("There is no such geometry in \"" + name + "\".");
                MujocoGui::read_geometry(m_, m_->body_geomadr[body] + edit.geometries[0], entry.undo);
            }
            _edit_scene([&](SceneBuilder& scene) {
                if (edit.new_shape)
                    scene.set_geometry_shape(name, edit.geometries[0], _site_shape(edit.shape), Vector3d(edit.size[0], edit.size[1], edit.size[2]));
                if (edit.has_pose)
                    scene.set_geometry_pose(name, edit.geometries[0], pose_from_mujoco(edit.pos, edit.quat));
            });
            break;
        }
        case Action::REMOVE_GEOMETRY:
        {
            entry.label = "delete a geometry of " + name;
            {
                std::lock_guard<std::mutex> lock(physics_mutex_);
                entry.state = _named_state(m_, d_);
            }
            _edit_scene([&](SceneBuilder& scene) { scene.remove_geometry(name, edit.geometries.at(0)); }, &previous);
            break;
        }
        case Action::ADD_CONNECTION:
        {
            // Its sites are named after it and their bodies: loop_on_coupler
            auto site_on = [&](const std::string& body) { return name + "_on_" + body; };
            auto is_used = [&]() {
                return mj_name2id(m_, mjOBJ_EQUALITY, name.c_str()) >= 0 || mj_name2id(m_, mjOBJ_SITE, site_on(edit.parent).c_str()) >= 0
                       || mj_name2id(m_, mjOBJ_SITE, site_on(edit.other_body).c_str()) >= 0;
            };
            for (int k = 2; is_used(); k++)
                name = edit.name + "_" + std::to_string(k);
            entry.label = "connect " + edit.parent + " and " + edit.other_body;
            if (!edit.has_pose)
                entry.redo.size[0] = std::max(0.01, -0.6 * _closest_point(edit.parent, edit.other_body, entry.redo.pos, entry.redo.origin));  // it is seen
            entry.redo.has_pose = true;
            {
                std::lock_guard<std::mutex> lock(physics_mutex_);
                entry.state = _named_state(m_, d_);
            }
            const std::string site = site_on(edit.parent), other_site = site_on(edit.other_body), connection = name;
            _edit_scene([&](SceneBuilder& scene) {
                const Vector4d color(1, 0.3, 0.1, 0.8);
                const mjtNum no_turn[4] = {1, 0, 0, 0};
                scene.add_site(site, pose_from_mujoco(entry.redo.pos, no_turn), entry.redo.size[0], color, edit.parent);
                scene.add_site(other_site, pose_from_mujoco(entry.redo.origin, no_turn), entry.redo.size[0], color, edit.other_body == "world" ? "" : edit.other_body);
                scene.add_connection(connection, site, other_site);
            }, &previous);
            {
                std::lock_guard<std::mutex> lock(viewer_mutex_);
                gui_->scene_edited(edit, other_site, m_);
            }
            name = site;
            break;
        }
        case Action::SET_HOME:
        {
            entry.label = "set the home positions";
            auto before = std::make_shared<MujocoGui::SceneEdit::Home>();
            _edit_scene([&](SceneBuilder& scene) {
                *before = {scene.impl_->home_qpos_, scene.impl_->home_ctrl_};
                if (edit.home)
                {
                    scene.impl_->home_qpos_ = edit.home->positions;
                    scene.impl_->home_ctrl_ = edit.home->commands;
                }
                else
                    scene.set_home_positions(edit.joints, Eigen::Map<const VectorXd>(edit.positions.data(), static_cast<Eigen::Index>(edit.positions.size())));
            });
            entry.undo.home = std::move(before);
            return entry;
        }
        case Action::SET_PARENT:
        {
            if (edit.type == mjOBJ_BODY)
            {
                // What it loses in another body (its free joint, if it has one) comes back with the scene before it
                const DQ pose = edit.has_pose ? pose_from_mujoco(edit.pos, edit.quat) : _pose_of_body_on(name, edit.parent);
                const bool to_world = edit.parent == "world";
                entry.label = to_world ? "move " + name + " to the world" : "move " + name + " to " + edit.parent;
                const VectorXd p = translation(pose).vec3(), q = rotation(pose).vec4();
                mju_copy3(entry.redo.pos, p.data());
                mju_copy4(entry.redo.quat, q.data());
                entry.redo.has_pose = true;
                {
                    std::lock_guard<std::mutex> lock(physics_mutex_);
                    entry.state = _named_state(m_, d_);
                }
                _edit_scene([&](SceneBuilder& scene) { scene.attach_body(name, pose, to_world ? "" : edit.parent); }, &previous);
                break;
            }
            // It stays where it is now in the world, unless the edit has its pose
            const DQ pose = edit.has_pose ? pose_from_mujoco(edit.pos, edit.quat) : _pose_in(edit.type, name, edit.parent);
            entry.label = "change the body of " + name;
            {
                // To the body and the pose that it has now
                std::lock_guard<std::mutex> lock(physics_mutex_);
                const int id = mj_name2id(m_, edit.type, name.c_str());
                const ElementValues values = _read_values(edit.type, id);
                const int body = (edit.type == mjOBJ_SITE     ? m_->site_bodyid
                                  : edit.type == mjOBJ_CAMERA ? m_->cam_bodyid : m_->light_bodyid)[id];
                const char* parent = mj_id2name(m_, mjOBJ_BODY, body);
                entry.undo.has_pose = entry.redo.has_pose = true;
                entry.undo.parent = parent ? parent : "";
                mju_copy3(entry.undo.pos, values.pos);
                mju_copy4(entry.undo.quat, values.quat);
                const VectorXd p = translation(pose).vec3(), q = rotation(pose).vec4();
                mju_copy3(entry.redo.pos, p.data());
                mju_copy4(entry.redo.quat, q.data());
            }
            const bool no_parent = entry.undo.parent.empty();  // a body without a name cannot be asked for
            _edit_scene([&](SceneBuilder& scene) {
                if (edit.type == mjOBJ_CAMERA)
                    scene.attach_camera(name, pose, edit.parent);
                else if (edit.type == mjOBJ_LIGHT)
                    scene.attach_light(name, translation(pose), _light_direction(pose), edit.parent);
                else
                    scene.attach_site(name, pose, edit.parent);
            }, no_parent ? &previous : nullptr);
            break;
        }
        case Action::RENAME:
        {
            entry.label = "rename " + name;
            std::swap(entry.undo.name, entry.undo.new_name);
            if (edit.type == mjOBJ_BODY || edit.type == mjOBJ_JOINT || edit.type == mjOBJ_ACTUATOR)
            {
                _edit_scene([&](SceneBuilder& scene) { scene.rename(name, edit.new_name, element_of(edit.type)); });
                name = edit.new_name;
                break;
            }
            if (edit.type == mjOBJ_CAMERA)
            {
                _edit_scene([&](SceneBuilder& scene) {
                    scene.rename(name, edit.new_name, ELEMENT::CAMERA);
                });
                name = edit.new_name;
                break;
            }
            if (edit.type == mjOBJ_LIGHT)
            {
                if (name.empty())
                    entry.label = "name " + edit.new_name;
                _edit_scene([&](SceneBuilder& scene) {
                    scene.impl_->rename_light(name, edit.new_name, edit.id);
                });
                name = edit.new_name;
                break;
            }
            // The pose that it has in the model, also if the program moved it
            DQ pose(1);
            {
                std::lock_guard<std::mutex> lock(physics_mutex_);
                const int id = mj_name2id(m_, mjOBJ_SITE, name.c_str());
                if (id < 0)
                    throw std::runtime_error("There is no site \"" + name + "\" in the scene.");
                pose = pose_from_mujoco(m_->site_pos + 3 * id, m_->site_quat + 4 * id);
            }
            _edit_scene([&](SceneBuilder& scene) {
                scene.attach_site(name, pose, edit.parent);
                scene.rename(name, edit.new_name, ELEMENT::SITE);
            });
            name = edit.new_name;
            break;
        }
        }
        if (renamed_camera)
            _set_camera_renderer(name, *renamed_camera);
        {
            std::lock_guard<std::mutex> lock(viewer_mutex_);
            gui_->scene_edited(edit.action == Action::ADD_MODEL || edit.action == Action::ADD_ASSET ? entry.redo : edit,
                               name, m_);
        }
        if (previous)
        {
            entry.scene.reset(previous);
            entry.scene_size = 2.2 * mj_sizeModel(m_);  // measured with robots with meshes
        }
        return entry;
    }

    /**
     * @brief _add_to_history adds a change that was made, which can then be undone. Those that were undone are forgotten.
     */
    void _add_to_history(HistoryEntry entry)
    {
        history_.resize(history_position_);
        entry.previous_revision = revision_;
        if (entry.in_file)
            revision_ = ++last_revision_;
        entry.revision = revision_;
        history_.push_back(std::move(entry));
        // The oldest ones are forgotten when there are too many, or their copies of the scene are too large
        double size = 0;
        std::size_t first = history_.size() > max_history_ ? history_.size() - max_history_ : 0;
        for (std::size_t i = history_.size(); i-- > first;)
        {
            size += history_[i].scene_size;
            if (size > max_history_size_ && i + 1 < history_.size())
                first = i + 1;
        }
        history_.erase(history_.begin(), history_.begin() + static_cast<std::ptrdiff_t>(first));
        history_position_ = history_.size();
    }

    // The program or another model changed the scene
    void _forget_history()
    {
        history_.clear();
        history_position_ = 0;
        revision_ = ++last_revision_;
    }

    /**
     * @brief _remember_values adds a new pose or shape to the history, or to its last change if both are of the same drag.
     */
    void _remember_values(const ValueChange& change)
    {
        HistoryEntry* last = history_position_ > 0 && history_position_ == history_.size() ? &history_.back() : nullptr;
        if (last && last->is_value && change.interaction >= 0 && last->value.interaction == change.interaction
            && last->value.type == change.type && last->value.name == change.name && saved_revision_ != revision_)
        {
            const bool new_shape = last->value.before.new_shape || change.after.new_shape;
            last->value.after = change.after;
            last->value.before.new_shape = last->value.after.new_shape = new_shape;
            last->revision = revision_ = ++last_revision_;
            return;
        }
        const auto same = [](const ElementValues& a, const ElementValues& b) {
            return std::equal(a.pos, a.pos + 3, b.pos) && std::equal(a.quat, a.quat + 4, b.quat);
        };
        if (same(change.before, change.after) && !change.after.new_shape)
            return;
        HistoryEntry entry;
        entry.is_value = true;
        entry.value = change;
        entry.label = (change.after.new_shape ? "change " : "move ")
                      + (change.name.empty() ? "body " + std::to_string(change.id) : change.name);
        _add_to_history(std::move(entry));
    }

    /**
     * @brief _step_history undoes or redoes a change made in the window. Main thread only.
     * @return false if there is none.
     */
    bool _step_history(const bool& undo)
    {
        _keep_changes();
        if (history_position_ == (undo ? 0 : history_.size()))
            return false;
        HistoryEntry& entry = history_[undo ? history_position_ - 1 : history_position_];
        if (entry.is_value)
            _set_values(entry.value, undo);
        else if (entry.layers)
            undo ? entry.layers->undo(*interface_, _layer_elements()) : entry.layers->redo(*interface_, _layer_elements());
        else if (undo && entry.scene)
            _restore_scene(entry);
        else if (undo && entry.object)
        {
            _edit_scene([&](SceneBuilder& scene) {
                scene.impl_->set_object_values(entry.undo.name, *entry.object);
            });
            std::lock_guard<std::mutex> lock(viewer_mutex_);
            gui_->scene_edited(entry.undo, entry.undo.name, m_);
        }
        else
        {
            HistoryEntry done = _run_scene_edit(undo ? entry.undo : entry.redo);
            if (!undo)
            {
                entry.scene = std::move(done.scene);
                entry.state = std::move(done.state);
                entry.body_layers = std::move(done.body_layers);
            }
        }
        history_position_ += undo ? -1 : 1;
        revision_ = undo ? entry.previous_revision : entry.revision;
        return true;
    }

    /**
     * @brief _set_values gives an object the pose and the shape that it had before or after a change.
     */
    void _set_values(const ValueChange& change, const bool& undo)
    {
        ElementValues values = undo ? change.before : change.after;
        const ElementValues& from = undo ? change.after : change.before;
        {
            std::lock_guard<std::mutex> viewer_lock(viewer_mutex_);
            std::lock_guard<std::mutex> lock(physics_mutex_);
            const int id = change.name.empty() ? change.id : _element_id(change.type, change.name);
            if (id < 0)
                throw std::runtime_error("There is no \"" + change.name + "\" in the scene.");
            values.id = id;
            if (change.type != mjOBJ_BODY)
                _set_element_values(values);
            else
            {
                gizmo_hold_ = GizmoHold();
                moved_link_ |= movable(m_, id) == Movable::LINK;
                if (has_own_pose(movable(m_, id)))
                    _move_initial_pose(id, from.pos, from.quat, values.pos, values.quat,
                                       !simulation_running_ && d_->time == 0);
                mju_copy3(m_->body_pos + 3 * id, values.pos);
                mju_copy4(m_->body_quat + 4 * id, values.quat);
                if (m_->body_jntnum[id] == 1 && m_->jnt_type[m_->body_jntadr[id]] == mjJNT_FREE)
                {
                    mjtNum* qpos0 = m_->qpos0 + m_->jnt_qposadr[m_->body_jntadr[id]];
                    mju_copy3(qpos0, values.pos);
                    mju_copy4(qpos0 + 3, values.quat);
                }
                moved_bodies_.push_back(id);
                if (simulation_running_)
                    _publish_state();
                else
                {
                    mj_forward(m_, d_);
                    _update_trails();
                }
            }
            if (change.type != HEADLIGHT)
                gui_->select_object(m_, change.type, id);
        }
        _keep_changes();
        _update_moved_links();
    }

    /**
     * @brief _restore_scene goes back to the scene before a change that deleted something. The rest keeps its state, and
     *        what comes back has the state that it had.
     */
    void _restore_scene(HistoryEntry& entry)
    {
        _check_not_replaying("undo");
        _end_state_recording("the scene was edited");
        mjModel* model = mj_compile(entry.scene.get(), vfs_.get());
        if (!model)
            throw std::runtime_error(std::string("Invalid scene: ") + mjs_getError(entry.scene.get()));
        const MessageScope scope(messages_);
        const PluginList::Change plugin_change(plugins_, *interface_);
        {
            // What comes back also has the layer that it had
            BodyLayers::Given back;
            for (const mjtObj& type : LAYER_TYPES)
                for (const auto& [name_of_element, layer] : entry.body_layers.of(type))
                    if (mj_name2id(m_, type, name_of_element.c_str()) < 0)
                        back.of(type).emplace(name_of_element, layer);
            const SceneChange change(*this, model);
            const SceneBuilder::Impl scene(entry.scene.get(), model);
            recompile(scene, change.rebuild_gpu_context, model, entry.state);
            mj_deleteSpec(std::exchange(spec_, entry.scene.release()));
            BodyLayers::Given given = body_layers_.given();
            for (const mjtObj& type : LAYER_TYPES)
            {
                for (const auto& [name_of_element, layer] : back.of(type))
                    layers_.add(layer);
                given.of(type).merge(back.of(type));
            }
            body_layers_.assign(given);
            _update_sensor_layer();
        }
        // As if it was added
        MujocoGui::SceneEdit edit = entry.redo;
        if (edit.action == MujocoGui::SceneEdit::Action::REMOVE)
            edit.action = MujocoGui::SceneEdit::Action::ADD;
        else if (edit.action == MujocoGui::SceneEdit::Action::ADD_MODEL || edit.action == MujocoGui::SceneEdit::Action::ADD_ASSET)
            edit.action = MujocoGui::SceneEdit::Action::REMOVE;
        std::lock_guard<std::mutex> lock(viewer_mutex_);
        gui_->scene_edited(edit, edit.name, m_);
    }

    // The box around something
    struct Box
    {
        double low[3], high[3];
    };

    /**
     * @brief _boxes_of returns the boxes around the geometries of a model. The planes and the terrains, which can be under the
     *        others, do not count, nor, without with_world, those of the world.
     */
    static std::vector<Box> _boxes_of(const mjModel* m, const mjData* d, const bool& with_world)
    {
        // The environments, whose light is an image: what is added goes inside them, away from what has contacts (e.g., a rack)
        std::set<int> environments;
        for (int i = 0; i < m->nlight; i++)
            if (m->light_type[i] == mjLIGHT_IMAGE)
                environments.insert(m->light_bodyid[i]);
        std::vector<Box> boxes;
        for (int g = 0; g < m->ngeom; g++)
        {
            if (m->geom_type[g] == mjGEOM_PLANE || m->geom_type[g] == mjGEOM_HFIELD
                || (!with_world && m->geom_bodyid[g] == 0)
                || (environments.count(m->geom_bodyid[g]) && !m->geom_contype[g] && !m->geom_conaffinity[g]))
                continue;
            // The box of the geometry (geom_aabb: its center and its half sizes in its frame), in the world
            const mjtNum *box = m->geom_aabb + 6 * g, *x = d->geom_xpos + 3 * g, *r = d->geom_xmat + 9 * g;
            Box around;
            for (int k = 0; k < 3; k++)
            {
                const double center = x[k] + mju_dot3(r + 3 * k, box);
                const double half = std::abs(r[3 * k]) * box[3] + std::abs(r[3 * k + 1]) * box[4]
                                    + std::abs(r[3 * k + 2]) * box[5];
                around.low[k] = center - half;
                around.high[k] = center + half;
            }
            boxes.push_back(around);
        }
        return boxes;
    }

    /**
     * @brief _box_of returns the box around the bodies of a model that is in a file, at its "home" keyframe.
     */
    static Box _box_of(const std::string& file)
    {
        char error[1000] = "";
        const SpecPtr spec(parse_xml(file.c_str(), nullptr, error, sizeof(error)));
        const std::unique_ptr<mjModel, void (*)(mjModel*)> model(spec ? mj_compile(spec.get(), nullptr) : nullptr, mj_deleteModel);
        if (!model)
            throw std::runtime_error("Failed to load the file \"" + file + "\": " + (spec ? mjs_getError(spec.get()) : error));
        return _box_of(model.get());
    }

    static Box _box_of(const mjModel* model)
    {
        const std::unique_ptr<mjData, void (*)(mjData*)> data(mj_makeData(model), mj_deleteData);
        if (const int home = mj_name2id(model, mjOBJ_KEY, "home"); home >= 0)
            mj_resetDataKeyframe(model, data.get(), home);
        mj_kinematics(model, data.get());
        const std::vector<Box> added = _boxes_of(model, data.get(), false);
        Box all = {{0, 0, 0}, {0, 0, 0}};
        for (std::size_t i = 0; i < added.size(); i++)
            for (int k = 0; k < 3; k++)
            {
                all.low[k] = i == 0 ? added[i].low[k] : std::min(all.low[k], added[i].low[k]);
                all.high[k] = i == 0 ? added[i].high[k] : std::max(all.high[k], added[i].high[k]);
            }
        return all;
    }

    /**
     * @brief _replaced_surroundings returns the names of what a new floor or a new environment replaces: the planes of the world,
     *        at its height and looking up, or their bodies.
     * @param by_environment Also the other environment, which may have no floor
     */
    std::set<std::string> _replaced_surroundings(const bool& by_environment)
    {
        std::set<std::string> names;
        std::lock_guard<std::mutex> lock(physics_mutex_);
        for (int g = 0; g < m_->ngeom; g++)
        {
            const int body = m_->geom_bodyid[g];
            if (m_->geom_type[g] != mjGEOM_PLANE || m_->body_weldid[body] != 0 || m_->body_parentid[body] != 0
                || std::abs(d_->geom_xpos[3 * g + 2]) > 1e-3 || d_->geom_xmat[9 * g + 8] < 0.9999)
                continue;
            const bool only_floor = body == 0 || (!by_environment && m_->body_geomnum[body] > 1);  // of an environment
            if (const char* old = only_floor ? mj_id2name(m_, mjOBJ_GEOM, g) : mj_id2name(m_, mjOBJ_BODY, body))
                names.insert(old);
        }
        for (int i = 0; i < m_->nlight && by_environment; i++)
            if (const int body = m_->light_bodyid[i]; m_->light_type[i] == mjLIGHT_IMAGE && m_->body_parentid[body] == 0)
                if (const char* old = body > 0 ? mj_id2name(m_, mjOBJ_BODY, body) : nullptr)
                    names.insert(old);
        return names;
    }

    /**
     * @brief _remove_surroundings removes what _replaced_surroundings() found, and, for an environment, the lights of the world.
     */
    static void _remove_surroundings(SceneBuilder& scene, const std::set<std::string>& names, const bool& by_environment)
    {
        for (const std::string& name : names)
            scene.remove(name);
        while (mjsElement* light = by_environment ? mjs_firstChild(scene.impl_->world(), mjOBJ_LIGHT, 0) : nullptr)
            mjs_delete(scene.impl_->spec_, light);
    }

    /**
     * @brief _show_environment puts the camera inside an environment that was added, and tells how to see its light.
     * @param body_name That of its body
     * @param label Its name in the message
     */
    void _show_environment(const std::string& body_name, const std::string& label)
    {
        double size = 3;  // the shortest half side of its floor
        {
            std::lock_guard<std::mutex> lock(physics_mutex_);
            const int body = mj_name2id(m_, mjOBJ_BODY, body_name.c_str());
            for (int g = 0; g < m_->ngeom; g++)
                if (m_->geom_bodyid[g] == body && m_->geom_type[g] == mjGEOM_PLANE)
                    size = std::min(m_->geom_size[3 * g], m_->geom_size[3 * g + 1]);
        }
        bool is_realistic = false;
        {
            std::lock_guard<std::mutex> lock(viewer_mutex_);
            cam_.type = mjCAMERA_FREE;
            _set_camera_view({DQ(0, 0, 0, 1), 0.87 * size, 133, -10});
            is_realistic = view_mode_ == VIEW_MODE::REALISTIC;
        }
        if (!is_realistic && is_renderer_available(RENDERER::FILAMENT))
            gui_->show_message("Added " + label, "Its light is that of the view mode Realistic", false);
    }

    /**
     * @brief _find_free_place finds where to add something on the ground, so that it does not touch what is in the scene.
     * @param all The box around it, in its frame.
     * @param pos The wanted place of its frame. It is replaced by the nearest free one along the x axis, at the height of the
     *        ground.
     * @return How far it reaches from the wanted place (m).
     */
    double _find_free_place(const Box& all, mjtNum pos[3])
    {
        std::vector<Box> scene;  // compared as seen from above
        {
            std::lock_guard<std::mutex> lock(physics_mutex_);
            scene = _boxes_of(m_, d_, true);
        }
        // Round values, which are easier to write in a program
        const double x = std::round(10 * pos[0]) / 10, y = std::round(10 * pos[1]) / 10;
        auto is_free = [&](const double& px) {
            const double margin = 0.05;
            for (const Box& r : scene)
                if (px + all.low[0] < r.high[0] + margin && px + all.high[0] > r.low[0] - margin
                    && y + all.low[1] < r.high[1] + margin && y + all.high[1] > r.low[1] - margin)
                    return false;
            return true;
        };
        pos[0] = x;
        pos[1] = y;
        pos[2] = 0;
        auto reach = [&]() {
            double square = 0;
            for (int k = 0; k < 3; k++)
            {
                const double offset = k == 0 ? pos[0] - x : 0;
                square += std::pow(std::max(std::abs(offset + all.low[k]), std::abs(offset + all.high[k])), 2);
            }
            return std::sqrt(square);
        };
        for (int k = 0; k < 1000; k++)  // up to 100 m
            for (const double& place : {std::round(10 * x + k) / 10, std::round(10 * x - k) / 10})
                if (is_free(place))
                {
                    pos[0] = place;
                    return reach();
                }
        return reach();
    }

    /**
     * @brief _pose_of_copy where to put a copy of a body of the world, or of a site, a camera or a light (in the frame of
     *        its body): beside it, except the cameras, which have no size.
     */
    DQ _pose_of_copy(const mjtObj& type, const std::string& name)
    {
        std::lock_guard<std::mutex> lock(physics_mutex_);
        const int id = mj_name2id(m_, type, name.c_str());
        if (id < 0)
            throw std::runtime_error("There is no \"" + name + "\" in the scene.");
        mjtNum pos[3];
        if (type == mjOBJ_CAMERA)
            return pose_from_mujoco(m_->cam_pos + 3 * id, m_->cam_quat + 4 * id);
        if (type == mjOBJ_LIGHT)
        {
            // Two lights in the same place would look like a brighter one
            ElementValues values = _read_values(type, id);
            values.pos[0] += 0.5;
            return pose_from_mujoco(values.pos, values.quat);
        }
        if (type == mjOBJ_SITE)
        {
            mju_copy3(pos, m_->site_pos + 3 * id);
            const mjtNum* size = m_->site_size + 3 * id;
            pos[0] += 2.2 * (m_->site_type[id] == mjGEOM_SPHERE || m_->site_type[id] == mjGEOM_CAPSULE
                             || m_->site_type[id] == mjGEOM_CYLINDER ? size[0] : std::max({size[0], size[1], size[2]}));
            return pose_from_mujoco(pos, m_->site_quat + 4 * id);
        }
        // As far as what is on the body needs along x
        double low = d_->xpos[3 * id], high = low;
        for (int g = 0; g < m_->ngeom; g++)
            if (m_->body_rootid[m_->geom_bodyid[g]] == id && m_->geom_rbound[g] > 0)
            {
                low = std::min(low, d_->geom_xpos[3 * g] - m_->geom_rbound[g]);
                high = std::max(high, d_->geom_xpos[3 * g] + m_->geom_rbound[g]);
            }
        mju_copy3(pos, d_->xpos + 3 * id);
        pos[0] += std::max(0.05, 1.1 * (high - low));
        return pose_from_mujoco(pos, d_->xquat + 4 * id);
    }

    static DQ _vector_of(const mjtNum values[3]) { return DQ(0, values[0], values[1], values[2]); }

    /**
     * @brief _pose_of_body_on returns the pose that a body needs in the frame of another one to stay where it is, with its joints where they
     *        are: that of the position 0 of its joints.
     */
    DQ _pose_of_body_on(const std::string& name, const std::string& parent_name)
    {
        std::lock_guard<std::mutex> lock(physics_mutex_);
        const int id = mj_name2id(m_, mjOBJ_BODY, name.c_str());
        const int parent = mj_name2id(m_, mjOBJ_BODY, parent_name.c_str());
        if (id < 0 || parent < 0)
            throw std::runtime_error("There is no body \"" + (id < 0 ? name : parent_name) + "\" in the scene.");
        mjtNum pos[3], quat[4], inverse_pos[3], inverse_quat[4], local_pos[3], local_quat[4];
        const Movable type = movable(m_, id);
        if (has_own_pose(type))
        {
            mju_copy3(pos, d_->xpos + 3 * id);
            mju_copy4(quat, d_->xquat + 4 * id);
        }
        else
        {
            const int old_parent = m_->body_parentid[id];
            mju_mulPose(pos, quat, d_->xpos + 3 * old_parent, d_->xquat + 4 * old_parent, m_->body_pos + 3 * id, m_->body_quat + 4 * id);
        }
        mju_negPose(inverse_pos, inverse_quat, d_->xpos + 3 * parent, d_->xquat + 4 * parent);
        mju_mulPose(local_pos, local_quat, inverse_pos, inverse_quat, pos, quat);
        mju_normalize4(local_quat);
        return pose_from_mujoco(local_pos, local_quat);
    }

    /**
     * @brief _closest_point finds the point of the world where two bodies are now the closest, e.g., to join them there, in the frame of
     *        each one. Main thread only.
     * @return The distance between them: negative if they overlap.
     */
    double _closest_point(const std::string& name, const std::string& other_name, mjtNum point[3], mjtNum other_point[3])
    {
        std::lock_guard<std::mutex> lock(physics_mutex_);
        const int body = mj_name2id(m_, mjOBJ_BODY, name.c_str()), other = mj_name2id(m_, mjOBJ_BODY, other_name.c_str());
        if (body < 0 || other < 0)
            throw std::runtime_error("There is no body \"" + (body < 0 ? name : other_name) + "\" in the scene.");
        mjtNum middle[3], nearest = 1e6;
        mju_add3(middle, d_->xpos + 3 * body, d_->xpos + 3 * (other > 0 ? other : body));  // without geometries: between their origins
        mju_scl3(middle, middle, 0.5);
        auto has_distance = [this](const int& g) { return m_->geom_type[g] != mjGEOM_PLANE && m_->geom_type[g] != mjGEOM_HFIELD; };
        for (int a = m_->body_geomadr[body]; a < m_->body_geomadr[body] + m_->body_geomnum[body]; a++)
            for (int b = m_->body_geomadr[other]; b < m_->body_geomadr[other] + m_->body_geomnum[other]; b++)
            {
                mjtNum ends[6];
                const mjtNum distance = has_distance(a) && has_distance(b) ? mj_geomDistance(m_, d_, a, b, nearest, ends) : nearest;
                if (distance >= nearest)
                    continue;
                nearest = distance;
                for (int k = 0; k < 3; k++)
                    middle[k] = 0.5 * (ends[k] + ends[3 + k]);
            }
        for (const auto& [b, result] : {std::make_pair(body, point), std::make_pair(other, other_point)})
        {
            mjtNum from[3];
            mju_sub3(from, middle, d_->xpos + 3 * b);
            mju_mulMatTVec3(result, d_->xmat + 9 * b, from);
        }
        return nearest < 1e6 ? nearest : 0;
    }

    /**
     * @brief _copy_joint_positions gives the copy of a body (e.g., a robot) the joint positions and the targets that the
     *        original one has now, instead of the initial ones.
     * @param copy The name of the copy. What is on it has the same suffix.
     * @param old_actuators The names of the actuators before it was copied.
     */
    void _copy_joint_positions(const std::string& copy, const std::set<std::string>& old_actuators)
    {
        std::lock_guard<std::mutex> lock(physics_mutex_);
        const std::string suffix = copy.substr(copy.rfind('_'));
        auto original = [&](const mjtObj& type, const int& id) {
            const char* name = mj_id2name(m_, type, id);
            const std::string text = name ? name : "";
            if (text.size() <= suffix.size() || text.compare(text.size() - suffix.size(), suffix.size(), suffix) != 0)
                return -1;
            return mj_name2id(m_, type, text.substr(0, text.size() - suffix.size()).c_str());
        };
        const int body = mj_name2id(m_, mjOBJ_BODY, copy.c_str());
        for (int j = 0; j < m_->njnt; j++)
        {
            const int from = original(mjOBJ_JOINT, j);
            if (m_->body_rootid[m_->jnt_bodyid[j]] != body || from < 0 || m_->jnt_type[j] == mjJNT_FREE
                || m_->jnt_type[j] != m_->jnt_type[from])
                continue;
            mju_copy(d_->qpos + m_->jnt_qposadr[j], d_->qpos + m_->jnt_qposadr[from], m_->jnt_type[j] == mjJNT_BALL ? 4 : 1);
        }
        for (int a = 0; a < m_->nu; a++)
        {
            const int from = original(mjOBJ_ACTUATOR, a);
            if (from < 0 || old_actuators.count(mj_id2name(m_, mjOBJ_ACTUATOR, a)))
                continue;
            d_->ctrl[a] = d_->ctrl[from];
            if (m_->actuator_actnum[a] > 0 && m_->actuator_actnum[a] == m_->actuator_actnum[from])
                mju_copy(d_->act + m_->actuator_actadr[a], d_->act + m_->actuator_actadr[from], m_->actuator_actnum[a]);
        }
        mj_forward(m_, d_);
        if (simulation_running_)
            _publish_state();
    }

    // The direction of a light, which is along the -z axis of its pose
    static DQ _light_direction(const DQ& pose)
    {
        const DQ r = rotation(pose);
        return r*(-1.0*k_)*conj(r);
    }

    // The pose of a site, a camera or a light in the frame of a body, now
    DQ _pose_in(const mjtObj& type, const std::string& name, const std::string& body_name)
    {
        std::lock_guard<std::mutex> lock(physics_mutex_);
        const int id = mj_name2id(m_, type, name.c_str());
        const int body = mj_name2id(m_, mjOBJ_BODY, body_name.c_str());
        if (id < 0 || body < 0)
            throw std::runtime_error("There is no \"" + name + "\" or no body \"" + body_name + "\" in the scene.");
        mjtNum quat[4], inverse_pos[3], inverse_quat[4], local_pos[3], local_quat[4];
        const mjtNum* pos = (type == mjOBJ_SITE ? d_->site_xpos : type == mjOBJ_CAMERA ? d_->cam_xpos : d_->light_xpos) + 3 * id;
        if (type == mjOBJ_LIGHT)
            light_quat(d_->light_xdir + 3 * id, quat);
        else
            mju_mat2Quat(quat, (type == mjOBJ_SITE ? d_->site_xmat : d_->cam_xmat) + 9 * id);
        mju_negPose(inverse_pos, inverse_quat, d_->xpos + 3 * body, d_->xquat + 4 * body);
        mju_mulPose(local_pos, local_quat, inverse_pos, inverse_quat, pos, quat);
        mju_normalize4(local_quat);
        return pose_from_mujoco(local_pos, local_quat);
    }


    /**
     * @brief _gui_active whether the GUI is drawn (it exists and is enabled).
     */
    bool _gui_active() const
    {
        return gui_ && gui_enabled_;
    }

    /**
     * @brief _create_gui creates the GUI, if it does not exist yet and there is a window. Main
     *        thread only (it asks GLFW for the content scale of the window).
     */
    void _create_gui()
    {
        if (gui_ || !window_)
            return;
        // Scale for high-DPI displays. Where the framebuffer is already larger than the window
        // (macOS, Wayland), ImGui scales by that ratio itself.
        float scale_x = 1, scale_y = 1;
        glfwGetWindowContentScale(window_, &scale_x, &scale_y);
        const float framebuffer_scale = screen_width_ > 0
                                        ? static_cast<float>(framebuffer_width_) / screen_width_ : 1.0f;
        auto gui = std::make_unique<MujocoGui>(scale_x / std::max(1.0f, framebuffer_scale), messages_, file_history_,
                                               library_robots_);
        gui->set_editor(editor_enabled_);
        std::lock_guard<std::mutex> lock(viewer_mutex_);
        gui_ = std::move(gui);
        signals_.set_enabled(gui_enabled_);
    }

    /**
     * @brief _create_thumbnail_renderer creates what renders the images of the Library panel, the first time that the panel is
     *        shown. Main thread only (GLFW creates its hidden window).
     */
    void _create_thumbnail_renderer()
    {
        if (thumbnails_ || thumbnails_failed_ || !gui_->wants_thumbnails())
            return;
        thumbnails_failed_ = true;  // tried once, if it throws
        auto thumbnails = std::make_unique<ThumbnailRenderer>();
        thumbnails_failed_ = false;
        std::lock_guard<std::mutex> lock(viewer_mutex_);
        thumbnails_ = std::move(thumbnails);
    }

    /**
     * @brief _run_gui_requests runs the actions asked in the GUI (play, pause, step, reset), as if
     *        the user called the corresponding methods. Main thread only.
     */
    void _run_gui_requests()
    {
        const MujocoGui::Requests requests = gui_->take_requests();
        try
        {
            // A program that steps the simulation is its clock: the GUI does not run nor step it
            // (a request sent before the program's first step is ignored here)
            if (requests.toggle_simulation)
            {
                // At the end of a recording, it plays it again
                const bool ended = _replay_ended();
                if (ended && !stepped_by_program_)
                    _set_replay_step(replay_speed_ > 0 ? 0 : replay_steps_.load());
                if (simulation_running_ && !ended)
                    _stop_simulation();
                else if (!stepped_by_program_)
                    _start_simulation();
            }
            if (requests.step && !simulation_running_ && !stepped_by_program_)
                step_simulation();
            if (requests.reset)
            {
                // The ids of the keyframes can change
                const char* key = requests.reset_keyframe < 0 ? nullptr : mj_id2name(m_, mjOBJ_KEY, requests.reset_keyframe);
                const std::string keyframe = key ? key : "";
                _restore_cut_objects();
                reset(keyframe.empty() ? requests.reset_keyframe : mj_name2id(m_, mjOBJ_KEY, keyframe.c_str()));
            }
            if (requests.replay_time && replaying_)
                interface_->set_replay_time(*requests.replay_time);
            for (const MujocoGui::Call& call : gui_->take_calls())
            {
                try
                {
                    call.run(*interface_);
                }
                catch (const std::exception& e)
                {
                    std::cerr << "mujoco_stage: " << e.what() << std::endl;
                    gui_->show_message(call.error, e.what(), true);
                }
            }
            if (requests.floor)
            {
                interface_->set_floor_mode(*requests.floor);
                if (editor_enabled_)
                    file_history_.set_floor(*requests.floor);
            }
            for (const std::string& tip : gui_->take_seen_tips())
                file_history_.add_tip(tip);
            _run_gui_capture(gui_->take_capture_request());
            _run_scene_edits();
            _run_file_request(gui_->take_file_request());
            _create_thumbnail_renderer();
            // The cameras of the windows that were opened or closed. If the program turned the shadows off
            // (e.g., without a GPU), they are rendered in the fast way too.
            std::map<std::string, CameraRenderer::Window> windows;
            if (gui_enabled_ && gui_->take_camera_windows(windows) && (cameras_ || !windows.empty()))
                _camera_renderer().show_in_windows(windows, effects_[mjRND_SHADOW] ? CAMERA_QUALITY::FULL
                                                                             : CAMERA_QUALITY::FAST);
        }
        catch (const std::exception& e)
        {
            report_warning(std::string("The action of the GUI failed: ") + e.what());
        }
    }

    //----------------------------------------------------------------------------------------------
    // Physics thread
    //----------------------------------------------------------------------------------------------

    /**
     * @brief _anchor_real_time makes the physics thread keep real time from the current simulation
     *        time on. The caller must hold physics_mutex_.
     */
    void _anchor_real_time()
    {
        anchor_simulation_time_ = d_->time;
        anchor_replay_step_ = replay_step_;
        anchor_wall_time_ = steady_clock::now();
    }

    /**
     * @brief _publish_state copies the state read by the getters into the snapshot. The caller
     *        must hold physics_mutex_.
     */
    void _publish_state()
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        snapshot_->time = d_->time;
        mju_copy(snapshot_->qpos, d_->qpos, m_->nq);
        mju_copy(snapshot_->qvel, d_->qvel, m_->nv);
        mju_copy(snapshot_->ctrl, d_->ctrl, m_->nu);
        mju_copy(snapshot_->qfrc_actuator, d_->qfrc_actuator, m_->nv);
        mju_copy(snapshot_->xpos, d_->xpos, 3 * m_->nbody);
        mju_copy(snapshot_->xquat, d_->xquat, 4 * m_->nbody);
        mju_copy(snapshot_->subtree_com, d_->subtree_com, 3 * m_->nbody);
        mju_copy(snapshot_->site_xpos, d_->site_xpos, 3 * m_->nsite);
        mju_copy(snapshot_->site_xmat, d_->site_xmat, 9 * m_->nsite);
        mju_copy(snapshot_->sensordata, d_->sensordata, m_->nsensordata);
        std::copy(d_->eq_active, d_->eq_active + m_->neq, snapshot_->eq_active);
        find_contacts(m_, d_, snapshot_contacts_);
    }

    /**
     * @brief _apply_commands writes the pending actuator commands to d_->ctrl. The caller must
     *        hold physics_mutex_.
     */
    void _apply_commands()
    {
        std::lock_guard<std::mutex> lock(command_mutex_);
        for (int i = 0; i < m_->nu; i++)
        {
            if (command_pending_[i])
            {
                d_->ctrl[i] = command_ctrl_[i];
                command_pending_[i] = 0;
            }
        }
    }

    /**
     * @brief _free_dynamics_data releases dynamics_data_. The caller must hold physics_mutex_ or
     *        stop the physics thread.
     */
    void _free_dynamics_data()
    {
        if (dynamics_data_)
            mj_deleteData(dynamics_data_);
        dynamics_data_ = nullptr;
    }

    /**
     * @brief _get_joint_gravity_forces returns g(q) of the joints for the current positions: the
     *        bias forces of MuJoCo (mj_rne) with zero velocities. d_ is not changed.
     */
    VectorXd _get_joint_gravity_forces(const std::vector<std::string>& jointnames)
    {
        const std::vector<int> dofs = _single_dofs(jointnames);
        std::lock_guard<std::mutex> lock(physics_mutex_);
        _prepare_dynamics();
        mju_zero(dynamics_data_->qvel, m_->nv);
        return _bias_forces(dofs);
    }

    /**
     * @brief _get_joint_bias_forces returns the bias forces of MuJoCo (mj_rne) of the joints for the current
     *        positions and velocities. d_ is not changed.
     */
    VectorXd _get_joint_bias_forces(const std::vector<std::string>& jointnames)
    {
        const std::vector<int> dofs = _single_dofs(jointnames);
        std::lock_guard<std::mutex> lock(physics_mutex_);
        _prepare_dynamics();
        mju_copy(dynamics_data_->qvel, d_->qvel, m_->nv);
        return _bias_forces(dofs);
    }

    /**
     * @brief _get_mass_matrix returns the rows and the columns of the joints in the inertia matrix of MuJoCo, for the
     *        current positions. d_ is not changed.
     */
    MatrixXd _get_mass_matrix(const std::vector<std::string>& jointnames)
    {
        const std::vector<int> dofs = _single_dofs(jointnames);
        std::vector<mjtNum> full(static_cast<std::size_t>(m_->nv) * m_->nv);
        {
            std::lock_guard<std::mutex> lock(physics_mutex_);
            _prepare_dynamics();
            mj_tendon(m_, dynamics_data_);  // tendons can have armature
            mj_makeM(m_, dynamics_data_);
            mj_fullM(m_, dynamics_data_, full.data());
        }
        MatrixXd M(dofs.size(), dofs.size());
        for (std::size_t i = 0; i < dofs.size(); i++)
            for (std::size_t j = 0; j < dofs.size(); j++)
                M(i, j) = full[static_cast<std::size_t>(dofs[i]) * m_->nv + dofs[j]];
        return M;
    }

    /**
     * @brief _single_dofs returns the degree of freedom of each joint, which must be a hinge or a slide joint.
     */
    std::vector<int> _single_dofs(const std::vector<std::string>& jointnames)
    {
        std::vector<int> dofs;
        dofs.reserve(jointnames.size());
        for (const auto& jointname : jointnames)
            dofs.push_back(m_->jnt_dofadr[_get_single_dof_joint_handle(jointname)]);
        return dofs;
    }

    /**
     * @brief _prepare_dynamics computes the poses of the bodies of dynamics_data_ for the current positions. The
     *        caller must hold physics_mutex_.
     */
    void _prepare_dynamics()
    {
        if (!dynamics_data_)
            dynamics_data_ = mj_makeData(m_);
        if (!dynamics_data_)
            throw std::runtime_error("Failed to allocate the data to compute the dynamics of the joints");
        mju_copy(dynamics_data_->qpos, d_->qpos, m_->nq);
        mju_copy(dynamics_data_->mocap_pos, d_->mocap_pos, 3 * m_->nmocap);
        mju_copy(dynamics_data_->mocap_quat, d_->mocap_quat, 4 * m_->nmocap);
        mj_kinematics(m_, dynamics_data_);
        mj_comPos(m_, dynamics_data_);
    }

    /**
     * @brief _bias_forces returns the forces that give no acceleration to the joints, for the positions and the
     *        velocities of dynamics_data_, after _prepare_dynamics().
     */
    VectorXd _bias_forces(const std::vector<int>& dofs)
    {
        mj_comVel(m_, dynamics_data_);
        std::vector<mjtNum> all(m_->nv);
        mj_rne(m_, dynamics_data_, 0, all.data());
        VectorXd forces(dofs.size());
        for (std::size_t i = 0; i < dofs.size(); i++)
            forces(i) = all[dofs[i]];
        return forces;
    }

    /**
     * @brief _apply_motor_commands writes the force of each motor command to d_->ctrl, with the
     *        current state. The caller must hold physics_mutex_.
     */
    void _apply_motor_commands()
    {
        std::lock_guard<std::mutex> lock(command_mutex_);
        for (int i = 0; i < m_->nu; i++)
        {
            if (!motor_command_active_[i])
                continue;
            const int joint_id = m_->actuator_trnid[2 * i];
            const double q = d_->qpos[m_->jnt_qposadr[joint_id]];
            const double q_dot = d_->qvel[m_->jnt_dofadr[joint_id]];
            const MotorCommand& c = motor_commands_[i];
            d_->ctrl[i] = c.force + c.kp*(c.position - q) + c.kd*(c.velocity - q_dot);
        }
    }

    /**
     * @brief _harness_point returns where a harness is attached, in the world frame. The caller must
     *        hold physics_mutex_.
     */
    void _harness_point(const Harness& h, mjtNum p[3]) const
    {
        mju_mulMatVec3(p, d_->xmat + 9 * h.body, h.attachment);
        mju_addTo3(p, d_->xpos + 3 * h.body);
    }

    /**
     * @brief _apply_wrenches adds the wrenches of set_external_wrench() and of the harnesses to d_->xfrc_applied, whose values are
     *        restored after the step with _remove_wrenches(). The caller must hold physics_mutex_.
     */
    void _apply_wrenches()
    {
        std::lock_guard<std::mutex> lock(command_mutex_);
        mju_copy(xfrc_before_wrenches_.data(), d_->xfrc_applied, 6 * m_->nbody);
        const bool no_harness = std::none_of(harnesses_.begin(), harnesses_.end(),
                                             [](const auto& h) { return h.second.enabled; });
        if (no_harness && external_wrenches_.empty())
            return;

        // After a step, the poses and velocities of the bodies are those before it. With them, the
        // force would be late, which adds energy: the body would swing more and more
        mj_kinematics(m_, d_);
        mj_comPos(m_, d_);
        for (const auto& [name, w] : external_wrenches_)
        {
            // xfrc_applied is in the world, and acts at the center of mass of the body
            mjtNum force[3], torque[3], arm[3], torque_of_force[3];
            mju_mulMatVec3(force, d_->xmat + 9 * w.body, w.force);
            mju_mulMatVec3(torque, d_->xmat + 9 * w.body, w.torque);
            mju_sub3(arm, d_->xpos + 3 * w.body, d_->xipos + 3 * w.body);
            mju_cross(torque_of_force, arm, force);
            mju_addTo3(d_->xfrc_applied + 6 * w.body, force);
            mju_addTo3(d_->xfrc_applied + 6 * w.body + 3, torque);
            mju_addTo3(d_->xfrc_applied + 6 * w.body + 3, torque_of_force);
        }
        if (no_harness)
            return;
        mj_comVel(m_, d_);
        mj_subtreeVel(m_, d_);
        for (const auto& [name, h] : harnesses_)
        {
            if (!h.enabled)
                continue;
            mjtNum p[3];
            _harness_point(h, p);
            mjtNum direction[3];
            mju_sub3(direction, h.anchor, p);
            const double distance = mju_normalize3(direction);
            if (distance < mjMINVAL)
                continue;

            // The velocity of the attachment point: that of the body origin, plus w x (p - origin)
            mjtNum velocity[6], offset[3], rotation[3], p_dot[3];
            mj_objectVelocity(m_, d_, mjOBJ_BODY, h.body, velocity, 0);
            mju_sub3(offset, p, d_->xpos + 3 * h.body);
            mju_cross(rotation, velocity, offset);
            mju_add3(p_dot, velocity + 3, rotation);
            const double tension = h.stiffness*(distance - h.length) - h.damping*mju_dot3(p_dot, direction);

            // A rope only pulls, and only when it is taut
            double magnitude = tension;
            if (h.type == HARNESS_TYPE::ROPE)
                magnitude = distance > h.length ? std::max(0.0, tension) : 0.0;

            // The force pulls on the attachment point, and xfrc_applied acts at the center of mass
            mjtNum force[3], arm[3], torque[3];
            mju_scl3(force, direction, magnitude);
            mju_sub3(arm, p, d_->xipos + 3 * h.body);
            mju_cross(torque, arm, force);
            mjtNum* wrench = d_->xfrc_applied + 6 * h.body;
            mju_addTo3(wrench, force);
            mju_addTo3(wrench + 3, torque);

            // What stops a real robot from swinging and turning (the friction of the harness and the
            // air) opposes the momentum of the whole robot: the linear one, except along the harness
            // (damping does that), and the angular one. Not while a rope is slack.
            if (h.type == HARNESS_TYPE::ROPE && distance <= h.length)
                continue;
            const int root = m_->body_rootid[h.body];
            const mjtNum* v = d_->subtree_linvel + 3 * root;
            mjtNum drag[3];
            mju_addScl3(drag, v, direction, -mju_dot3(v, direction));
            mju_scl3(drag, drag, -h.swing_damping*m_->body_subtreemass[root]);
            mju_sub3(arm, d_->subtree_com + 3 * root, d_->xipos + 3 * h.body);
            mju_cross(torque, arm, drag);
            mju_addToScl3(torque, d_->subtree_angmom + 3 * root, -h.swing_damping);
            mju_addTo3(wrench, drag);
            mju_addTo3(wrench + 3, torque);
        }
    }

    /**
     * @brief _remove_wrenches removes the wrenches that _apply_wrenches() added. They are not
     *        subtracted, since MuJoCo clears xfrc_applied when it resets an unstable simulation during
     *        the step. The caller must hold physics_mutex_.
     */
    void _remove_wrenches()
    {
        mju_copy(d_->xfrc_applied, xfrc_before_wrenches_.data(), 6 * m_->nbody);
    }

    /**
     * @brief _is_body_weld checks if an equality constraint of the model is a weld between bodies. (Those
     *        between sites always hold one site at the other one.)
     */
    bool _is_body_weld(const int& id) const
    {
        return m_->eq_type[id] == mjEQ_WELD && m_->eq_objtype[id] == mjOBJ_BODY;
    }

    /**
     * @brief _weld_id returns the id of a weld. The caller must hold physics_mutex_ or state_mutex_.
     * @throws std::runtime_error if there is no weld with that name.
     */
    int _weld_id(const std::string& weldname) const
    {
        const int id = mj_name2id(m_, mjOBJ_EQUALITY, weldname.c_str());
        if (id < 0 || m_->eq_type[id] != mjEQ_WELD)
            throw std::runtime_error("There is no weld \"" + weldname + "\" in the model (see "
                                     "SceneBuilder::add_weld())");
        return id;
    }

    /**
     * @brief _set_weld_enabled enables a weld, with the current relative pose of its bodies, or disables it.
     *        The caller must hold physics_mutex_.
     */
    void _set_weld_enabled(const std::string& weldname, const bool& flag)
    {
        const int id = _weld_id(weldname);
        if (flag && !d_->eq_active[id] && _is_body_weld(id))
        {
            // After a step, the poses of the bodies are those before it
            mj_kinematics(m_, d_);
            mj_comPos(m_, d_);
            // The pose of the second body in the frame of the first one. The position is that of the anchor,
            // a point of the second body (its origin by default).
            const int body = m_->eq_obj1id[id], other_body = m_->eq_obj2id[id];
            mjtNum* anchor = m_->eq_data + mjNEQDATA * id;
            mjtNum* position = anchor + 3;
            mjtNum* rotation = anchor + 6;
            mjtNum p[3], conjugate[4];
            mju_mulMatVec3(p, d_->xmat + 9 * other_body, anchor);
            mju_addTo3(p, d_->xpos + 3 * other_body);
            mju_subFrom3(p, d_->xpos + 3 * body);
            mju_mulMatTVec3(position, d_->xmat + 9 * body, p);
            mju_negQuat(conjugate, d_->xquat + 4 * body);
            mju_mulQuat(rotation, conjugate, d_->xquat + 4 * other_body);
        }
        d_->eq_active[id] = flag ? 1 : 0;
    }

    /**
     * @brief _harness returns the harness of a body. The caller must hold command_mutex_.
     * @throws std::runtime_error if the body has no harness.
     */
    Harness& _harness(const std::string& bodyname)
    {
        auto it = harnesses_.find(bodyname);
        if (it == harnesses_.end())
            throw std::runtime_error("The body \"" + bodyname + "\" has no harness (see add_harness())");
        return it->second;
    }

    static Simulator::Harness _harness_values(const Harness& h)
    {
        return {DQ(0, h.anchor[0], h.anchor[1], h.anchor[2]), h.length, h.stiffness, h.damping, h.type,
                DQ(0, h.attachment[0], h.attachment[1], h.attachment[2]), h.swing_damping, h.enabled};
    }

    /**
     * @brief _set_harness_values checks and sets the values of a harness, except its body. The caller must hold
     *        command_mutex_.
     */
    static void _set_harness_values(Harness& h, const Simulator::Harness& values, const std::string& function_name)
    {
        if (!is_pure_quaternion(values.anchor) || !is_pure_quaternion(values.attachment))
            throw std::runtime_error(function_name + ". The anchor and the attachment point must be pure quaternions!");
        if (!(values.length >= 0 && values.stiffness >= 0 && values.damping >= 0 && values.swing_damping >= 0))
            throw std::invalid_argument(function_name + ". The length, stiffness, damping and swing damping must be "
                                        "non-negative.");
        const VectorXd anchor = values.anchor.vec3(), attachment = values.attachment.vec3();
        mju_copy3(h.anchor, anchor.data());
        mju_copy3(h.attachment, attachment.data());
        h.length = values.length;
        h.stiffness = values.stiffness;
        h.damping = values.damping;
        h.swing_damping = values.swing_damping;
        h.type = values.type;
        h.enabled = values.enabled;
    }

    /**
     * @brief _step steps the simulation and measures the computation time. The caller must hold
     *        physics_mutex_.
     */
    void _step()
    {
        // The body dragged with the mouse (GUI) is pulled towards the mouse by a spring force,
        // and kinematic bodies follow it. The force is cleared when the drag ends.
        if (pert_.active)
        {
            mju_zero(d_->xfrc_applied, 6 * m_->nbody);
            mjv_applyPerturbPose(m_, d_, &pert_, 0);
            mjv_applyPerturbForce(m_, d_, &pert_);
            perturb_force_applied_ = true;
        }
        else if (perturb_force_applied_)
        {
            mju_zero(d_->xfrc_applied, 6 * m_->nbody);
            perturb_force_applied_ = false;
        }
        // The body dragged with the gizmo stays where the gizmo is, and the joint dragged with its
        // slider where the slider is
        if (gizmo_hold_.active)
            _apply_gizmo_hold();
        if (joint_hold_.active)
            _apply_joint_hold();
        _apply_motor_commands();
        _apply_wrenches();
        _record_step();
        _compute_step();
        _remove_wrenches();
        _finish_step();
    }

    /**
     * @brief _compute_step runs mj_step(), measures it, and samples the signals. The caller must hold physics_mutex_.
     */
    void _compute_step()
    {
        std::array<mjTimerStat, mjNTIMER> timers;
        std::copy(d_->timer, d_->timer + mjNTIMER, timers.begin());
        const double time_before = d_->time;
        messages_.set_simulation_time(time_before);
        const MessageScope scope(messages_);  // the program can step in its thread
        const auto start = std::chrono::high_resolution_clock::now();
        mj_step(m_, d_);
        const auto end = std::chrono::high_resolution_clock::now();
        step_times_.add(std::chrono::duration<double, std::micro>(end - start).count(), timers.data(), d_->timer);
        _sample_signals(d_, time_before);
        computation_time_ = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();
        const double& N = computation_time_samples_;
        avg_computation_time_microseconds_ = (1.0/N)*computation_time_ + ((N-1.0)/N)*avg_computation_time_microseconds_;
    }

    void _check_source(const std::string& source_name, const TRAIL_SOURCE& source, const std::string& function_name)
    {
        if (source == TRAIL_SOURCE::REFERENCE_FRAME)
        {
            std::lock_guard<std::mutex> lock(reference_frames_mutex_);
            if (!reference_frames_.count(source_name))
                throw std::runtime_error(function_name + ". The reference frame \"" + source_name
                                         + "\" does not exist. Add it with add_reference_frame() first.");
            return;
        }
        const ModelLock::Use model(model_lock_);
        if (!model_loaded_)
            throw std::runtime_error(function_name + ". There is no model. Load it with load_model() first.");
        const bool is_body = source == TRAIL_SOURCE::BODY;
        std::lock_guard<std::mutex> lock(physics_mutex_);
        if (mj_name2id(m_, is_body ? mjOBJ_BODY : mjOBJ_SITE, source_name.c_str()) < 0)
            throw std::runtime_error(function_name + ". The " + (is_body ? "body" : "site") + " \"" + source_name
                                     + "\" does not exist in the model.");
    }

    /**
     * @brief _place_of finds where the source of a smoke or of a laser is. The caller must hold physics_mutex_.
     */
    bool _place_of(const Particles::Source& source, const mjData* d, Particles::Place& place)
    {
        const mjtNum* p = nullptr;
        const mjtNum* R = nullptr;
        std::unique_lock<std::mutex> lock(reference_frames_mutex_, std::defer_lock);
        place.body = -1;
        if (source.source == TRAIL_SOURCE::REFERENCE_FRAME)
        {
            lock.lock();
            const auto it = reference_frames_.find(source.source_name);
            if (it == reference_frames_.end())
                return false;
            p = it->second.pos;
            R = it->second.mat;
        }
        else
        {
            const bool is_body = source.source == TRAIL_SOURCE::BODY;
            const int id = mj_name2id(m_, is_body ? mjOBJ_BODY : mjOBJ_SITE, source.source_name.c_str());
            if (id < 0)
                return false;
            p = (is_body ? d->xpos : d->site_xpos) + 3 * id;
            R = (is_body ? d->xmat : d->site_xmat) + 9 * id;
            place.body = is_body ? id : m_->site_bodyid[id];
        }
        for (int k = 0; k < 3; k++)
        {
            place.position[k] = p[k];
            place.z[k] = R[3 * k + 2];
        }
        std::copy_n(R, 9, place.rotation.begin());
        return true;
    }

    /**
     * @brief _change_layer calls a function with the layer of an element, which it can change.
     * @throws std::runtime_error if the element does not exist.
     */
    template <typename Function>
    void _change_layer(const LAYER_ELEMENT& type, const std::string& name, const std::string& function_name, Function&& change)
    {
        const char* kind = "";
        switch (type)
        {
        case LAYER_ELEMENT::REFERENCE_FRAME:
        {
            kind = "reference frame";
            std::lock_guard<std::mutex> lock(reference_frames_mutex_);
            if (const auto it = reference_frames_.find(name); it != reference_frames_.end())
                return change(it->second.layer);
            break;
        }
        case LAYER_ELEMENT::TRAJECTORY:
        {
            std::lock_guard<std::mutex> lock(trajectories_mutex_);
            return change(_trajectory(name, function_name).layer);
        }
        case LAYER_ELEMENT::ARROW:       kind = "arrow"; break;
        case LAYER_ELEMENT::TEXT:        kind = "text"; break;
        case LAYER_ELEMENT::ZONE:        kind = "zone"; break;
        case LAYER_ELEMENT::GHOST:       kind = "ghost"; break;
        case LAYER_ELEMENT::POINT_CLOUD: kind = "point cloud"; break;
        case LAYER_ELEMENT::MEASUREMENT: kind = "measurement"; break;
        case LAYER_ELEMENT::SCREEN_TEXT: kind = "screen text"; break;
        case LAYER_ELEMENT::CALLOUT:     kind = "callout"; break;
        case LAYER_ELEMENT::BODY:
        {
            const int body = m_ ? mj_name2id(m_, mjOBJ_BODY, name.c_str()) : -1;
            if (body == 0)
                throw std::invalid_argument(function_name + ". The world is not in a layer, only what is on it.");
            if (body < 0)
                throw std::runtime_error(function_name + ". The body \"" + name + "\" does not exist.");
            const std::string before = body_layers_.of(m_, body);
            std::string layer = before;
            change(layer);
            if (layer != before)
                body_layers_.set(m_, body, layer);
            return;
        }
        case LAYER_ELEMENT::CAMERA:
        case LAYER_ELEMENT::LIGHT:
        case LAYER_ELEMENT::SENSOR:
        {
            const mjtObj object = object_type(type);
            const int id = m_ ? find_in_layers(m_, object, name) : -1;
            if (id < 0)
                throw std::runtime_error(function_name + ". The " + layer_type_name(object) + " \"" + name + "\" does not exist.");
            const std::string before = body_layers_.of_carried(m_, object, id);
            std::string layer = before;
            change(layer);
            if (layer != before)
                body_layers_.set_carried(m_, object, id, layer);
            return;
        }
        }
        std::string layer;
        if (!particles_.get_layer(type, name, layer))
            throw std::runtime_error(function_name + ". The " + kind + " \"" + name + "\" does not exist.");
        const std::string before = layer;
        change(layer);
        if (layer != before)
            particles_.set_layer(type, name, layer);
    }

    Particles::Laser _laser(const std::string& name, const std::string& function_name)
    {
        const auto lasers = particles_.lasers();
        const auto it = lasers.find(name);
        if (it == lasers.end())
            throw std::runtime_error(function_name + ". The laser \"" + name + "\" does not exist.");
        return it->second;
    }

    Particles::Arrow _arrow(const std::string& name, const std::string& function_name)
    {
        const auto arrows = particles_.arrows();
        const auto it = arrows.find(name);
        if (it == arrows.end())
            throw std::runtime_error(function_name + ". The arrow \"" + name + "\" does not exist.");
        return it->second;
    }

    // The size of a zone, without the numbers that its shape does not use
    static std::array<double, 3> _zone_size(const ZONE& shape, const Vector3d& size, const std::string& function_name)
    {
        const int used = shape == ZONE::SPHERE ? 1 : shape == ZONE::BOX ? 3 : 2;
        std::array<double, 3> result{};
        for (int k = 0; k < used; k++)
        {
            if (!(size(k) > 0 && size(k) <= 1000))
                throw std::invalid_argument(function_name + ". The size must be positive, up to 1000 m.");
            result[k] = size(k);
        }
        return result;
    }

    static constexpr Eigen::Index MAX_CLOUD_POINTS = 1000000;

    static std::array<float, 4> _color(const Vector4d& rgba, const std::string& function_name)
    {
        if (!rgba.allFinite() || rgba.minCoeff() < 0 || rgba.maxCoeff() > 1)
            throw std::invalid_argument(function_name + ". The color must be between 0 and 1.");
        return {static_cast<float>(rgba(0)), static_cast<float>(rgba(1)), static_cast<float>(rgba(2)), static_cast<float>(rgba(3))};
    }

    // The points of a cloud, without those that are not finite
    static PointDataPtr _points(const Eigen::Matrix3Xd& points, const Eigen::Matrix3Xd& colors, const std::string& function_name)
    {
        if (points.cols() > MAX_CLOUD_POINTS)
            throw std::invalid_argument(function_name + ". There are too many points: at most " + std::to_string(MAX_CLOUD_POINTS)
                                        + " are drawn.");
        if (colors.cols() != 0 && colors.cols() != points.cols())
            throw std::invalid_argument(function_name + ". There must be a color per point: there are "
                                        + std::to_string(points.cols()) + " points and " + std::to_string(colors.cols())
                                        + " colors.");
        if (colors.cols() != 0 && (!colors.allFinite() || colors.minCoeff() < 0 || colors.maxCoeff() > 1))
            throw std::invalid_argument(function_name + ". The colors must be between 0 and 1.");
        auto data = std::make_shared<PointData>();
        data->positions.reserve(static_cast<std::size_t>(points.size()));
        data->colors.reserve(static_cast<std::size_t>(colors.size()));
        for (Eigen::Index i = 0; i < points.cols(); i++)
        {
            const Eigen::Vector3f p = points.col(i).cast<float>();
            if (!p.allFinite())
                continue;
            for (int k = 0; k < 3; k++)
                data->positions.push_back(p(k));
            for (int k = 0; k < 3 && colors.cols() != 0; k++)
                data->colors.push_back(static_cast<std::uint8_t>(255*colors(k, i) + 0.5));
        }
        return data;
    }

    Particles::Flame _flame(const std::string& name, const std::string& function_name)
    {
        const auto flames = particles_.flames();
        const auto it = flames.find(name);
        if (it == flames.end())
            throw std::runtime_error(function_name + ". The flame \"" + name + "\" does not exist.");
        return it->second;
    }

    Particles::Cloud _cloud(const std::string& name, const std::string& function_name)
    {
        const auto clouds = particles_.clouds();
        const auto it = clouds.find(name);
        if (it == clouds.end())
            throw std::runtime_error(function_name + ". The point cloud \"" + name + "\" does not exist.");
        return it->second;
    }

    Particles::Ghost _ghost(const std::string& name, const std::string& function_name)
    {
        const auto ghosts = particles_.ghosts();
        const auto it = ghosts.find(name);
        if (it == ghosts.end())
            throw std::runtime_error(function_name + ". The ghost \"" + name + "\" does not exist.");
        return it->second;
    }

    void _change_ghost(const std::string& name, const std::string& function_name, const std::function<bool(Particles::Ghost&)>& change)
    {
        if (_is_replayed(&ReplayNames::ghosts, name))
            return;
        if (!particles_.change_ghost(name, change))
            throw std::runtime_error(function_name + ". The ghost \"" + name + "\" does not exist.");
    }

    // The joint of a ghost of a body. The caller must hold a lock of the state
    int _ghost_joint(const std::string& source, const std::string& joint, const std::string& function_name) const
    {
        const int id = mj_name2id(m_, mjOBJ_JOINT, joint.c_str());
        if (id < 0)
            throw std::runtime_error(function_name + ". The joint \"" + joint + "\" does not exist in the model.");
        if (m_->jnt_type[id] != mjJNT_HINGE && m_->jnt_type[id] != mjJNT_SLIDE)
            throw std::invalid_argument(function_name + ". The joint \"" + joint + "\" has several degrees of freedom.");
        const int root = mj_name2id(m_, mjOBJ_BODY, source.c_str());
        if (root < 0 || !_is_below(m_->jnt_bodyid[id], root))
            throw std::invalid_argument(function_name + ". The joint \"" + joint + "\" is not in the body \"" + source
                                        + "\" nor below it.");
        return id;
    }

    // Whether a body is another one, or is attached below it
    bool _is_below(int body, const int& root) const
    {
        while (body > root)
            body = m_->body_parentid[body];
        return body == root;
    }

    Particles::Zone _zone(const std::string& name, const std::string& function_name)
    {
        const auto zones = particles_.zones();
        const auto it = zones.find(name);
        if (it == zones.end())
            throw std::runtime_error(function_name + ". The zone \"" + name + "\" does not exist.");
        return it->second;
    }

    // What a text says
    static void _check_words(const std::string& text, const std::string& function_name)
    {
        if (text.size() > 1000)
            throw std::invalid_argument(function_name + ". The text can have up to 1000 bytes.");
    }

    Particles::Measurement _measurement(const std::string& name, const std::string& function_name)
    {
        const auto measurements = particles_.measurements();
        const auto it = measurements.find(name);
        if (it == measurements.end())
            throw std::runtime_error(function_name + ". The measurement \"" + name + "\" does not exist.");
        return it->second;
    }

    // What get_distance() and get_measurement() return
    Distance _public_distance(const BodyDistance& closest) const
    {
        auto name_of = [&](const int& k) -> std::string {
            const char* name = mj_id2name(m_, mjOBJ_BODY, closest.bodies[k]);
            return name ? name : "";
        };
        auto point = [&](const int& k) {
            return DQ(0, closest.points[k][0], closest.points[k][1], closest.points[k][2]);
        };
        return Distance{closest.distance, point(0), point(1), name_of(0), name_of(1)};
    }

    Particles::Text _text(const std::string& name, const std::string& function_name)
    {
        const auto texts = particles_.texts();
        const auto it = texts.find(name);
        if (it == texts.end())
            throw std::runtime_error(function_name + ". The text \"" + name + "\" does not exist.");
        return it->second;
    }

    Particles::Caption _caption(const CAPTION& type, const std::string& name, const std::string& function_name)
    {
        const auto captions = particles_.captions(type);
        const auto it = captions.find(name);
        if (it == captions.end())
            _throw_no_caption(type, name, function_name);
        return it->second;
    }
    [[noreturn]] static void _throw_no_caption(const CAPTION& type, const std::string& name, const std::string& function_name)
    {
        throw std::runtime_error(function_name + ". The " + (type == CAPTION::CALLOUT ? "callout" : "screen text") + " \"" + name + "\" does not exist.");
    }
    bool _is_caption_replayed(const CAPTION& type, const std::string& name)
    {
        return _is_replayed(type == CAPTION::CALLOUT ? &ReplayNames::callouts : &ReplayNames::screen_texts, name);
    }

    // Changes a text on the screen or a callout, unless it is that of a recording
    void _change_caption(const CAPTION& type, const std::string& name, const std::string& function_name,
                         const std::function<void(Particles::Caption&)>& change)
    {
        if (!_is_caption_replayed(type, name) && !particles_.change_caption(type, name, change))
            _throw_no_caption(type, name, function_name);
    }

    static std::array<float, 2> _screen_position(const Eigen::Vector2d& position, const std::string& function_name)
    {
        if (!position.allFinite() || position.minCoeff() < 0 || position.maxCoeff() > 1)
            throw std::invalid_argument(function_name + ". The position must be between 0 and 1: (0, 0) is the top left corner of the 3D view.");
        return {static_cast<float>(position(0)), static_cast<float>(position(1))};
    }

    static float _font_size(const double& size, const std::string& function_name)
    {
        if (!(size >= 1 && size <= 500))
            throw std::invalid_argument(function_name + ". The size of the font must be between 1 and 500.");
        return static_cast<float>(size);
    }

    static std::shared_ptr<const ScreenFont> _font(const FONT& font, const std::string& function_name)
    {
        try
        {
            return ScreenFont::get(font);
        }
        catch (const std::invalid_argument&)
        {
            throw std::invalid_argument(function_name + ". The font must be one of the library. For another one, give its file instead of CUSTOM.");
        }
    }

    static std::shared_ptr<const ScreenFont> _font(const std::string& file, const std::string& function_name)
    {
        try
        {
            return ScreenFont::load(file);
        }
        catch (const std::runtime_error& e)
        {
            throw std::runtime_error(function_name + ". " + e.what());
        }
    }

    void _add_caption(const CAPTION& type, const std::string& name, Particles::Caption caption, const Eigen::Vector2d& position,
                      const double& font_size, const Vector4d& rgba, const std::string& function_name)
    {
        if (name.empty())
            throw std::invalid_argument(function_name + ". The name cannot be empty.");
        _check_words(caption.text, function_name);
        caption.position = _screen_position(position, function_name);
        caption.size = _font_size(font_size, function_name);
        caption.rgba = _color(rgba, function_name);
        if (type == CAPTION::CALLOUT)
            _check_source(caption.source_name, caption.source, function_name);
        if (_is_caption_replayed(type, name))
            return;
        if (!particles_.add_caption(type, name, caption))
            throw std::invalid_argument(function_name + ". The " + (type == CAPTION::CALLOUT ? "callout" : "screen text") + " \"" + name + "\" already exists.");
    }

    Particles::Pen _pen(const std::string& name, const std::string& function_name)
    {
        const auto pens = particles_.pens();
        const auto it = pens.find(name);
        if (it == pens.end())
            throw std::runtime_error(function_name + ". The pen \"" + name + "\" does not exist.");
        return it->second;
    }

    ParticleSnapshot::Beam _beam(const std::string& name, const std::string& function_name)
    {
        const Particles::Laser laser = _laser(name, function_name);
        if (!model_loaded_)
            throw std::runtime_error(function_name + ". There is no model. Load it with load_model() first.");
        std::lock_guard<std::mutex> lock(physics_mutex_);
        ParticleSnapshot::Beam beam;
        if (!particles_.beam(laser, m_, d_, beam))
            throw std::runtime_error(function_name + ". The source of the laser \"" + name + "\" does not exist.");
        return beam;
    }

    /**
     * @brief _step_particles advances the smoke, the sparks and the confetti to the time of the data. The caller must hold physics_mutex_.
     */
    void _step_particles(const mjData* d, const double& max_elapsed = 0.5)
    {
        particles_.step(m_, d, max_elapsed);
    }

    void _finish_step()
    {
        _update_trails();
        _step_particles(d_);
        messages_.set_simulation_time(d_->time);
    }

    /**
     * @brief _sample_signals gives the viewer the values of the signals of the Plots panel after a step. The caller
     *        must hold physics_mutex_.
     * @param time_before The simulation time before the step: mj_step() computes the sensors and the forces with the
     *        state before it, and then the new positions and velocities.
     */
    void _sample_signals(const mjData* d, const double& time_before)
    {
        if (plot_sources_.empty() || !signals_.is_enabled())
            return;
        using Kind = MujocoGui::PlotSource::Kind;
        for (const MujocoGui::PlotSource& source : plot_sources_)
        {
            if (source.kind == Kind::SENSOR)
            {
                signals_.add(source.id, time_before, d->sensordata + m_->sensor_adr[source.object],
                             static_cast<std::size_t>(m_->sensor_dim[source.object]));
                continue;
            }
            const int dof = m_->jnt_dofadr[source.object];
            if (source.kind == Kind::JOINT_FORCE)
            {
                signals_.add(source.id, time_before, d->qfrc_actuator + dof, 1);
                continue;
            }
            const bool is_position = source.kind == Kind::JOINT_POSITION;
            const double values[2] = {is_position ? d->qpos[m_->jnt_qposadr[source.object]] : d->qvel[dof],
                                      _joint_command(d, source.actuator, is_position)};
            signals_.add(source.id, d->time, values, 2);
        }
    }

    /**
     * @brief _joint_command returns the position, or the velocity, that an actuator moves its joint to, or NaN if it
     *        has none. The caller must hold physics_mutex_.
     *
     * The force of an actuator is gain*ctrl + bias, with the bias b0 + b1*length + b2*velocity, where the length is the
     * position of the joint times the gear (as those of <position> and <velocity>). The position is that of a
     * zero force at rest, and the velocity, that of a zero force.
     */
    double _joint_command(const mjData* d, const int& actuator, const bool& is_position)
    {
        const double none = std::numeric_limits<double>::quiet_NaN();
        if (actuator < 0)
            return none;
        {
            std::lock_guard<std::mutex> lock(command_mutex_);
            if (motor_command_active_[actuator])
            {
                const MotorCommand& c = motor_commands_[actuator];
                return is_position ? (c.kp > 0 ? c.position : none) : (c.kd > 0 ? c.velocity : none);
            }
        }
        if (const int plugin = m_->actuator_plugin[actuator]; plugin >= 0)
        {
            const mjpPlugin* type = mjp_getPluginAtSlot(m_->plugin[plugin]);
            const double pid_gear = m_->actuator_gear[6 * actuator];
            const bool is_pid = type && std::string(type->name) == "mujoco.pid" && pid_gear != 0;
            return is_pid && is_position ? d->ctrl[actuator] / pid_gear : none;
        }
        if (m_->actuator_biastype[actuator] != mjBIAS_AFFINE || m_->actuator_gaintype[actuator] != mjGAIN_FIXED)
            return none;
        const double force = m_->actuator_gainprm[mjNGAIN * actuator] * d->ctrl[actuator];
        const mjtNum* bias = m_->actuator_biasprm + mjNBIAS * actuator;
        const double gear = m_->actuator_gear[6 * actuator];
        const double feedback = gear * (is_position ? bias[1] : (bias[1] == 0 ? bias[2] : 0));
        return feedback != 0 ? -(force + bias[0]) / feedback : none;
    }

    /**
     * @brief _physics_tick runs in the physics thread, every timestep. It steps until the
     *        simulation time reaches the wall-clock time ("catch-up"), so that the simulation
     *        keeps real time even when a wake-up is late. The lock is taken per step, so the
     *        viewer and the teleport methods never wait more than one step.
     */
    void _physics_tick()
    {
        const MessageScope scope(messages_);
        const auto now = steady_clock::now();
        int steps = 0;
        if (replaying_)
            _replay_tick(now);
        // The caller must hold physics_mutex_
        auto is_ahead = [&]() {
            return d_->time >= anchor_simulation_time_ + std::chrono::duration<double>(now - anchor_wall_time_).count();
        };
        while (!replaying_ && steps < max_steps_per_tick_)
        {
            std::unique_lock<std::mutex> plugins_lock;  // until the end of the step
            if (plugins_.has_before_step())
            {
                {
                    std::lock_guard<std::mutex> lock(physics_mutex_);
                    if (is_ahead())
                        break;
                }
                plugins_lock = plugins_.lock_step(false);
                if (!plugins_lock)
                {
                    // The model is changing: the time waits for it, since no step is done without its before_step()
                    std::lock_guard<std::mutex> lock(physics_mutex_);
                    _anchor_real_time();
                    break;
                }
                plugins_.before_step(*interface_);
            }
            std::lock_guard<std::mutex> lock(physics_mutex_);
            if (!plugins_lock && is_ahead())
                break;
            _apply_commands();
            _step();
            _publish_state();
            rtf_window_simulated_ += m_->opt.timestep;
            steps++;
        }
        if (steps == max_steps_per_tick_)
        {
            // The computer cannot keep up: run as fast as possible from here on, instead of trying
            // to recover the lost time later
            std::lock_guard<std::mutex> lock(physics_mutex_);
            _anchor_real_time();
        }

        // Real-time factor, measured over windows of 0.5 s
        const double window = std::chrono::duration<double>(now - rtf_window_start_).count();
        if (window >= 0.5)
        {
            real_time_factor_ = rtf_window_simulated_ / window;
            rtf_window_simulated_ = 0;
            rtf_window_start_ = now;
        }
    }

    /**
     * @brief _start_simulation starts the physics thread (if it is not running).
     * @param resume True to continue after a pause (edit_scene()): the last real-time factor is
     *        kept until the next measurement.
     */
    void _start_simulation(const bool& resume = false)
    {
        if (simulation_running_)
            return;
        {
            std::lock_guard<std::mutex> lock(physics_mutex_);
            _anchor_real_time();
            _publish_state();
            std::lock_guard<std::mutex> command_lock(command_mutex_);
            std::fill(command_pending_.begin(), command_pending_.end(), 0);
        }
        if (!resume)
            real_time_factor_ = 0;
        rtf_window_simulated_ = 0;
        rtf_window_start_ = steady_clock::now();
        if (!physics_thread_)
            physics_thread_ = std::make_unique<ThreadManager>("mujoco_physics", m_->opt.timestep,
                                                              [this]() { _physics_tick(); });
        // From here on, the getters read the snapshot and the commands go to the buffer
        simulation_running_ = true;
        physics_thread_->start();
    }

    /**
     * @brief _stop_simulation stops the physics thread (if it is running). The state is kept.
     * @param pause True for a pause (edit_scene()), which keeps the last real-time factor.
     */
    void _stop_simulation(const bool& pause = false)
    {
        if (!simulation_running_)
            return;
        physics_thread_->stop();
        // Commands written after the last step are not lost
        {
            std::lock_guard<std::mutex> lock(physics_mutex_);
            _apply_commands();
        }
        simulation_running_ = false;
        if (!pause)
            real_time_factor_ = 0;
    }

    /**
     * @brief The integrator of the model. The caller must hold physics_mutex_, or be the main thread, the only one that changes it.
     */
    SceneBuilder::INTEGRATOR _integrator() const
    {
        using INTEGRATOR = SceneBuilder::INTEGRATOR;
        for (const INTEGRATOR integrator : {INTEGRATOR::EULER, INTEGRATOR::RK4, INTEGRATOR::IMPLICIT, INTEGRATOR::IMPLICITFAST})
            if (to_mujoco(integrator) == m_->opt.integrator)
                return integrator;
        throw std::runtime_error("Bad call in Simulator::get_integrator. The integrator of the model is unknown.");
    }

    /**
     * @brief _set_integrator changes the integrator. Main thread only.
     * @param of_program See _change_model().
     */
    void _set_integrator(const SceneBuilder::INTEGRATOR& integrator, const bool& of_program = true)
    {
        const mjtIntegrator value = to_mujoco(integrator);
        if (value == m_->opt.integrator)
            return;
        _change_model([&]() {
            m_->opt.integrator = value;
            spec_->option.integrator = value;
        }, of_program);
    }

    /**
     * @brief _set_timestep changes the timestep, which is the period of the physics thread. Main thread only.
     * @param of_program See _change_model().
     */
    void _set_timestep(const double& timestep, const bool& of_program = true)
    {
        _check_not_replaying("set_timestep");
        if (timestep == m_->opt.timestep)  // only this thread changes it
            return;
        _end_state_recording("the timestep was changed");
        struct Pause  // the simulation continues also if the change fails
        {
            Impl& impl;
            const bool running;
            explicit Pause(Impl& simulator) : impl(simulator), running(simulator.simulation_running_) { impl._stop_simulation(true); }
            Pause(const Pause&) = delete;
            Pause& operator=(const Pause&) = delete;
            ~Pause()
            {
                if (running)
                    impl._start_simulation(true);
            }
        };
        const Pause pause(*this);
        _change_model([&]() {
            m_->opt.timestep = timestep;
            spec_->option.timestep = timestep;
            max_steps_per_tick_ = max_steps_per_tick(timestep);
        }, of_program);
        physics_thread_.reset();
    }

    //----------------------------------------------------------------------------------------------
    // Recordings of the simulation
    //----------------------------------------------------------------------------------------------

    std::shared_ptr<StateRecorder> _state_recorder()
    {
        std::lock_guard<std::mutex> lock(state_recorder_mutex_);
        return state_recorder_;
    }

    void _start_state_recording(const std::string& file, const std::string& function_name)
    {
        namespace fs = std::filesystem;
        if (fs::path(file).extension() != ".mjrec")
            throw std::invalid_argument(function_name + ". The name of the file \"" + file + "\" must end in .mjrec.");
        if (replaying_)
            throw std::runtime_error(function_name + ". A recording is being replayed (see end_replay()).");
        if (_state_recorder())
            throw std::runtime_error(function_name + ". The simulation is already being recorded.");
        _keep_changes();

        std::lock_guard<std::mutex> lock(physics_mutex_);
        auto recorder = std::make_shared<StateRecorder>(file, m_, _model_to_record());
        recorded_drawings_ = recorded_frame_poses_ = recorded_smokes_ = recorded_vectors_ = recorded_words_ = recorded_looks_ = recorded_postures_
            = recorded_points_version_ = -1;
        recorded_points_.clear();
        recorded_layers_version_.fill(-1);
        recorded_layers_.clear();
        particles_.follow_drawings(true);
        std::lock_guard<std::mutex> recorder_lock(state_recorder_mutex_);
        state_recorder_ = std::move(recorder);
        state_recording_error_.clear();
    }

    /**
     * @brief _model_to_record gives the scene to the recorder, whose thread writes it from a copy, as save_model() does. All its files
     *        are included. Main thread only.
     */
    std::function<Model()> _model_to_record()
    {
        namespace fs = std::filesystem;
        std::string name = fs::path(xml_model_).filename().string();
        const std::shared_ptr<mjSpec> spec(mj_copySpec(spec_), [](mjSpec* s) { if (s) mj_deleteSpec(s); });
        if (!spec)
            throw std::runtime_error("Failed to copy the scene, to record it.");
        return [spec, name, files = memory_files_, folder = model_folder_]() {
            SceneBuilder::Impl::SavedScene scene =
                SceneBuilder::Impl::save(spec.get(), files, folder, fs::path());
            return Model{name, std::move(scene.xml), std::move(scene.files)};
        };
    }

    /**
     * @brief _continue_state_recording goes on with the recording after the scene changed. What is drawn is recorded again, since it can
     *        be on other bodies. Main thread only, with physics_mutex_, and there must be a recorder.
     */
    void _continue_state_recording()
    {
        state_recorder_->change_model(m_, _model_to_record());
        recorded_drawings_ = recorded_frame_poses_ = recorded_smokes_ = recorded_vectors_ = recorded_words_ = recorded_looks_
            = recorded_postures_ = recorded_points_version_ = -1;
        recorded_layers_version_.fill(-1);
    }

    /**
     * @brief _stop_state_recording completes the recording, if there is one. The caller must not hold any lock.
     * @return The recording. If it failed, state_recording_error_ says why.
     */
    std::shared_ptr<StateRecorder> _stop_state_recording()
    {
        std::shared_ptr<StateRecorder> recorder;
        {
            std::lock_guard<std::mutex> lock(physics_mutex_);
            if (state_recorder_)
                _record_drawings();  // what changed after the last step
            particles_.follow_drawings(false);
            std::lock_guard<std::mutex> recorder_lock(state_recorder_mutex_);
            recorder.swap(state_recorder_);
        }
        if (!recorder)
            return nullptr;
        if (recorder->lost_steps() > 0)
            _report(MESSAGE::WARNING, std::to_string(recorder->lost_steps()) + " steps were not recorded: the disk could not "
                                      "keep up with the simulation.");
        try
        {
            recorder->finish();
        }
        catch (const std::exception& e)
        {
            std::lock_guard<std::mutex> lock(state_recorder_mutex_);
            state_recording_error_ = e.what();
        }
        if (!recorder->failed() && recorder->steps() > 0)
            last_state_recording_ = std::filesystem::absolute(recorder->file()).string();
        return recorder;
    }

    /**
     * @brief _end_state_recording completes the recording because of something else that the program did.
     * @param reason Empty: do not tell it.
     */
    void _end_state_recording(const std::string& reason)
    {
        const auto recorder = _stop_state_recording();
        if (!recorder)
            return;
        if (recorder->failed())
            _report(MESSAGE::FAILURE, state_recording_error_);
        else if (!reason.empty())
            _report(MESSAGE::WARNING, "The recording of the simulation ended, since " + reason + ".");
    }

    /**
     * @brief _log_message keeps a message of the program, also in the recording of the simulation.
     */
    void _log_message(const std::string& text, const MESSAGE& type, const std::optional<CAPPY>& cappy = std::nullopt)
    {
        messages_.add(type, text, "", false, cappy);
        if (const auto recorder = _state_recorder())
        {
            ByteWriter bytes;
            bytes.value(static_cast<std::int32_t>(type));
            bytes.text(text);
            recorder->add_event(RecordedEvent::Type::MESSAGE, bytes.bytes.data(), bytes.bytes.size());
        }
    }

    void _report(const MESSAGE& type, const std::string& text)
    {
        messages_.add(type, text);
        if (type != MESSAGE::INFO)
            std::cerr << "mujoco_stage: " << text << std::endl;
    }

    /**
     * @brief _record_step adds the values with which mj_step() is about to run, if the simulation is recorded. It only copies
     *        them. The caller must hold physics_mutex_.
     */
    void _record_step()
    {
        if (!state_recorder_)
            return;
        if (state_recorder_->failed())
        {
            std::lock_guard<std::mutex> lock(state_recorder_mutex_);
            try
            {
                state_recorder_->finish();
            }
            catch (const std::exception& e)
            {
                state_recording_error_ = e.what();
                _report(MESSAGE::FAILURE, state_recording_error_);
            }
            state_recorder_.reset();
            particles_.follow_drawings(false);
            return;
        }
        _record_drawings();
        // Real time does not wait for the disk
        double* row = state_recorder_->begin_row(!simulation_running_);
        if (!row)
            return;
        const RowLayout& layout = state_recorder_->layout();
        write_row(m_, d_, layout, row);
        double* motor = row + layout.motors;
        {
            std::lock_guard<std::mutex> lock(command_mutex_);
            for (int i = 0; i < m_->nu; i++, motor += RowLayout::MOTOR_SIZE)
            {
                const MotorCommand& c = motor_commands_[i];
                const double values[RowLayout::MOTOR_SIZE] = {1, c.position, c.velocity, c.force, c.kp, c.kd};
                if (motor_command_active_[i])
                    std::copy(values, values + RowLayout::MOTOR_SIZE, motor);
                else
                    std::fill(motor, motor + RowLayout::MOTOR_SIZE, 0);
            }
        }
        state_recorder_->end_row();
    }

    // The caller must hold physics_mutex_
    void _record_event(const RecordedEvent::Type& type)
    {
        if (state_recorder_)
            state_recorder_->add_event(type);
    }

    /**
     * @brief _record_drawings records what the program draws, if it changed: the reference frames, the trajectories (but not
     *        those of the GUI, nor the points of the trails, which grow again) and the harnesses. If only the frames moved, only
     *        their poses. The caller must hold physics_mutex_, and there must be a recorder.
     */
    void _record_drawings()
    {
        _record_layers();
        const long smokes_version = particles_.version(), vectors_version = particles_.vectors_version(),
                   words_version = particles_.words_version(), looks_version = particles_.looks_version(),
                   postures_version = particles_.postures_version(), points_version = particles_.points_version();
        // What changes at every step is recorded in the order of the names, those of smokes_version. If the program added or removed
        // something meanwhile, it is recorded at the next step, with the new names
        auto same_names = [&]() { return particles_.version() == smokes_version; };
        // The points of the clouds that have other ones, also if they were added
        if (recorded_smokes_ != smokes_version || recorded_points_version_ != points_version)
        {
            for (const auto& [name, cloud] : particles_.clouds())
                if (const auto [it, is_new] = recorded_points_.try_emplace(name, 0); is_new || it->second != cloud.points->id)
                {
                    it->second = cloud.points->id;
                    state_recorder_->add_points(name, cloud.points);
                }
            recorded_points_version_ = points_version;
        }
        if (recorded_smokes_ != smokes_version)
        {
            const std::map<std::string, Particles::Smoke> smokes = particles_.smokes();
            const std::map<std::string, Particles::Laser> lasers = particles_.lasers();
            const std::map<std::string, Particles::Arrow> arrows = particles_.arrows();
            const std::map<std::string, Particles::Text> texts = particles_.texts();
            const std::map<std::string, Particles::Zone> zones = particles_.zones();
            const std::map<std::string, Particles::Ghost> ghosts = particles_.ghosts();
            const std::map<std::string, Particles::Cloud> clouds = particles_.clouds();
            const std::map<std::string, Particles::Flame> flames = particles_.flames();
            const std::map<std::string, Particles::Measurement> measurements = particles_.measurements();
            const std::map<std::string, Particles::Pen> pens = particles_.pens();
            const std::map<std::string, Particles::Caption> screen_texts = particles_.captions(CAPTION::SCREEN_TEXT);
            const std::map<std::string, Particles::Caption> callouts = particles_.captions(CAPTION::CALLOUT);
            if (!screen_texts.empty() || !callouts.empty() || !pens.empty() || !smokes.empty() || !lasers.empty() || !arrows.empty() || !texts.empty() || !zones.empty() || !ghosts.empty()
                || !clouds.empty() || !flames.empty() || !measurements.empty() || recorded_smokes_ >= 0)
            {
                ByteWriter w;
                w.value(static_cast<std::uint64_t>(smokes.size()));
                for (const auto& [name, smoke] : smokes)
                {
                    w.text(name);
                    w.value(static_cast<std::int32_t>(smoke.source));
                    w.text(smoke.source_name);
                    for (const float v : {smoke.intensity, smoke.size, smoke.duration, smoke.rgb[0], smoke.rgb[1], smoke.rgb[2]})
                        w.value(v);
                    w.value(static_cast<std::uint8_t>(smoke.enabled));
                }
                w.value(static_cast<std::uint64_t>(lasers.size()));
                for (const auto& [name, laser] : lasers)
                {
                    w.text(name);
                    w.value(static_cast<std::int32_t>(laser.source));
                    w.text(laser.source_name);
                    for (const float v : {laser.intensity, laser.rgb[0], laser.rgb[1], laser.rgb[2], laser.width, laser.range})
                        w.value(v);
                    w.value(static_cast<std::uint8_t>(laser.enabled));
                }
                w.value(static_cast<std::uint64_t>(arrows.size()));
                for (const auto& [name, arrow] : arrows)
                {
                    w.text(name);
                    w.value(static_cast<std::int32_t>(arrow.source));
                    w.text(arrow.source_name);
                    w.value(arrow.vector);
                    w.value(arrow.scale);
                    w.value(arrow.rgba);
                    w.value(arrow.width);
                    w.value(static_cast<std::uint8_t>(arrow.enabled));
                }
                w.value(static_cast<std::uint64_t>(texts.size()));
                for (const auto& [name, text] : texts)
                {
                    w.text(name);
                    w.value(static_cast<std::int32_t>(text.source));
                    w.text(text.source_name);
                    w.text(text.text);
                    w.value(text.offset);
                    w.value(text.size);
                    w.value(text.rgba);
                    w.value(static_cast<std::uint8_t>(text.enabled));
                }
                w.value(static_cast<std::uint64_t>(zones.size()));
                for (const auto& [name, zone] : zones)
                {
                    w.text(name);
                    w.value(static_cast<std::int32_t>(zone.source));
                    w.text(zone.source_name);
                    w.value(static_cast<std::int32_t>(zone.shape));
                    w.value(zone.position);
                    w.value(zone.rotation);
                    w.value(zone.size);
                    w.value(zone.rgba);
                    // One bit each, so that the recordings of the versions without the second one are read too
                    w.value(static_cast<std::uint8_t>((zone.enabled ? 1 : 0) | (zone.listed ? 0 : 2)));
                }
                w.value(static_cast<std::uint64_t>(ghosts.size()));
                for (const auto& [name, ghost] : ghosts)
                {
                    w.text(name);
                    w.value(static_cast<std::int32_t>(ghost.source));
                    w.text(ghost.source_name);
                    w.value(ghost.rgba);
                    w.value(static_cast<std::uint8_t>(ghost.has_base));
                    w.value(ghost.base);
                    w.value(static_cast<std::uint64_t>(ghost.joints.size()));
                    for (const auto& [joint, position] : ghost.joints)
                    {
                        w.text(joint);
                        w.value(position);
                    }
                    w.value(static_cast<std::uint8_t>(ghost.enabled));
                }
                w.value(static_cast<std::uint64_t>(clouds.size()));
                for (const auto& [name, cloud] : clouds)
                {
                    w.text(name);
                    w.value(static_cast<std::int32_t>(cloud.source));
                    w.text(cloud.source_name);
                    w.value(cloud.position);
                    w.value(cloud.rotation);
                    w.value(cloud.size);
                    w.value(cloud.rgba);
                    w.value(static_cast<std::uint8_t>(cloud.enabled));
                }
                w.value(static_cast<std::uint64_t>(flames.size()));
                for (const auto& [name, flame] : flames)
                {
                    w.text(name);
                    w.value(static_cast<std::int32_t>(flame.source));
                    w.text(flame.source_name);
                    w.value(flame.size);
                    w.value(flame.intensity);
                    w.value(flame.rgb);
                    w.value(static_cast<std::uint8_t>(flame.enabled));
                }
                w.value(static_cast<std::uint64_t>(measurements.size()));
                for (const auto& [name, measurement] : measurements)
                {
                    w.text(name);
                    w.text(measurement.source_name);
                    w.text(measurement.other_name);
                    w.value(static_cast<std::int32_t>(measurement.type));
                    w.value(measurement.rgba);
                    w.value(static_cast<std::uint8_t>(measurement.enabled));
                }
                w.value(static_cast<std::uint64_t>(pens.size()));
                for (const auto& [name, pen] : pens)
                {
                    w.text(name);
                    w.value(static_cast<std::int32_t>(pen.source));
                    w.text(pen.source_name);
                    w.value(pen.rgba);
                    w.value(pen.width);
                    w.value(pen.range);
                    w.value(static_cast<std::uint8_t>(pen.enabled));
                }
                for (const auto* captions : {&screen_texts, &callouts})
                {
                    w.value(static_cast<std::uint64_t>(captions->size()));
                    for (const auto& [name, caption] : *captions)
                    {
                        w.text(name);
                        w.value(static_cast<std::int32_t>(caption.source));
                        w.text(caption.source_name);
                        w.text(caption.text);
                        w.value(caption.position);
                        w.value(caption.size);
                        w.value(caption.rgba);
                        w.text(caption.font->id());
                        w.value(static_cast<std::uint8_t>(caption.with_children));
                        w.value(static_cast<std::uint8_t>(caption.enabled));
                    }
                }
                for (const auto& [name, caption] : callouts)  // since 2.52
                {
                    w.value(static_cast<std::int32_t>(caption.style));
                    for (const auto& color : {caption.line_rgba, caption.text_rgba})
                    {
                        w.value(static_cast<std::uint8_t>(color.has_value()));
                        w.value(color.value_or(std::array<float, 4>{}));
                    }
                }
                for (const auto& [name, measurement] : measurements)  // since 2.57
                {
                    w.value(static_cast<std::uint8_t>(measurement.scopes.from == BODY_SCOPE::BODY));
                    w.value(static_cast<std::uint8_t>(measurement.scopes.to == BODY_SCOPE::BODY));
                }
                state_recorder_->add_smokes(std::move(w.bytes));
                recorded_smokes_ = smokes_version;
                recorded_vectors_ = vectors_version;
                recorded_words_ = words_version;
                recorded_looks_ = looks_version;
                recorded_postures_ = postures_version;
            }
        }
        if (const auto news = particles_.take_drawing_news(); !news.empty())
        {
            ByteWriter w;
            for (const auto& [name, ink] : news)
            {
                w.text(name);
                w.value(static_cast<std::uint8_t>(ink.restarts));
                w.value(static_cast<std::uint64_t>(ink.touches.size()));
                w.raw(ink.touches.data(), ink.touches.size()*sizeof(InkTouch));
            }
            state_recorder_->add_inks(std::move(w.bytes));
        }
        if (recorded_smokes_ >= 0 && recorded_postures_ != postures_version)
        {
            // Of all the ghosts, in the order of their names and of those of their joints
            ByteWriter w;
            for (const auto& [name, ghost] : particles_.ghosts())
            {
                w.value(ghost.rgba);
                if (ghost.has_base)
                    for (const double& v : ghost.base)
                        w.value(static_cast<float>(v));
                for (const auto& [joint, position] : ghost.joints)
                    w.value(static_cast<float>(position));
            }
            if (same_names())
            {
                state_recorder_->add_ghosts(std::move(w.bytes));
                recorded_postures_ = postures_version;
            }
        }
        if (recorded_smokes_ >= 0 && recorded_looks_ != looks_version)
        {
            // Of all the zones, in the order of their names
            ByteWriter w;
            for (const auto& [name, zone] : particles_.zones())
            {
                w.value(zone.size);
                w.value(zone.rgba);
            }
            if (same_names())
            {
                state_recorder_->add_zones(std::move(w.bytes));
                recorded_looks_ = looks_version;
            }
        }
        if (recorded_smokes_ >= 0 && recorded_words_ != words_version)
        {
            // Of all the texts, in the order of their names, and then those of the screen and the callouts
            ByteWriter w;
            for (const auto& [name, text] : particles_.texts())
                w.text(text.text);
            for (const CAPTION type : {CAPTION::SCREEN_TEXT, CAPTION::CALLOUT})
                for (const auto& [name, caption] : particles_.captions(type))
                    w.text(caption.text);
            if (same_names())
            {
                state_recorder_->add_texts(std::move(w.bytes));
                recorded_words_ = words_version;
            }
        }
        if (recorded_smokes_ >= 0 && recorded_vectors_ != vectors_version)
        {
            // Of all the arrows, in the order of their names
            ByteWriter w;
            for (const auto& [name, arrow] : particles_.arrows())
                for (const double& v : arrow.vector)
                    w.value(static_cast<float>(v));
            if (same_names())
            {
                state_recorder_->add_vectors(std::move(w.bytes));
                recorded_vectors_ = vectors_version;
            }
        }
        const long drawings = drawings_version_, poses = frame_poses_version_;
        if (recorded_drawings_ != drawings)
        {
            recorded_drawings_ = drawings;
            recorded_frame_poses_ = -1;
            ByteWriter w;
            {
                std::lock_guard<std::mutex> lock(reference_frames_mutex_);
                w.value(static_cast<std::uint64_t>(reference_frames_.size()));
                for (const auto& [name, frame] : reference_frames_)
                {
                    w.text(name);
                    w.value(frame.axis_length);
                    w.value(frame.axis_width);
                    w.value(frame.opacity);
                    w.value(static_cast<std::uint8_t>(frame.show_label));
                }
            }
            {
                std::lock_guard<std::mutex> lock(trajectories_mutex_);
                w.value(static_cast<std::uint64_t>(std::count_if(trajectories_.begin(), trajectories_.end(), [](const auto& t) {
                    return !is_gui_trail(t.first); })));
                for (const auto& [name, t] : trajectories_)
                {
                    if (is_gui_trail(name))
                        continue;
                    w.text(name);
                    w.value(t.rgba);
                    w.value(t.line_width);
                    for (const bool flag : {t.hidden, t.is_trail, t.has_source})
                        w.value(static_cast<std::uint8_t>(flag));
                    w.value(static_cast<std::int32_t>(t.source));
                    w.text(t.source_name);
                    w.value(static_cast<std::uint64_t>(t.max_points));
                    w.value(t.min_distance);
                    w.value(static_cast<std::uint64_t>(t.is_trail ? 0 : t.points.size()));
                    if (!t.is_trail)
                        for (const auto& point : t.points)
                            w.value(point);
                }
            }
            {
                std::lock_guard<std::mutex> lock(command_mutex_);
                w.value(static_cast<std::uint64_t>(harnesses_.size()));
                for (const auto& [name, h] : harnesses_)
                {
                    w.text(name);
                    w.raw(h.anchor, sizeof(h.anchor));
                    w.raw(h.attachment, sizeof(h.attachment));
                    for (const double v : {h.length, h.stiffness, h.damping, h.swing_damping})
                        w.value(v);
                    w.value(static_cast<std::int32_t>(h.type));
                    w.value(static_cast<std::uint8_t>(h.enabled));
                }
            }
            {
                // The styles of the trails, since 2.38.0: the previous versions stop reading before them
                std::lock_guard<std::mutex> lock(trajectories_mutex_);
                for (const auto& [name, t] : trajectories_)
                    if (t.is_trail && t.style != TRAIL_STYLE::LINE && !is_gui_trail(name))
                    {
                        w.text(name);
                        w.value(static_cast<std::int32_t>(t.style));
                        w.value(t.radius);
                        w.value(t.duration);
                    }
            }
            state_recorder_->add_drawings(std::move(w.bytes));
        }
        if (recorded_frame_poses_ != poses)
        {
            recorded_frame_poses_ = poses;
            ByteWriter w;
            std::lock_guard<std::mutex> lock(reference_frames_mutex_);
            for (const auto& [name, frame] : reference_frames_)
            {
                w.text(name);
                w.raw(frame.pose.q.data(), 8 * sizeof(double));
            }
            if (!w.bytes.empty())
                state_recorder_->add_event(RecordedEvent::Type::FRAMES, w.bytes.data(), w.bytes.size());
        }
    }

    /**
     * @brief _record_layers records all the layers and what they have, if something changed. The caller must hold physics_mutex_, and
     *        there must be a recorder.
     */
    void _record_layers()
    {
        // What the program adds or removes can change them too
        const std::array<long, 3> version = {layers_version_, particles_.version(), drawings_version_};
        if (recorded_layers_version_ == version)
            return;
        recorded_layers_version_ = version;
        ByteWriter w;
        const std::map<std::string, bool> layers = layers_.all();
        w.value(static_cast<std::uint64_t>(layers.size()));
        for (const auto& [layer, visible] : layers)
        {
            w.text(layer);
            w.value(static_cast<std::uint8_t>(visible));
        }
        std::vector<LayerElement> elements;
        for (LayerElement& element : _drawn_layer_elements())
            if (element.layer != Layers::DEFAULT && !(element.type == LAYER_ELEMENT::TRAJECTORY && is_gui_trail(element.name)))
                elements.push_back(std::move(element));
        const BodyLayers::Given given = body_layers_.given();
        for (const mjtObj& type : LAYER_TYPES)
            for (const auto& [name, layer] : given.of(type))
                elements.push_back({layer_element(type), name, layer});
        w.value(static_cast<std::uint64_t>(elements.size()));
        for (const LayerElement& element : elements)
        {
            w.value(static_cast<std::int32_t>(element.type));
            w.text(element.name);
            w.text(element.layer);
        }
        if (w.bytes == recorded_layers_)
            return;
        recorded_layers_ = w.bytes;
        state_recorder_->add_layers(std::move(w.bytes));
    }

    // A value of the program, for the Plots panel and for the recording
    void _plot(const std::string& name, const double& time, const double* values, const std::size_t& n)
    {
        if (_is_replayed(&ReplayNames::plots, name))
            return;
        if (signals_.is_enabled())
            signals_.add(name, time, values, n);
        if (const auto recorder = _state_recorder())
            recorder->add_plot(name, time, values, n);
    }

    //----------------------------------------------------------------------------------------------
    // Replay of a recording
    //----------------------------------------------------------------------------------------------

    void _load_state_recording(const std::string& file)
    {
        _end_state_recording("another model was loaded");
        const MessageScope scope(messages_);
        auto recording = std::make_unique<StateRecording>(file);
        CompiledModel compiled;
        const int first_model = recording->model_index(0);
        recording->compile(compiled, first_model);
        Model model = recording->model(first_model);
        // Of the simulation that was running here: what the user sees stays as it is
        const bool same_model = model_loaded_ && m_->nnames == compiled.model->nnames
                                && std::equal(m_->names, m_->names + m_->nnames, compiled.model->names);
        const std::string tracked = camera_tracking_body_;
        const PluginList::Change plugin_change(plugins_, *interface_);
        _set_model(compiled, model.name, same_model);
        if (same_model)
            camera_tracking_body_ = tracked;
        memory_files_ = std::move(model.assets);
        model_folder_.clear();

        std::lock_guard<std::mutex> lock(physics_mutex_);
        replay_data_ = mj_makeData(m_);
        if (!replay_data_)
            throw std::runtime_error("Failed to allocate the data of the recording.");
        {
            std::lock_guard<std::mutex> names_lock(replay_names_mutex_);
            replay_names_.plots.insert(recording->plots().begin(), recording->plots().end());
            // Of the whole recording: those of the program with the same names do not appear before their time
            for (int i = recording->smokes_index(recording->steps()); i >= 0; i--)
            {
                const auto [smokes, lasers, arrows, texts, zones, ghosts, clouds, flames, measurements, pens, screen_texts, callouts] = _read_smokes(*recording, i);
                for (const auto& [name, smoke] : smokes)
                    replay_names_.smokes.insert(name);
                for (const auto& [name, laser] : lasers)
                    replay_names_.lasers.insert(name);
                for (const auto& [name, arrow] : arrows)
                    replay_names_.arrows.insert(name);
                for (const auto& [name, text] : texts)
                    replay_names_.texts.insert(name);
                for (const auto& [name, zone] : zones)
                    replay_names_.zones.insert(name);
                for (const auto& [name, ghost] : ghosts)
                    replay_names_.ghosts.insert(name);
                for (const auto& [name, cloud] : clouds)
                    replay_names_.clouds.insert(name);
                for (const auto& [name, flame] : flames)
                    replay_names_.flames.insert(name);
                for (const auto& [name, measurement] : measurements)
                    replay_names_.measurements.insert(name);
                for (const auto& [name, pen] : pens)
                    replay_names_.pens.insert(name);
                for (const auto& [name, caption] : screen_texts)
                    replay_names_.screen_texts.insert(name);
                for (const auto& [name, caption] : callouts)
                    replay_names_.callouts.insert(name);
            }
        }
        replay_smokes_ = -2;  // none was applied yet
        replay_layers_index_ = -1;
        layers_.set_replay(true);
        replay_vectors_ = replay_words_ = replay_looks_ = replay_postures_ = -1;
        replay_ = std::move(recording);
        replay_model_ = first_model;
        replay_layout_ = std::make_unique<RowLayout>(m_);
        replay_steps_ = replay_->steps();
        replay_timestep_ = replay_->timestep();
        replay_has_particles_ = replay_->has_particles();
        replay_speed_ = 1;
        replay_notice_ = false;
        replaying_ = true;
        _show_replay(0, true);
    }

    /**
     * @brief _forget_replay ends the replay. The simulation can continue from the state that it shows. The caller must hold
     *        physics_mutex_, or have stopped the threads.
     */
    void _forget_replay()
    {
        replaying_ = false;
        replay_jump_ = -1;
        replay_model_ = 0;
        replay_.reset();
        replay_layout_.reset();
        if (replay_data_)
            mj_deleteData(replay_data_);
        replay_data_ = nullptr;
        replay_step_ = replay_steps_ = 0;
        particles_.end_replay_of_pens();
        replay_drawings_ = replay_smokes_ = replay_inks_ = replay_vectors_ = replay_words_ = replay_looks_ = replay_postures_ = -1;
        layers_.set_replay(false);
        replay_layers_index_ = -1;
        replay_layers_ = RecordedLayers();
        replay_layers_before_.reset();
        replay_has_particles_ = false;
        std::lock_guard<std::mutex> lock(replay_names_mutex_);
        replay_names_ = ReplayNames();
    }

    void _end_replay()
    {
        std::lock_guard<std::mutex> lock(physics_mutex_);
        if (!replaying_)
            return;
        _forget_replay();
        _anchor_real_time();
        std::lock_guard<std::mutex> command_lock(command_mutex_);
        std::fill(command_pending_.begin(), command_pending_.end(), 0);
        external_wrenches_.clear();
    }

    /**
     * @brief _ignore_in_replay whether what the program asks has no effect, since the state is that of a recording. It is told
     *        once. The caller must not hold the lock of the messages.
     */
    bool _ignore_in_replay()
    {
        if (!replaying_)
            return false;
        if (!replay_notice_.exchange(true))
            messages_.add(MESSAGE::INFO, "The commands have no effect: a recording is being replayed",
                          "The state of the simulation is that of the recording. end_replay(), or Continue from here in the "
                          "window, simulates again from this instant.");
        return true;
    }

    void _check_not_replaying(const std::string& function) const
    {
        if (replaying_)
            throw std::runtime_error("Bad call in Simulator::" + function + ". A recording is being replayed, so its "
                                     "scene cannot be edited. Call end_replay() first (Continue from here, in the window).");
    }

    // Whether something that the program names is one of the recording, which replays it
    static std::set<std::string> ReplayNames::* _replay_names(const LAYER_ELEMENT& type)
    {
        switch (type)
        {
        case LAYER_ELEMENT::REFERENCE_FRAME: return &ReplayNames::frames;
        case LAYER_ELEMENT::TRAJECTORY:      return &ReplayNames::trajectories;
        case LAYER_ELEMENT::ARROW:           return &ReplayNames::arrows;
        case LAYER_ELEMENT::TEXT:            return &ReplayNames::texts;
        case LAYER_ELEMENT::ZONE:            return &ReplayNames::zones;
        case LAYER_ELEMENT::GHOST:           return &ReplayNames::ghosts;
        case LAYER_ELEMENT::MEASUREMENT:     return &ReplayNames::measurements;
        case LAYER_ELEMENT::SCREEN_TEXT:     return &ReplayNames::screen_texts;
        case LAYER_ELEMENT::CALLOUT:         return &ReplayNames::callouts;
        case LAYER_ELEMENT::POINT_CLOUD:
        case LAYER_ELEMENT::BODY:
        case LAYER_ELEMENT::CAMERA:
        case LAYER_ELEMENT::LIGHT:
        case LAYER_ELEMENT::SENSOR:          break;
        }
        return &ReplayNames::clouds;
    }

    bool _is_replayed(std::set<std::string> ReplayNames::* names, const std::string& name)
    {
        if (!replaying_)
            return false;
        std::lock_guard<std::mutex> lock(replay_names_mutex_);
        return (replay_names_.*names).count(name) > 0;
    }

    /**
     * @brief _apply_replay_row sets the values of a step in d_, or in replay_data_. The caller must hold physics_mutex_.
     */
    void _apply_replay_row(mjData* d, const double* row)
    {
        apply_row(m_, d, *replay_layout_, row);
        const double* motor = row + replay_layout_->motors;
        std::lock_guard<std::mutex> lock(command_mutex_);
        for (int i = 0; i < m_->nu; i++, motor += RowLayout::MOTOR_SIZE)
        {
            motor_command_active_[i] = motor[0] != 0;
            motor_commands_[i] = {motor[1], motor[2], motor[3], motor[4], motor[5]};
        }
    }

    /**
     * @brief _replay_step replays the next step: MuJoCo computes it from its recorded values, so that the contacts, the forces
     *        and the sensors are also those of the simulation. The caller must hold physics_mutex_.
     */
    void _replay_step()
    {
        _apply_replay_row(d_, replay_->row(replay_step_));
        _compute_step();
        mju_zero(d_->xfrc_applied, 6 * m_->nbody);  // they are of the step, as in _remove_wrenches()
        _finish_step();
        replay_step_++;
        if (_needs_other_model(replay_step_, true))
            return;
        _apply_replay_layers(replay_step_);
        _apply_replay_drawings(replay_step_);
        _apply_replay_smokes(replay_step_);
        _apply_replay_vectors(replay_step_);
        _apply_replay_words(replay_step_);
        _apply_replay_looks(replay_step_);
        _apply_replay_postures(replay_step_);
        _apply_replay_points(replay_step_);
        _apply_replay_inks(replay_step_, false);
        _finish_replay_layers();
        _apply_replay_events(replay_step_, true);
    }

    /**
     * @brief _needs_other_model whether an object was cut between the step that is shown and another one. Then the replay waits until
     *        _change_replay_model() shows it. The caller must hold physics_mutex_.
     * @param goes_on It is the next step of those that are shown: the plots and the trails go on.
     */
    bool _needs_other_model(const long& step, const bool& goes_on)
    {
        if (replay_->model_index(step) == replay_model_)
            return false;
        replay_jump_goes_on_ = goes_on;
        replay_jump_ = step;
        return true;
    }

    /**
     * @brief _change_replay_model shows the step that waits for another model, if any. The main thread changes it: if it is called from
     *        another one, or by a plugin, it is done later, in should_close_window(). The caller cannot hold use_model().
     */
    void _change_replay_model()
    {
        if (replay_jump_ < 0 || std::this_thread::get_id() != main_thread_ || plugins_.is_in_a_call())
            return;
        const MessageScope scope(messages_, true);
        try
        {
            CompiledModel compiled;
            Model model;
            int index;
            {
                std::lock_guard<std::mutex> lock(physics_mutex_);
                if (!replaying_ || replay_jump_ < 0)
                    return;
                index = replay_->model_index(replay_jump_);
                if (index != replay_model_)
                {
                    replay_->compile(compiled, index);
                    model = replay_->model(index);
                }
            }
            std::optional<PluginList::Change> plugin_change;
            if (compiled.model)
            {
                plugin_change.emplace(plugins_, *interface_);
                const SceneChange change(*this, compiled.model);
                const SceneBuilder::Impl scene(compiled.spec, compiled.model);
                recompile(scene, change.rebuild_gpu_context, std::exchange(compiled.model, nullptr));
                mj_deleteSpec(std::exchange(spec_, std::exchange(compiled.spec, nullptr)));
                vfs_ = std::move(compiled.vfs);
                memory_files_ = std::move(model.assets);
            }
            std::lock_guard<std::mutex> lock(physics_mutex_);
            if (!replaying_)
                return;
            replay_layout_ = std::make_unique<RowLayout>(m_);
            if (replay_data_)
                mj_deleteData(replay_data_);
            replay_data_ = mj_makeData(m_);
            if (!replay_data_)
                throw std::runtime_error("Failed to allocate the data of the recording.");
            replay_model_ = index;
            const long step = replay_jump_;
            if (replay_->model_index(step) != index)
                return;  // another thread asked for another step meanwhile
            _show_replay(step, !replay_jump_goes_on_);
            if (replay_jump_goes_on_)
                _apply_replay_events(step, true);
            replay_jump_ = -1;
        }
        catch (const std::exception& e)
        {
            std::lock_guard<std::mutex> lock(physics_mutex_);
            replay_steps_ = replay_step_.load();
            replay_jump_ = -1;
            _report(MESSAGE::FAILURE, e.what());
        }
    }

    // The time of the simulation after some steps of the recording: the state starts with it
    double _replay_time(const long& step)
    {
        return step < replay_steps_ ? replay_->row(step)[0] : replay_->row(replay_steps_ - 1)[0] + replay_timestep_;
    }

    /**
     * @brief _apply_replay_layers shows and hides the layers as they were after some steps. What the user shows or hides
     *        during the replay stays like that, whatever the recording does with it. The elements that are added next are already in
     *        their layers, and _finish_replay_layers() moves the others. The caller must hold physics_mutex_.
     */
    void _apply_replay_layers(const long& step)
    {
        const int index = replay_->layers_index(step);
        if (index < 0 || index == replay_layers_index_)
            return;
        const bool is_first = replay_layers_index_ < 0;
        replay_layers_index_ = index;
        replay_layers_before_ = std::exchange(replay_layers_, RecordedLayers());
        const std::vector<char> bytes = replay_->layers(index);
        ByteReader r(bytes);
        for (std::uint64_t n = r.value<std::uint64_t>(); n > 0; n--)
        {
            const std::string layer = r.text();
            replay_layers_.visible[layer] = r.value<std::uint8_t>() != 0;
        }
        for (std::uint64_t n = r.value<std::uint64_t>(); n > 0; n--)
        {
            const LAYER_ELEMENT type = static_cast<LAYER_ELEMENT>(r.value<std::int32_t>());
            const std::string name = r.text(), layer = r.text();
            if (has_parent_layer(type))
                replay_layers_.given.of(object_type(type))[name] = layer;
            else
                replay_layers_.drawn[{type, name}] = layer;
        }
        for (const auto& [layer, visible] : replay_layers_.visible)
            if (const auto before = replay_layers_before_->visible.find(layer);
                before == replay_layers_before_->visible.end() || before->second != visible)
                layers_.replay(layer, visible);
        if (is_first)
            body_layers_.assign(replay_layers_.given);  // instead of those that they have now
    }

    /**
     * @brief _finish_replay_layers moves what changed of layer in the last _apply_replay_layers(), and removes the layers that the
     *        recording does not have any more. The caller must hold physics_mutex_.
     */
    void _finish_replay_layers()
    {
        if (!replay_layers_before_)
            return;
        const RecordedLayers before = std::move(*replay_layers_before_);
        replay_layers_before_.reset();
        for (const LayerElement& element : _drawn_layer_elements())
            if (_is_replayed(_replay_names(element.type), element.name))
                if (const std::string layer = _replay_layer(element.type, element.name); layer != element.layer)
                    _change_layer(element.type, element.name, "", [&layer](std::string& current) { current = layer; });

        BodyLayers::Given given = body_layers_.given();
        for (const mjtObj& type : LAYER_TYPES)
        {
            const std::map<std::string, std::string>&old = before.given.of(type), &now = replay_layers_.given.of(type);
            std::map<std::string, std::string>& layers = given.of(type);
            for (const auto& [name, layer] : old)
                if (!now.count(name))
                    layers.erase(name);
            for (const auto& [name, layer] : now)
                if (const auto it = old.find(name); it == old.end() || it->second != layer)
                {
                    layers[name] = layer;
                    layers_.add(layer);
                }
        }
        body_layers_.assign(given);

        std::set<std::string> removed;
        for (const auto& [layer, visible] : before.visible)
            if (!replay_layers_.visible.count(layer))
                removed.insert(layer);
        _remove_unused_layers(std::move(removed));
    }

    // The layer that an element has in the recording
    std::string _replay_layer(const LAYER_ELEMENT& type, const std::string& name)
    {
        const auto it = replay_layers_.drawn.find({type, name});
        if (it == replay_layers_.drawn.end())
            return Layers::DEFAULT;
        if (!layers_.exists(it->second))  // the user removed it when it was empty
        {
            const auto visible = replay_layers_.visible.find(it->second);
            layers_.replay(it->second, visible == replay_layers_.visible.end() || visible->second);
        }
        return it->second;
    }

    /**
     * @brief _apply_replay_smokes puts the smokes that the program had after some steps, if they are not there yet. The caller
     *        must hold physics_mutex_.
     */
    void _apply_replay_smokes(const long& step)
    {
        const int index = replay_->smokes_index(step);
        if (index == replay_smokes_)
            return;
        replay_smokes_ = index;
        replay_vectors_ = replay_words_ = replay_looks_ = replay_postures_ = -1;  // they have those of that moment
        std::set<std::string> smoke_names, laser_names, arrow_names, text_names, zone_names, ghost_names, cloud_names, flame_names, measurement_names, pen_names,
                              screen_text_names, callout_names;
        {
            std::lock_guard<std::mutex> lock(replay_names_mutex_);
            smoke_names = replay_names_.smokes;
            laser_names = replay_names_.lasers;
            arrow_names = replay_names_.arrows;
            text_names = replay_names_.texts;
            zone_names = replay_names_.zones;
            ghost_names = replay_names_.ghosts;
            cloud_names = replay_names_.clouds;
            flame_names = replay_names_.flames;
            measurement_names = replay_names_.measurements;
            pen_names = replay_names_.pens;
            screen_text_names = replay_names_.screen_texts;
            callout_names = replay_names_.callouts;
        }
        auto [smokes, lasers, arrows, texts, zones, ghosts, clouds, flames, measurements, pens, screen_texts, callouts] = _read_smokes(*replay_, index);
        auto set_layers = [this](const LAYER_ELEMENT& type, auto& elements) {
            for (auto& [name, element] : elements)
                element.layer = _replay_layer(type, name);
        };
        set_layers(LAYER_ELEMENT::ARROW, arrows);
        set_layers(LAYER_ELEMENT::TEXT, texts);
        set_layers(LAYER_ELEMENT::ZONE, zones);
        set_layers(LAYER_ELEMENT::GHOST, ghosts);
        set_layers(LAYER_ELEMENT::POINT_CLOUD, clouds);
        set_layers(LAYER_ELEMENT::MEASUREMENT, measurements);
        set_layers(LAYER_ELEMENT::SCREEN_TEXT, screen_texts);
        set_layers(LAYER_ELEMENT::CALLOUT, callouts);
        particles_.replace_smokes(smoke_names, smokes);
        particles_.replace_lasers(laser_names, lasers);
        particles_.replace_arrows(arrow_names, arrows);
        replay_arrows_.clear();
        for (const auto& [name, arrow] : arrows)
            replay_arrows_.push_back(name);
        particles_.replace_texts(text_names, texts);
        replay_texts_.clear();
        for (const auto& [name, text] : texts)
            replay_texts_.push_back(name);
        particles_.replace_zones(zone_names, zones);
        replay_zones_.clear();
        for (const auto& [name, zone] : zones)
            replay_zones_.push_back(name);
        particles_.replace_ghosts(ghost_names, ghosts);
        replay_ghosts_.clear();
        for (const auto& [name, ghost] : ghosts)
            replay_ghosts_.push_back(name);
        particles_.replace_clouds(cloud_names, clouds);
        replay_clouds_.clear();
        for (const auto& [name, cloud] : clouds)
            replay_clouds_[name] = -1;
        particles_.replace_flames(flame_names, flames);
        particles_.replace_measurements(measurement_names, measurements);
        particles_.replace_pens(pen_names, pens);
        particles_.replace_captions(CAPTION::SCREEN_TEXT, screen_text_names, screen_texts);
        particles_.replace_captions(CAPTION::CALLOUT, callout_names, callouts);
        replay_captions_.clear();
        for (const auto& [name, caption] : screen_texts)
            replay_captions_.emplace_back(CAPTION::SCREEN_TEXT, name);
        for (const auto& [name, caption] : callouts)
            replay_captions_.emplace_back(CAPTION::CALLOUT, name);
    }

    /**
     * @brief _apply_replay_vectors gives the arrows the vectors that they had after some steps, when _apply_replay_smokes() already
     *        put them. The caller must hold physics_mutex_.
     */
    void _apply_replay_vectors(const long& step)
    {
        const int index = replay_->vectors_index(step);
        if (index < 0 || index == replay_vectors_ || replay_smokes_ < 0
            || replay_->vectors_step(index) < replay_->smokes_step(replay_smokes_))
            return;
        replay_vectors_ = index;
        const std::vector<char> bytes = replay_->vectors(index);
        ByteReader r(bytes);
        for (const std::string& name : replay_arrows_)
        {
            if (r.left() < 3*sizeof(float))
                break;
            const auto v = r.value<std::array<float, 3>>();
            particles_.set_arrow(name, {v[0], v[1], v[2]});
        }
    }

    /**
     * @brief _apply_replay_words does the same with what the texts said.
     */
    void _apply_replay_words(const long& step)
    {
        const int index = replay_->texts_index(step);
        if (index < 0 || index == replay_words_ || replay_smokes_ < 0
            || replay_->texts_step(index) < replay_->smokes_step(replay_smokes_))
            return;
        replay_words_ = index;
        const std::vector<char> bytes = replay_->texts(index);
        ByteReader r(bytes);
        for (const std::string& name : replay_texts_)
        {
            if (r.at_end())
                break;
            particles_.set_text(name, r.text());
        }
        for (const auto& [type, name] : replay_captions_)
        {
            if (r.at_end())
                break;
            particles_.set_caption_text(type, name, r.text());
        }
    }

    /**
     * @brief _apply_replay_looks does the same with the sizes and the colors of the zones.
     */
    void _apply_replay_looks(const long& step)
    {
        const int index = replay_->zones_index(step);
        if (index < 0 || index == replay_looks_ || replay_smokes_ < 0
            || replay_->zones_step(index) < replay_->smokes_step(replay_smokes_))
            return;
        replay_looks_ = index;
        const std::vector<char> bytes = replay_->zones(index);
        ByteReader r(bytes);
        for (const std::string& name : replay_zones_)
        {
            if (r.at_end())
                break;
            particles_.set_zone_size(name, r.value<std::array<double, 3>>());
            particles_.set_zone_color(name, r.value<std::array<float, 4>>());
        }
    }

    /**
     * @brief _apply_replay_postures does the same with the joints, the poses and the colors of the ghosts.
     */
    void _apply_replay_postures(const long& step)
    {
        const int index = replay_->ghosts_index(step);
        if (index < 0 || index == replay_postures_ || replay_smokes_ < 0
            || replay_->ghosts_step(index) < replay_->smokes_step(replay_smokes_))
            return;
        replay_postures_ = index;
        const std::vector<char> bytes = replay_->ghosts(index);
        ByteReader r(bytes);
        for (const std::string& name : replay_ghosts_)
            particles_.change_ghost(name, [&r](Particles::Ghost& ghost) {
                if (r.at_end())
                    return false;
                ghost.rgba = r.value<std::array<float, 4>>();
                if (ghost.has_base)
                    for (double& v : ghost.base)
                        v = r.value<float>();
                for (auto& [joint, position] : ghost.joints)
                    position = r.value<float>();
                return true;
            });
    }

    /**
     * @brief _apply_replay_points does the same with the points of the clouds.
     */
    void _apply_replay_points(const long& step)
    {
        for (auto& [name, shown] : replay_clouds_)
            if (const int index = replay_->points_index(name, step); index >= 0 && index != shown)
            {
                shown = index;
                particles_.set_cloud_points(name, replay_->points(name, index));
            }
    }

    /**
     * @brief _apply_replay_inks draws what the pens drew until some steps, when _apply_replay_smokes() already put the pens. The caller
     *        must hold physics_mutex_.
     * @param all It draws everything again: the time jumped.
     */
    void _apply_replay_inks(const long& step, const bool& all)
    {
        const int last = replay_->inks_index(step);
        if (all)
        {
            replay_inks_ = -1;
            for (const auto& [name, pen] : particles_.pens())
                if (pen.replayed)
                    particles_.use_drawing(name, [](InkDrawing& drawing) { drawing.clear(); });
        }
        auto name_of_body = [this](const int& body) { return body < m_->nbody ? mj_id2name(m_, mjOBJ_BODY, body) : nullptr; };
        while (replay_inks_ < last)
        {
            ByteReader r(replay_->inks(++replay_inks_));
            while (!r.at_end())
            {
                const std::string name = r.text();
                const bool restarts = r.value<std::uint8_t>() != 0;
                const std::uint64_t size = r.value<std::uint64_t>();
                if (size > r.left()/sizeof(InkTouch))
                    throw std::runtime_error("The recording is damaged.");
                std::vector<InkTouch> touches(size);
                std::memcpy(static_cast<void*>(touches.data()), r.raw(size*sizeof(InkTouch)), size*sizeof(InkTouch));
                if (!_is_replayed(&ReplayNames::pens, name))
                    continue;
                particles_.use_drawing(name, [&](InkDrawing& drawing) {
                    if (restarts)
                        drawing.restore(touches, name_of_body);
                    else
                        for (const InkTouch& touch : touches)
                            drawing.touch(touch, touch.body >= 0 ? name_of_body(touch.body) : nullptr);
                });
            }
        }
    }

    // The smokes, the lasers, the arrows, the texts, the zones, the ghosts, the point clouds, the flames, the measurements and the pens of a recording
    static std::tuple<std::map<std::string, Particles::Smoke>, std::map<std::string, Particles::Laser>,
                      std::map<std::string, Particles::Arrow>, std::map<std::string, Particles::Text>,
                      std::map<std::string, Particles::Zone>, std::map<std::string, Particles::Ghost>,
                      std::map<std::string, Particles::Cloud>, std::map<std::string, Particles::Flame>,
                      std::map<std::string, Particles::Measurement>, std::map<std::string, Particles::Pen>,
                      std::map<std::string, Particles::Caption>, std::map<std::string, Particles::Caption>>
    _read_smokes(const StateRecording& recording, const int& index)
    {
        std::map<std::string, Particles::Smoke> smokes;
        std::map<std::string, Particles::Laser> lasers;
        std::map<std::string, Particles::Arrow> arrows;
        std::map<std::string, Particles::Text> texts;
        std::map<std::string, Particles::Zone> zones;
        std::map<std::string, Particles::Ghost> ghosts;
        std::map<std::string, Particles::Cloud> clouds;
        std::map<std::string, Particles::Flame> flames;
        std::map<std::string, Particles::Measurement> measurements;
        std::map<std::string, Particles::Pen> pens;
        std::map<std::string, Particles::Caption> screen_texts, callouts;
        if (index < 0)
            return {smokes, lasers, arrows, texts, zones, ghosts, clouds, flames, measurements, pens, screen_texts, callouts};
        const std::vector<char> bytes = recording.smokes(index);
        ByteReader r(bytes);
        for (std::uint64_t n = r.value<std::uint64_t>(); n > 0; n--)
        {
            Particles::Smoke& smoke = smokes[r.text()];
            smoke.source = static_cast<TRAIL_SOURCE>(r.value<std::int32_t>());
            smoke.source_name = r.text();
            for (float* v : {&smoke.intensity, &smoke.size, &smoke.duration, &smoke.rgb[0], &smoke.rgb[1], &smoke.rgb[2]})
                *v = r.value<float>();
            smoke.enabled = r.value<std::uint8_t>() != 0;
        }
        for (std::uint64_t n = r.at_end() ? 0 : r.value<std::uint64_t>(); n > 0; n--)
        {
            Particles::Laser& laser = lasers[r.text()];
            laser.source = static_cast<TRAIL_SOURCE>(r.value<std::int32_t>());
            laser.source_name = r.text();
            for (float* v : {&laser.intensity, &laser.rgb[0], &laser.rgb[1], &laser.rgb[2], &laser.width, &laser.range})
                *v = r.value<float>();
            laser.enabled = r.value<std::uint8_t>() != 0;
        }
        for (std::uint64_t n = r.at_end() ? 0 : r.value<std::uint64_t>(); n > 0; n--)
        {
            Particles::Arrow& arrow = arrows[r.text()];
            arrow.source = static_cast<TRAIL_SOURCE>(r.value<std::int32_t>());
            arrow.source_name = r.text();
            arrow.vector = r.value<std::array<double, 3>>();
            arrow.scale = r.value<float>();
            arrow.rgba = r.value<std::array<float, 4>>();
            arrow.width = r.value<float>();
            arrow.enabled = r.value<std::uint8_t>() != 0;
        }
        for (std::uint64_t n = r.at_end() ? 0 : r.value<std::uint64_t>(); n > 0; n--)
        {
            Particles::Text& text = texts[r.text()];
            text.source = static_cast<TRAIL_SOURCE>(r.value<std::int32_t>());
            text.source_name = r.text();
            text.text = r.text();
            text.offset = r.value<std::array<double, 3>>();
            text.size = r.value<float>();
            text.rgba = r.value<std::array<float, 4>>();
            text.enabled = r.value<std::uint8_t>() != 0;
        }
        for (std::uint64_t n = r.at_end() ? 0 : r.value<std::uint64_t>(); n > 0; n--)
        {
            Particles::Zone& zone = zones[r.text()];
            zone.source = static_cast<TRAIL_SOURCE>(r.value<std::int32_t>());
            zone.source_name = r.text();
            zone.shape = static_cast<ZONE>(r.value<std::int32_t>());
            zone.position = r.value<std::array<double, 3>>();
            zone.rotation = r.value<std::array<double, 4>>();
            zone.size = r.value<std::array<double, 3>>();
            zone.rgba = r.value<std::array<float, 4>>();
            const std::uint8_t flags = r.value<std::uint8_t>();
            zone.enabled = flags & 1;
            zone.listed = !(flags & 2);
        }
        for (std::uint64_t n = r.at_end() ? 0 : r.value<std::uint64_t>(); n > 0; n--)
        {
            Particles::Ghost& ghost = ghosts[r.text()];
            ghost.source = static_cast<TRAIL_SOURCE>(r.value<std::int32_t>());
            ghost.source_name = r.text();
            ghost.rgba = r.value<std::array<float, 4>>();
            ghost.has_base = r.value<std::uint8_t>() != 0;
            ghost.base = r.value<std::array<double, 7>>();
            for (std::uint64_t joints = r.value<std::uint64_t>(); joints > 0; joints--)
            {
                const std::string joint = r.text();
                ghost.joints[joint] = r.value<double>();
            }
            ghost.enabled = r.value<std::uint8_t>() != 0;
        }
        for (std::uint64_t n = r.at_end() ? 0 : r.value<std::uint64_t>(); n > 0; n--)
        {
            Particles::Cloud& cloud = clouds[r.text()];
            cloud.points = std::make_shared<PointData>();  // see _apply_replay_points()
            cloud.source = static_cast<TRAIL_SOURCE>(r.value<std::int32_t>());
            cloud.source_name = r.text();
            cloud.position = r.value<std::array<double, 3>>();
            cloud.rotation = r.value<std::array<double, 4>>();
            cloud.size = r.value<float>();
            cloud.rgba = r.value<std::array<float, 4>>();
            cloud.enabled = r.value<std::uint8_t>() != 0;
        }
        for (std::uint64_t n = r.at_end() ? 0 : r.value<std::uint64_t>(); n > 0; n--)
        {
            Particles::Flame& flame = flames[r.text()];
            flame.source = static_cast<TRAIL_SOURCE>(r.value<std::int32_t>());
            flame.source_name = r.text();
            flame.size = r.value<float>();
            flame.intensity = r.value<float>();
            flame.rgb = r.value<std::array<float, 3>>();
            flame.enabled = r.value<std::uint8_t>() != 0;
        }
        for (std::uint64_t n = r.at_end() ? 0 : r.value<std::uint64_t>(); n > 0; n--)
        {
            Particles::Measurement& measurement = measurements[r.text()];
            measurement.source_name = r.text();
            measurement.other_name = r.text();
            measurement.type = static_cast<MEASUREMENT>(r.value<std::int32_t>());
            measurement.rgba = r.value<std::array<float, 4>>();
            measurement.enabled = r.value<std::uint8_t>() != 0;
        }
        for (std::uint64_t n = r.at_end() ? 0 : r.value<std::uint64_t>(); n > 0; n--)
        {
            Particles::Pen& pen = pens[r.text()];
            pen.source = static_cast<TRAIL_SOURCE>(r.value<std::int32_t>());
            pen.source_name = r.text();
            pen.rgba = r.value<std::array<float, 4>>();
            pen.width = r.value<float>();
            pen.range = r.value<float>();
            pen.enabled = r.value<std::uint8_t>() != 0;
        }
        for (auto* captions : {&screen_texts, &callouts})
            for (std::uint64_t n = r.at_end() ? 0 : r.value<std::uint64_t>(); n > 0; n--)
            {
                Particles::Caption& caption = (*captions)[r.text()];
                caption.source = static_cast<TRAIL_SOURCE>(r.value<std::int32_t>());
                caption.source_name = r.text();
                caption.text = r.text();
                caption.position = r.value<std::array<float, 2>>();
                caption.size = r.value<float>();
                caption.rgba = r.value<std::array<float, 4>>();
                try
                {
                    caption.font = ScreenFont::from_id(r.text());
                }
                catch (const std::runtime_error&)
                {
                    // Its file is not in this computer: it has the default one
                }
                caption.with_children = r.value<std::uint8_t>() != 0;
                caption.enabled = r.value<std::uint8_t>() != 0;
            }
        for (auto& [name, caption] : callouts)
        {
            if (r.at_end())
                break;
            if (const int style = r.value<std::int32_t>(); style > 0 && style <= static_cast<int>(CALLOUT_STYLE::LABEL))
                caption.style = static_cast<CALLOUT_STYLE>(style);
            for (auto* color : {&caption.line_rgba, &caption.text_rgba})
            {
                const bool is_chosen = r.value<std::uint8_t>() != 0;
                const auto rgba = r.value<std::array<float, 4>>();
                if (is_chosen)
                    *color = rgba;
            }
        }
        for (auto& [name, measurement] : measurements)
        {
            if (r.at_end())
                break;
            measurement.scopes.from = r.value<std::uint8_t>() ? BODY_SCOPE::BODY : BODY_SCOPE::BRANCH;
            measurement.scopes.to = r.value<std::uint8_t>() ? BODY_SCOPE::BODY : BODY_SCOPE::BRANCH;
        }
        return {smokes, lasers, arrows, texts, zones, ghosts, clouds, flames, measurements, pens, screen_texts, callouts};
    }

    /**
     * @brief _record_burst adds some sparks or some confetti to the recording, if there is one.
     * @param values The numbers of the call, in order.
     */
    void _record_burst(const RecordedEvent::Type& type, const Particles::Vector& position, const Particles::Vector& direction,
                       const std::vector<double>& values)
    {
        const auto recorder = _state_recorder();
        if (!recorder)
            return;
        ByteWriter w;
        w.value(position);
        w.value(direction);
        for (const double& value : values)
            w.value(static_cast<float>(value));
        recorder->add_event(type, w.bytes.data(), w.bytes.size());
    }

    /**
     * @brief _apply_replay_events does what the program did after some steps. The caller must hold physics_mutex_.
     * @param with_messages False to go through the past again
     * @param age How many seconds before what will be shown: what vanished since then is not made
     */
    void _apply_replay_events(const long& step, const bool& with_messages, const double& age = 0)
    {
        for (const RecordedEvent* e : replay_->events(step))
        {
            ByteReader reader(e->bytes);
            switch (e->type)
            {
            case RecordedEvent::Type::CLEAR:
                signals_.clear();
                _clear_trails();
                particles_.clear(_replay_time(step));
                break;
            case RecordedEvent::Type::SPARKS:
            case RecordedEvent::Type::CONFETTI:
            {
                const bool sparks = e->type == RecordedEvent::Type::SPARKS;
                if (age < (sparks ? Particles::SPARKS_LAST : Particles::CONFETTI_LASTS))
                {
                    const auto position = reader.value<Particles::Vector>(), direction = reader.value<Particles::Vector>();
                    const float intensity = reader.value<float>(), speed = reader.value<float>();
                    if (sparks)
                        particles_.emit_sparks(position, direction, intensity, speed, _replay_time(step));
                    else
                        particles_.emit_confetti(position, direction, intensity, speed, reader.value<float>(), _replay_time(step));
                }
                break;
            }
            case RecordedEvent::Type::FRAMES:
                _set_replay_frames(e->bytes, true);
                break;
            case RecordedEvent::Type::PLOT:
            {
                const std::size_t id = static_cast<std::size_t>(reader.value<std::int32_t>());
                const double time = reader.value<double>();
                std::vector<double> values(reader.left() / sizeof(double));
                std::memcpy(values.data(), reader.raw(values.size() * sizeof(double)), values.size() * sizeof(double));
                if (signals_.is_enabled() && id < replay_->plots().size())
                    signals_.add(replay_->plots()[id], time, values.data(), values.size());
                break;
            }
            case RecordedEvent::Type::MESSAGE:
                if (with_messages)
                {
                    const MESSAGE type = static_cast<MESSAGE>(reader.value<std::int32_t>());
                    messages_.add(type, reader.text());
                }
                break;
            }
        }
    }

    void _set_replay_frames(const std::vector<char>& bytes, const bool& with_trails)
    {
        for (ByteReader reader(bytes); !reader.at_end();)
        {
            const std::string name = reader.text();
            Matrix<double, 8, 1> q;
            std::memcpy(q.data(), reader.raw(8 * sizeof(double)), 8 * sizeof(double));
            std::array<mjtNum, 3> p;
            {
                std::lock_guard<std::mutex> lock(reference_frames_mutex_);
                const auto it = reference_frames_.find(name);
                if (it == reference_frames_.end())
                    continue;
                it->second.set_pose(DQ(q));
                std::copy_n(it->second.pos, 3, p.begin());
            }
            if (with_trails)
                _update_frame_trails(name, p.data());
        }
    }

    /**
     * @brief _apply_replay_drawings puts what the program had drawn after some steps, if it is not there yet. The caller must
     *        hold physics_mutex_.
     */
    void _apply_replay_drawings(const long& step)
    {
        const int index = replay_->drawings_index(step);
        if (index == replay_drawings_)
            return;
        replay_drawings_ = index;
        const std::vector<char> bytes = index >= 0 ? replay_->drawings(index) : std::vector<char>(3 * sizeof(std::uint64_t), 0);
        ByteReader r(bytes);
        ReplayNames before;
        {
            std::lock_guard<std::mutex> lock(replay_names_mutex_);
            before = replay_names_;
        }
        ReplayNames now = before;
        now.frames.clear();
        now.trajectories.clear();
        {
            std::lock_guard<std::mutex> lock(reference_frames_mutex_);
            for (std::uint64_t n = r.value<std::uint64_t>(); n > 0; n--)
            {
                const std::string name = r.text();
                now.frames.insert(name);
                ReferenceFrame& frame = reference_frames_[name];
                frame.layer = _replay_layer(LAYER_ELEMENT::REFERENCE_FRAME, name);
                frame.axis_length = r.value<double>();
                frame.axis_width = r.value<double>();
                frame.opacity = r.value<float>();
                frame.show_label = r.value<std::uint8_t>() != 0;
            }
            for (const std::string& name : before.frames)
                if (!now.frames.count(name))
                    reference_frames_.erase(name);
        }
        {
            std::lock_guard<std::mutex> lock(trajectories_mutex_);
            for (std::uint64_t n = r.value<std::uint64_t>(); n > 0; n--)
            {
                const std::string name = r.text();
                now.trajectories.insert(name);
                Trajectory t;
                t.layer = _replay_layer(LAYER_ELEMENT::TRAJECTORY, name);
                t.rgba = r.value<std::array<float, 4>>();
                t.line_width = r.value<float>();
                t.hidden = r.value<std::uint8_t>() != 0;
                t.is_trail = r.value<std::uint8_t>() != 0;
                t.has_source = r.value<std::uint8_t>() != 0;
                t.source = static_cast<TRAIL_SOURCE>(r.value<std::int32_t>());
                t.source_name = r.text();
                t.max_points = static_cast<std::size_t>(r.value<std::uint64_t>());
                t.min_distance = r.value<double>();
                for (std::uint64_t points = r.value<std::uint64_t>(); points > 0; points--)
                    t.points.push_back(r.value<std::array<mjtNum, 3>>());
                if (t.has_source && t.source != TRAIL_SOURCE::REFERENCE_FRAME)
                {
                    t.source_id = mj_name2id(m_, t.source == TRAIL_SOURCE::BODY ? mjOBJ_BODY : mjOBJ_SITE, t.source_name.c_str());
                    t.has_source = t.source_id >= 0;
                }
                Trajectory& shown = trajectories_[name];
                if (before.trajectories.count(name) && shown.is_trail && t.is_trail && shown.source_name == t.source_name)
                {
                    t.points.swap(shown.points);  // it goes on
                    t.times.swap(shown.times);
                    t.travelled = shown.travelled;
                }
                shown = std::move(t);
            }
            for (const std::string& name : before.trajectories)
                if (!now.trajectories.count(name))
                    trajectories_.erase(name);
        }
        {
            std::lock_guard<std::mutex> lock(command_mutex_);
            harnesses_.clear();
            for (std::uint64_t n = r.value<std::uint64_t>(); n > 0; n--)
            {
                const std::string name = r.text();
                Harness h;
                h.body = mj_name2id(m_, mjOBJ_BODY, name.c_str());
                std::memcpy(h.anchor, r.raw(sizeof(h.anchor)), sizeof(h.anchor));
                std::memcpy(h.attachment, r.raw(sizeof(h.attachment)), sizeof(h.attachment));
                for (double* v : {&h.length, &h.stiffness, &h.damping, &h.swing_damping})
                    *v = r.value<double>();
                h.type = static_cast<HARNESS_TYPE>(r.value<std::int32_t>());
                h.enabled = r.value<std::uint8_t>() != 0;
                if (h.body > 0)
                    harnesses_[name] = h;
            }
        }
        while (!r.at_end())
        {
            const std::string name = r.text();
            const auto style = static_cast<TRAIL_STYLE>(r.value<std::int32_t>());
            const float radius = r.value<float>(), duration = r.value<float>();
            std::lock_guard<std::mutex> lock(trajectories_mutex_);
            if (const auto it = trajectories_.find(name); it != trajectories_.end() && radius > 0 && duration > 0)
            {
                it->second.style = style;
                it->second.radius = radius;
                it->second.duration = duration;
            }
        }
        std::lock_guard<std::mutex> lock(replay_names_mutex_);
        replay_names_ = std::move(now);
    }

    /**
     * @brief _show_replay jumps to the instant after some steps. The caller must hold physics_mutex_.
     * @param with_history Fill also the plots and the trails with the seconds before it. It takes some milliseconds.
     */
    void _show_replay(const long& step, const bool& with_history)
    {
        const MessageScope scope(messages_, true);
        _apply_replay_layers(step);
        _apply_replay_drawings(step);
        if (with_history)
            _replay_history(step);
        _apply_replay_smokes(step);
        _apply_replay_vectors(step);
        _apply_replay_words(step);
        _apply_replay_looks(step);
        _apply_replay_postures(step);
        _apply_replay_points(step);
        _apply_replay_inks(step, true);
        _finish_replay_layers();
        // The first state of a model is only in its own step: the previous one has another model
        const bool is_first = step == replay_->first_step(replay_model_);
        _apply_replay_row(d_, replay_->row(is_first ? step : step - 1));
        messages_.set_simulation_time(d_->time);
        if (!is_first)
            mj_step(m_, d_);
        else
            mj_forward(m_, d_);
        mju_zero(d_->xfrc_applied, 6 * m_->nbody);
        if (const std::vector<char>* frames = replay_->frames(step))
            _set_replay_frames(*frames, false);
        replay_step_ = step;
        if (with_history)
            _finish_step();
        _anchor_real_time();
        if (simulation_running_)
            _publish_state();
    }

    /**
     * @brief _replay_history empties the plots and the trails, and fills them with the last seconds before an instant, with
     *        fewer samples than the simulation. The caller must hold physics_mutex_.
     */
    void _replay_history(const long& step)
    {
        static constexpr double SECONDS = 10, MAX_TIME_US = 10000;
        last_replay_history_ = steady_clock::now();
        struct KeepDrawing
        {
            explicit KeepDrawing(Impl& i): impl(i) { set(impl._get_polylines()); }
            ~KeepDrawing() { set(std::nullopt); }
            void set(std::optional<std::vector<Polyline>> polylines)
            {
                std::lock_guard<std::mutex> lock(impl.trajectories_mutex_);
                impl.polylines_before_ = std::move(polylines);
            }
            Impl& impl;
        } keep_drawing(*this);
        std::map<std::string, Trajectory> wakes_before;
        {
            std::lock_guard<std::mutex> lock(trajectories_mutex_);
            for (const auto& [name, t] : trajectories_)
                if (t.style == TRAIL_STYLE::AIR)
                    wakes_before.emplace(name, t);
        }
        signals_.clear();
        _clear_trails();
        const long first = std::max(replay_->first_step(replay_model_), step - std::lround(SECONDS / replay_->timestep()));
        particles_.clear(_replay_time(first));
        _apply_replay_smokes(first);
        bool sampled = replay_has_particles_ || !particles_.smokes().empty();
        {
            std::lock_guard<std::mutex> lock(trajectories_mutex_);
            _for_each_trajectory([&](const Trajectory& t) { sampled = sampled || t.is_trail; });
        }
        sampled = sampled || (signals_.is_enabled() && !plot_sources_.empty());
        if (!sampled && (!signals_.is_enabled() || replay_->plots().empty()))
            return;
        const double samples = std::clamp(MAX_TIME_US / std::max(1.0, avg_computation_time_microseconds_.load()), 20.0, 300.0);
        // A third of the samples are in the last tenth of the time, for the trails of what moves fast
        const double span = static_cast<double>(step - first);
        const long recent = step - std::lround(0.1 * span);
        const long stride = std::max(1L, std::lround(1.35 * span / samples));
        const long recent_stride = std::max(1L, std::lround(0.3 * span / samples));
        // By trail: the step of its last point, and how many points it would have since the previous one with all the steps
        std::map<std::string, std::pair<long, std::vector<double>>> sampled_trails;
        for (long k = first; k <= step; k++)
        {
            trails_time_ = _replay_time(k);
            _apply_replay_smokes(k);
            _apply_replay_events(k, false, static_cast<double>(step - k) * replay_->timestep());
            if (!sampled || k == step || (step - k) % (k >= recent ? recent_stride : stride) != 0)
                continue;
            _apply_replay_row(replay_data_, replay_->row(k));
            mj_forward(m_, replay_data_);
            _step_particles(replay_data_, SECONDS);
            _sample_signals(replay_data_, replay_data_->time);
            std::lock_guard<std::mutex> lock(trajectories_mutex_);
            for (auto& [name, t] : trajectories_)
            {
                if (!t.has_source || t.source == TRAIL_SOURCE::REFERENCE_FRAME)
                    continue;
                const bool first_point = t.points.empty();
                const auto previous = first_point ? std::array<mjtNum, 3>{} : t.points.back();
                t.add_trail_point(_trail_position(t, replay_data_), replay_data_->time);
                if (!first_point && t.points.back() == previous)
                    continue;
                auto& [last_step, points] = sampled_trails[name];
                const double steps = static_cast<double>(k - last_step);
                const double distance_per_step = mju_dist3(previous.data(), t.points.back().data()) / std::max(1.0, steps);
                points.push_back(first_point ? 1 : steps / std::max(1.0, std::ceil(t.min_distance / distance_per_step)));
                last_step = k;
            }
        }
        // They are as long as those that grow step by step, although they have fewer points
        std::lock_guard<std::mutex> lock(trajectories_mutex_);
        for (const auto& [name, trail] : sampled_trails)
        {
            const auto search = trajectories_.find(name);
            if (search == trajectories_.end())
                continue;
            auto& points = search->second.points;
            const std::vector<double>& weights = trail.second;
            double total = 1;
            std::size_t kept = 0;
            while (kept < weights.size() && total <= static_cast<double>(search->second.max_points))
                total += weights[weights.size() - ++kept];
            while (points.size() > std::max<std::size_t>(1, kept))
                search->second.remove_first_point();
        }
        for (const auto& [name, before] : wakes_before)
            if (const auto search = trajectories_.find(name); search != trajectories_.end())
                _keep_rings(search->second, before);
        replay_history_time_ = steady_clock::now() - last_replay_history_;
    }

    // It is at the end, or at the beginning if it goes backwards
    bool _replay_ended() const
    {
        return replaying_ && (replay_speed_ > 0 ? replay_step_ >= replay_steps_ : replay_step_ == 0);
    }

    /**
     * @brief _set_replay_speed changes the speed from now on. The caller must hold physics_mutex_.
     */
    void _set_replay_speed(const double& speed)
    {
        const double previous_speed = replay_speed_.exchange(speed);
        if (!model_loaded_)
            return;
        const double anchor_step = anchor_replay_step_;
        const auto anchor_time = anchor_wall_time_;
        _anchor_real_time();
        // The part of a step already elapsed is kept: otherwise, a slow replay whose speed changes often does not advance
        if (replaying_ && simulation_running_)
        {
            const double step = anchor_replay_step_;
            const double elapsed_time = std::chrono::duration<double>(anchor_wall_time_ - anchor_time).count();
            anchor_replay_step_ = std::clamp(anchor_step + previous_speed * elapsed_time / replay_timestep_, step - 1, step + 1);
        }
    }

    void _set_replay_step(const long& step)
    {
        {
            std::lock_guard<std::mutex> lock(physics_mutex_);
            if (!replaying_)
                return;
            const long shown = std::clamp(step, 0L, replay_steps_.load());
            if (!_needs_other_model(shown, false))
            {
                replay_jump_ = -1;
                _show_replay(shown, true);
                return;
            }
        }
        _change_replay_model();
    }

    /**
     * @brief _replay_tick is _physics_tick() for a recording: it goes to the step of the wall-clock time, at the speed of
     *        set_replay_speed(), which can be negative.
     */
    void _replay_tick(const steady_clock::time_point& now)
    {
        try
        {
            const double speed = replay_speed_;
            const double timestep = replay_timestep_;
            const int max_steps = std::max(1, static_cast<int>(max_steps_per_tick_ * std::max(1.0, std::abs(speed))));
            auto target = [&]() {
                return anchor_replay_step_ + speed * std::chrono::duration<double>(now - anchor_wall_time_).count() / timestep;
            };
            if (speed < 0)
            {
                std::lock_guard<std::mutex> lock(physics_mutex_);
                const long step = std::max(0L, static_cast<long>(std::ceil(target())));
                if (!replaying_ || replay_jump_ >= 0 || step >= replay_step_ || _needs_other_model(step, false))
                    return;
                // Each jump computes one step, but the plots and the trails take longer
                const long steps = replay_step_ - step;
                const auto anchor_time = anchor_wall_time_;
                const double anchor_step = anchor_replay_step_;
                const auto history_period = std::clamp<steady_clock::duration>(4 * replay_history_time_, std::chrono::milliseconds(15),
                                                                               std::chrono::milliseconds(150));
                _show_replay(step, step == 0 || now - last_replay_history_ > history_period);
                anchor_wall_time_ = anchor_time;
                anchor_replay_step_ = anchor_step;
                rtf_window_simulated_ += static_cast<double>(steps) * timestep;
                return;
            }
            for (int steps = 0;; steps++)
            {
                std::lock_guard<std::mutex> lock(physics_mutex_);
                if (!replaying_ || replay_jump_ >= 0 || replay_step_ >= replay_steps_ || static_cast<double>(replay_step_ + 1) > target())
                    return;
                if (steps == max_steps)
                {
                    _anchor_real_time();  // the computer cannot keep up: as fast as possible
                    return;
                }
                _replay_step();
                _publish_state();
                rtf_window_simulated_ += timestep;
            }
        }
        catch (const std::exception& e)
        {
            // It cannot be read further
            std::lock_guard<std::mutex> lock(physics_mutex_);
            replay_steps_ = replay_step_.load();
            _report(MESSAGE::FAILURE, e.what());
        }
    }

    //----------------------------------------------------------------------------------------------
    // Access to the state, safe while the threads run
    //----------------------------------------------------------------------------------------------

    /**
     * @brief use_model lets a method be called from any thread, also while the main thread edits the scene or loads
     *        another one: the model is not replaced until the returned object is destroyed.
     *
     * The methods that replace the model must not call it (see ModelLock).
     * @throws std::runtime_error If no model is loaded
     */
    struct ModelUse
    {
        const ModelLock::Use use;
        explicit ModelUse(Impl& impl) : use(impl.model_lock_) { impl.interface_->_check_model(); }
    };
    [[nodiscard]] ModelUse use_model()
    {
        return ModelUse(*this);
    }

    /**
     * @brief read_state calls f with the data that the getters read: the snapshot while the
     *        physics thread runs, and d_ otherwise, each one under its lock. d_ needs it too: the
     *        viewer thread writes d_ when a body or a joint is moved in the GUI.
     */
    template<typename F>
    auto read_state(F&& f)
    {
        if (simulation_running_)
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            return f(static_cast<const mjData*>(snapshot_));
        }
        std::lock_guard<std::mutex> lock(physics_mutex_);
        return f(static_cast<const mjData*>(d_));
    }

    /// Throws an exception if it cannot be measured
    void _check_measurement(const Particles::Measurement& measurement)
    {
        read_state([&](const mjData* d) { return _get_measurement(d, measurement, "").distance; });
    }

    /**
     * @brief modify_state runs f, which writes d_ directly (teleports, resets), under the physics
     *        lock. While the physics thread runs, the snapshot is updated too, so that the getters
     *        see the change at once. It waits at most for the step in progress.
     */
    template<typename F>
    void modify_state(F&& f)
    {
        if (_ignore_in_replay())
            return;
        const MessageScope scope(messages_);
        std::lock_guard<std::mutex> lock(physics_mutex_);
        f();
        messages_.set_simulation_time(d_->time);
        _update_trails();
        if (simulation_running_)
            _publish_state();
    }

    /**
     * @brief command sets the controls of some actuators: in d_->ctrl, or in the command buffer
     *        while the physics thread runs, which applies them before its next step. They replace
     *        the motor commands of the actuators, if any. A step takes all of them or none: the lock is taken once.
     * @param values One for each actuator.
     */
    void command(const std::vector<int>& actuators, const VectorXd& values)
    {
        if (_ignore_in_replay())
            return;
        const bool is_running = simulation_running_;
        std::unique_lock<std::mutex> lock(physics_mutex_, std::defer_lock);
        if (!is_running)
            lock.lock();  // the viewer may be reading d_
        std::lock_guard<std::mutex> command_lock(command_mutex_);
        for (std::size_t i = 0; i < actuators.size(); i++)
        {
            const int a = actuators[i];
            if (is_running)
            {
                command_ctrl_[a] = values(static_cast<Eigen::Index>(i));
                command_pending_[a] = 1;
            }
            else
                d_->ctrl[a] = values(static_cast<Eigen::Index>(i));
            motor_command_active_[a] = 0;
        }
    }

    /**
     * @brief motor_command sets the motor commands of some actuators, which replace their controls
     *        from the next step on. A step takes all of them or none.
     */
    void motor_command(const std::vector<int>& actuators, const std::vector<MotorCommand>& commands)
    {
        if (_ignore_in_replay())
            return;
        std::lock_guard<std::mutex> lock(command_mutex_);
        for (std::size_t i = 0; i < actuators.size(); i++)
        {
            motor_commands_[actuators[i]] = commands[i];
            motor_command_active_[actuators[i]] = 1;
            command_pending_[actuators[i]] = 0;
        }
    }

    /**
     * @brief step_simulation steps once (synchronous mode).
     */
    void step_simulation()
    {
        if (!m_ || !d_)
            throw std::runtime_error("Model or data not initialized");
        if (simulation_running_)
            throw std::runtime_error("The simulation is running in real time (start_simulation()). "
                                     "Call stop_simulation() before stepping it with "
                                     "trigger_next_simulation_step().");
        std::unique_lock<std::mutex> plugins_lock;  // until the end of the step
        if (plugins_.has_before_step() && !replaying_)
        {
            plugins_lock = plugins_.lock_step(true);
            const MessageScope scope(messages_);
            plugins_.before_step(*interface_);
        }
        _change_replay_model();
        {
            std::lock_guard<std::mutex> lock(physics_mutex_);
            if (!replaying_)
                _step();
            else if (replay_step_ < replay_steps_ && replay_jump_ < 0)
                _replay_step();
        }
        _change_replay_model();
    }

    int _get_handle_from_map(const std::string& objectname)
    {
        std::lock_guard<std::mutex> lock(lookup_mutex_);
        auto search = handles_map_.find(objectname);
        // returns a tuple <bool, int>
        //If the handle is found in the map, returns <true, handle>.

        if (search != handles_map_.end())
        { // handle found in map
            return search->second;
        }
        else
        {
            // handle not found in map, get it from MuJoCo and update the map
            return get_object_handle(objectname);
        }
    }

    // The caller must hold lookup_mutex_
    int get_object_handle(const std::string& objectname)
    {
        int handle;
        auto error_msg =

            " \n"
            + std::string("The object \"")
            + objectname + std::string("\"")
                         + std::string(" does not exist in the XML model. \n");
        try
        {
            handle = mj_name2id(m_, mjOBJ_JOINT, objectname.c_str());
            //If the handle is not included in the map, then the map is updated.
            if (handle == -1)
                throw std::runtime_error(error_msg);
            handles_map_.try_emplace(objectname, handle);
        }
        catch(const std::runtime_error& e)
        {
            throw std::runtime_error(std::string(e.what()) + error_msg);
        }
        return handle;
    }

    /**
     * @brief _get_single_dof_joint_handle returns the handle of a hinge or slide joint.
     *
     * The joint methods read and write one value per joint, which is only meaningful for joints
     * with a single DoF. A free joint has 7 positions (x, y, z, qw, qx, qy, qz) and 6 velocities,
     * and a ball joint has 4 and 3, so reading one value of them would silently return a single
     * coordinate (e.g., the x position of a floating base).
     *
     * @throws std::invalid_argument if the joint is a free or ball joint.
     */
    int _get_single_dof_joint_handle(const std::string& jointname)
    {
        const int joint_id = _get_handle_from_map(jointname);
        const int joint_type = m_->jnt_type[joint_id];
        if (joint_type == mjJNT_FREE)
        {
            const char* bodyname = mj_id2name(m_, mjOBJ_BODY, m_->jnt_bodyid[joint_id]);
            throw std::invalid_argument("The joint \"" + jointname + "\" is a free joint (a floating base). "
                                        "Use get_base_pose(), set_base_pose(), get_base_twist() or "
                                        "set_base_twist() with the name of its body (\""
                                        + std::string(bodyname ? bodyname : "") + "\") instead.");
        }
        if (joint_type == mjJNT_BALL)
            throw std::invalid_argument("The joint \"" + jointname + "\" is a ball joint. The joint "
                                        "methods only support hinge and slide joints.");
        return joint_id;
    }

    /**
     * @brief _get_body_handle
     * @throws std::runtime_error if the body does not exist.
     */
    int _get_body_handle(const std::string& bodyname) const
    {
        const int body_id = mj_name2id(m_, mjOBJ_BODY, bodyname.c_str());
        if (body_id == -1)
            throw std::runtime_error("Body '" + bodyname + "' not found");
        return body_id;
    }

    /**
     * @brief _get_free_joint_handle returns the free joint of a floating base.
     * @param bodyname Name of the body that owns the free joint (e.g., "pelvis" or "trunk").
     *
     * Free joints are addressed by their body because they are often unnamed (<freejoint/>).
     * MuJoCo only accepts a free joint as the single joint of a child of the world body, so its
     * qpos is the pose of the body in the world.
     *
     * @throws std::runtime_error if the body does not exist or has no free joint.
     */
    int _get_free_joint_handle(const std::string& bodyname) const
    {
        const int body_id = _get_body_handle(bodyname);
        const int joint_id = m_->body_jntadr[body_id];
        if (m_->body_jntnum[body_id] != 1 || m_->jnt_type[joint_id] != mjJNT_FREE)
            throw std::runtime_error("Body '" + bodyname + "' is not a floating base (it has no free joint)");
        return joint_id;
    }

    /**
     * @brief _get_base_pose returns the pose of a floating base in the world.
     *
     * Read from qpos (the state that mj_step integrates), so it reflects the latest step.
     */
    DQ _get_base_pose(const mjData* d, const std::string& bodyname) const
    {
        const mjtNum* qpos = d->qpos + m_->jnt_qposadr[_get_free_joint_handle(bodyname)];
        // qpos of a free joint: position (x, y, z) followed by the quaternion (w, x, y, z)
        return pose_from_mujoco(qpos, qpos + 3);
    }

    /**
     * @brief _set_base_pose writes the pose of a floating base to qpos. The caller must run
     *        mj_forward() to update the derived quantities (body and site poses, etc.).
     */
    void _set_base_pose(const std::string& bodyname, const DQ& pose)
    {
        mjtNum* qpos = d_->qpos + m_->jnt_qposadr[_get_free_joint_handle(bodyname)];
        pose_to_mujoco(pose, qpos, qpos + 3);
    }

    /**
     * @brief _get_base_twist returns the twist of a floating base.
     * @param reference_frame WORLD_FRAME: xi = w + E_*(p_dot + cross(p, w)), with w and p_dot in
     *        the world frame (x_dot = 0.5*xi*x). BODY_FRAME: xi_body = w_body + E_*p_dot_body, the
     *        angular velocity and the velocity of the body origin in the body frame
     *        (x_dot = 0.5*x*xi_body), which equals Ad(conj(x), xi).
     *
     * The qvel of a free joint mixes frames: the first three values are the linear velocity of
     * the body origin in the WORLD frame, and the last three are the angular velocity in the BODY
     * frame.
     *
     * It was implemented with the operations of DQ Robotics, with x = _get_base_pose(), r = x.P(),
     * and p_dot and w_body the pure quaternions of qvel:
     *     BODY_FRAME:  return w_body + E_*(conj(r)*p_dot*r);
     *     WORLD_FRAME: const DQ w = r*w_body*conj(r);
     *                  return w + E_*(p_dot + cross(x.translation(), w));
     * Now the coefficients are computed directly, to be faster (see pose_from_mujoco()).
     */
    DQ _get_base_twist(const mjData* d, const std::string& bodyname, const REFERENCE_FRAME& reference_frame) const
    {
        const int joint_id = _get_free_joint_handle(bodyname);
        const mjtNum* qpos = d->qpos + m_->jnt_qposadr[joint_id];
        const mjtNum* p_dot = d->qvel + m_->jnt_dofadr[joint_id];  // world frame
        const mjtNum* w_body = p_dot + 3;                          // body frame
        mjtNum r[4];
        mju_copy4(r, qpos + 3);
        mju_normalize4(r);
        if (reference_frame == REFERENCE_FRAME::BODY_FRAME)
        {
            mjtNum r_conj[4], p_dot_body[3];
            mju_negQuat(r_conj, r);
            mju_rotVecQuat(p_dot_body, p_dot, r_conj);
            return DQ(0, w_body[0], w_body[1], w_body[2], 0, p_dot_body[0], p_dot_body[1], p_dot_body[2]);
        }
        mjtNum w[3], v[3];
        mju_rotVecQuat(w, w_body, r);
        mju_cross(v, qpos, w);  // cross(p, w)
        mju_addTo3(v, p_dot);
        return DQ(0, w[0], w[1], w[2], 0, v[0], v[1], v[2]);
    }

    /**
     * @brief _set_base_twist writes the twist of a floating base (see _get_base_twist()) to qvel.
     *        The caller must run mj_forward().
     *
     * It was implemented with the operations of DQ Robotics, with x = _get_base_pose() and r = x.P():
     *     BODY_FRAME:  p_dot = (r*twist.D()*conj(r)).vec3();
     *                  w_body = twist.P().vec3();
     *     WORLD_FRAME: const DQ w = twist.P();
     *                  p_dot = (twist.D() - cross(x.translation(), w)).vec3();
     *                  w_body = (conj(r)*w*r).vec3();
     * Now the values are computed directly, to be faster (see pose_to_mujoco()).
     */
    void _set_base_twist(const std::string& bodyname, const DQ& twist, const REFERENCE_FRAME& reference_frame)
    {
        const int joint_id = _get_free_joint_handle(bodyname);
        const mjtNum* qpos = d_->qpos + m_->jnt_qposadr[joint_id];
        mjtNum* p_dot = d_->qvel + m_->jnt_dofadr[joint_id];  // world frame
        mjtNum* w_body = p_dot + 3;                           // body frame
        const auto& q = twist.q;
        const mjtNum w[3] = {q(1), q(2), q(3)};
        const mjtNum v[3] = {q(5), q(6), q(7)};
        mjtNum r[4];
        mju_copy4(r, qpos + 3);
        mju_normalize4(r);
        if (reference_frame == REFERENCE_FRAME::BODY_FRAME)
        {
            mju_rotVecQuat(p_dot, v, r);  // body -> world
            mju_copy3(w_body, w);
        }
        else
        {
            mjtNum p_cross_w[3], r_conj[4];
            mju_cross(p_cross_w, qpos, w);
            mju_sub3(p_dot, v, p_cross_w);
            mju_negQuat(r_conj, r);
            mju_rotVecQuat(w_body, w, r_conj);  // world -> body
        }
    }

    /**
     * @brief _get_body_pose returns the pose of a body frame in the world.
     *
     * Read from d_->xpos and d_->xquat, which, like the site poses, are computed at the beginning
     * of mj_step(). After a step they therefore correspond to the state before that step.
     */
    DQ _get_body_pose(const mjData* d, const std::string& bodyname) const
    {
        const int body_id = _get_body_handle(bodyname);
        return pose_from_mujoco(d->xpos + 3 * body_id, d->xquat + 4 * body_id);
    }

    /**
     * @brief _set_body_pose moves a kinematic body (a mocap body): its pose is part of the state
     *        (mocap_pos and mocap_quat). The kinematics is updated, so that the body and site poses
     *        reflect the change at once. The caller must hold physics_mutex_.
     * @throws std::invalid_argument If the body is not a mocap body
     */
    void _set_body_pose(const std::string& bodyname, const DQ& pose)
    {
        const int body_id = _get_body_handle(bodyname);
        const int mocap_id = m_->body_mocapid[body_id];
        if (mocap_id < 0)
        {
            const bool is_free = m_->body_jntnum[body_id] == 1
                                 && m_->jnt_type[m_->body_jntadr[body_id]] == mjJNT_FREE;
            if (is_free)
                throw std::invalid_argument("The body \"" + bodyname + "\" is a FREE body (a floating base): "
                                            "move it with set_base_pose().");
            throw std::invalid_argument("The body \"" + bodyname + "\" is not KINEMATIC, so it cannot be moved. "
                                        "Add it with SceneBuilder::BODY::KINEMATIC (or mocap=\"true\" "
                                        "in the XML).");
        }
        pose_to_mujoco(pose, d_->mocap_pos + 3 * mocap_id, d_->mocap_quat + 4 * mocap_id);
        mj_kinematics(m_, d_);
        mj_comPos(m_, d_);  // the centers of mass
    }

    /**
     * @brief _get_floating_base_names returns the names of the bodies that have a free joint.
     *        Unnamed bodies are skipped, since they cannot be addressed by name.
     */
    std::vector<std::string> _get_floating_base_names() const
    {
        std::vector<std::string> names;
        for (int j = 0; j < m_->njnt; j++)
        {
            if (m_->jnt_type[j] != mjJNT_FREE)
                continue;
            const char* bodyname = mj_id2name(m_, mjOBJ_BODY, m_->jnt_bodyid[j]);
            if (bodyname)
                names.push_back(bodyname);
        }
        return names;
    }



    /**
     * @brief Get actuator handle from joint name
     * @param jointname Name of the joint
     * @return Actuator index in the range [0, m_->nu)
     * @throws std::runtime_error if joint has no actuator
     *
     * @note MuJoCo's actuator_trnid array stores the transmission target ID for each actuator
     *       (a joint, tendon, site or body ID, depending on actuator_trntype). For joint
     *       actuators, the mapping is: actuator_trnid[2*i] = joint_id for actuator i
     */
    int get_actuator_handle_from_joint(const std::string& jointname)
    {
        {
            std::lock_guard<std::mutex> lock(lookup_mutex_);
            auto search = actuator_map_.find(jointname);
            if (search != actuator_map_.end()) {
                return search->second;
            }
        }

        int joint_id = _get_handle_from_map(jointname);
        int actuator_id = -1;

        // Search for actuator associated with this joint
        for (int i = 0; i < m_->nu; i++) {
            const int trntype = m_->actuator_trntype[i];
            const bool acts_on_joint = (trntype == mjTRN_JOINT || trntype == mjTRN_JOINTINPARENT);
            if (acts_on_joint && m_->actuator_trnid[2 * i] == joint_id) {
                actuator_id = i;
                break;
            }
        }

        if (actuator_id == -1)
            throw std::runtime_error("Joint " + jointname + " does not have an actuator");

        std::lock_guard<std::mutex> lock(lookup_mutex_);
        actuator_map_.try_emplace(jointname, actuator_id);
        return actuator_id;
    }


    /**
     * @brief Get names of all joints in the model
     * @param only_single_dof If true, skip free and ball joints and unnamed joints
     * @return Vector of joint names
     *
     * Returns the names of all joints defined in the MuJoCo model.
     * The order of joint names corresponds to the joint indices in MuJoCo.
     */
    std::vector<std::string> _get_joint_names(const bool& only_single_dof) const
    {
        std::vector<std::string> names;
        names.reserve(m_->njnt);  // Pre-allocate memory for efficiency

        for (int i = 0; i < m_->njnt; i++)
        {
            // MuJoCo stores joint names in the 'names' array with offsets
            const char* joint_name = m_->names + m_->name_jntadr[i];
            if (only_single_dof)
            {
                const int joint_type = m_->jnt_type[i];
                if (joint_type == mjJNT_FREE || joint_type == mjJNT_BALL || joint_name[0] == '\0')
                    continue;
            }
            names.push_back(std::string(joint_name));
        }
        return names;
    }

    /**
     * @brief Set the position and orientation of a site in the simulation
     *
     * This function modifies the runtime pose of a site. Sites are kinematic markers
     * that do not participate in physics or collision detection, making them ideal
     * for tracking end-effector positions, defining reference frames, or visual debugging.
     *
     * MuJoCo recomputes d_->site_xpos and d_->site_xmat from the model (m_->site_pos,
     * m_->site_quat) on every mj_step(), so writing only to mjData would be overwritten
     * one step later. This method therefore:
     * - converts the desired world pose into the frame of the site's parent body and
     *   writes it to m_->site_pos / m_->site_quat, so it persists across steps
     * - also writes d_->site_xpos / d_->site_xmat so the change is visible immediately
     *
     * @param site_name The name of the site as defined in the MuJoCo XML file
     * @param pose The target pose as a Dual Quaternion (DQ) containing:
     *             - Translation: x, y, z position in world coordinates
     *             - Rotation: quaternion (w, x, y, z) orientation
     *
     * @throws std::runtime_error If site_name is not found in the model
     *
     * @note The pose is stored relative to the parent body. For sites in the worldbody
     *       (like test_frame) it stays fixed in the world until changed. For sites attached
     *       to a moving body, it follows that body after the next simulation step.
     *
     * @example
     *   DQ target_pose;  // Create a dual quaternion
     *   target_pose.set_translation(0.5, 0.2, 0.3);
     *   target_pose.set_rotation(1, 0, 0, 0);  // Identity quaternion
     *   _set_site_pose("test_frame", target_pose);
     */
    void _set_site_pose(const std::string& site_name, const DQ& pose)
    {
        int site_id = mj_name2id(m_, mjOBJ_SITE, site_name.c_str());
        if (site_id == -1)
            throw std::runtime_error("Site '" + site_name + "' not found");

        mjtNum p[3], r[4];
        pose_to_mujoco(pose, p, r);

        // Express the desired world pose in the frame of the parent body:
        // local = inverse(body_pose) * world_pose
        int body_id = m_->site_bodyid[site_id];
        mjtNum body_inv_pos[3], body_inv_quat[4];
        mju_negPose(body_inv_pos, body_inv_quat, d_->xpos + 3 * body_id, d_->xquat + 4 * body_id);
        mju_mulPose(m_->site_pos + 3 * site_id, m_->site_quat + 4 * site_id,
                    body_inv_pos, body_inv_quat, p, r);

        // Sites declared at the body origin are flagged by the compiler to copy the body frame
        // and ignore site_pos/site_quat. Force MuJoCo to use the values written above.
        m_->site_sameframe[site_id] = mjSAMEFRAME_NONE;

        // Update the runtime state so the new pose is visible before the next step
        mju_copy3(d_->site_xpos + 3 * site_id, p);
        mju_quat2Mat(d_->site_xmat + 9 * site_id, r);
    }



    /**
     * @brief Get the current position and orientation of a site from the simulation
     *
     * This function retrieves the runtime pose of a site directly from MuJoCo's
     * data structure. The returned pose reflects any modifications made by:
     * - Previous calls to _set_site_pose()
     * - Physics simulation (if site is attached to a moving body)
     * - Control system updates
     *
     * @param site_name The name of the site as defined in the MuJoCo XML file
     * @return DQ Dual quaternion containing the site's current pose:
     *         - Translation: world position (x, y, z)
     *         - Rotation: quaternion (w, x, y, z) orientation
     *
     * @throws std::runtime_error If site_name is not found in the model
     *
     * @note This function reads from the data structure, which always contains
     *       the most up-to-date simulation state.
     *
     *       <site name="test_frame" type="sphere" size="0.05" rgba="1 0 0 0.5" pos="0 0 0"/>
     *
     * @example
     *   // Get current end-effector pose for control
     *   DQ current_pose = _get_site_pose("test_frame");
     *   VectorXd pos = current_pose.translation().vec3();
     *   std::cout << "Site position: (" << pos(0) << ", " << pos(1) << ", " << pos(2) << ")" << std::endl;
     */
    DQ _get_site_pose(const mjData* d, const std::string& site_name)
    {
        // Get the site ID
        int site_id = mj_name2id(m_, mjOBJ_SITE, site_name.c_str());
        if (site_id == -1)
            throw std::runtime_error("Site '" + site_name + "' not found");

        // mjData stores site orientations only as rotation matrices (site_xmat, 9 values per site)
        mjtNum quat[4]; // w, x, y, z
        mju_mat2Quat(quat, d->site_xmat + 9 * site_id);
        // Note: Use site_xpos for sites (3 values per site), xpos is for bodies
        return pose_from_mujoco(d->site_xpos + 3 * site_id, quat);
    }


    /**
     * @brief _get_sensor_id returns the id of a sensor, by its name.
     */
    int _get_sensor_id(const std::string& sensorname, const std::string& function_name) const
    {
        const int id = mj_name2id(m_, mjOBJ_SENSOR, sensorname.c_str());
        if (id < 0)
            throw std::runtime_error(function_name + ". There is no sensor \"" + sensorname + "\" in the model.");
        return id;
    }

    /**
     * @brief _get_site_sensor_id returns the id of the sensor of a given type attached to a site
     *        (the typed sensor methods address sensors by their site, whatever their names).
     * @param what The kind of sensor, for the error message (e.g., "IMU (accelerometer)").
     */
    int _get_site_sensor_id(const std::string& sitename, const mjtSensor& type, const std::string& what,
                            const std::string& function_name) const
    {
        const int site_id = mj_name2id(m_, mjOBJ_SITE, sitename.c_str());
        if (site_id < 0)
            throw std::runtime_error(function_name + ". There is no site \"" + sitename + "\" in the model.");
        for (int s = 0; s < m_->nsensor; s++)
            if (m_->sensor_type[s] == type && m_->sensor_objtype[s] == mjOBJ_SITE && m_->sensor_objid[s] == site_id
                && m_->sensor_refid[s] < 0)  // in the world frame (a framequat can be relative to another frame)
                return s;
        throw std::runtime_error(function_name + ". The site \"" + sitename + "\" has no " + what + " sensor.");
    }

    const mjtNum* _sensor_data(const mjData* d, const int& sensor_id) const
    {
        return d->sensordata + m_->sensor_adr[sensor_id];
    }

    /**
     * @brief _get_joint_position
     * @param jointname Name of the joint to query
     * @return Current joint position in radians (revolute) or meters (prismatic)
     *
     * Returns the actual joint position from the simulation state (d_->qpos).
     * This reflects the current physical position after dynamics have been applied.
     */
    double _get_joint_position(const mjData* d, const std::string& jointname)
    {
        int qpos_adr = m_->jnt_qposadr[_get_single_dof_joint_handle(jointname)];
        return d->qpos[qpos_adr];
    }


    /**
     * @brief _get_joint_velocity
     * @param jointname Name of the joint to query
     * @return Current joint velocity in rad/s (revolute) or m/s (prismatic)
     *
     * Returns the actual joint velocity from the simulation state (d_->qvel).
     * This is used by MuJoCo's controllers for damping calculations.
     */
    double _get_joint_velocity(const mjData* d, const std::string& jointname)
    {
        int qvel_adr = m_->jnt_dofadr[_get_single_dof_joint_handle(jointname)];
        return d->qvel[qvel_adr];
    }



    /**
     * @brief _actuators_of finds the actuators of some joints.
     * @throws std::runtime_error if a joint does not exist, or has no actuator.
     */
    std::vector<int> _actuators_of(const std::vector<std::string>& jointnames)
    {
        std::vector<int> actuators;
        actuators.reserve(jointnames.size());
        for (const std::string& name : jointnames)
            actuators.push_back(get_actuator_handle_from_joint(name));
        return actuators;
    }

    Simulator::JOINT_ACTUATOR _get_joint_actuator(const std::string& jointname)
    {
        using JOINT_ACTUATOR = Simulator::JOINT_ACTUATOR;
        const int joint = _get_single_dof_joint_handle(jointname);
        int a = 0;
        while (a < m_->nu && !((m_->actuator_trntype[a] == mjTRN_JOINT || m_->actuator_trntype[a] == mjTRN_JOINTINPARENT)
                               && m_->actuator_trnid[2*a] == joint))
            a++;
        if (a == m_->nu)
            return JOINT_ACTUATOR::NONE;
        if (const int plugin = m_->actuator_plugin[a]; plugin >= 0)
        {
            const mjpPlugin* type = mjp_getPluginAtSlot(m_->plugin[plugin]);
            return type && std::string(type->name) == "mujoco.pid" ? JOINT_ACTUATOR::POSITION : JOINT_ACTUATOR::OTHER;
        }
        const int dynamics = m_->actuator_dyntype[a], bias_type = m_->actuator_biastype[a];
        if (m_->actuator_gaintype[a] != mjGAIN_FIXED || (bias_type != mjBIAS_NONE && bias_type != mjBIAS_AFFINE)
            || (dynamics != mjDYN_NONE && dynamics != mjDYN_INTEGRATOR && dynamics != mjDYN_FILTER && dynamics != mjDYN_FILTEREXACT))
            return JOINT_ACTUATOR::OTHER;
        const mjtNum* bias = m_->actuator_biasprm + mjNBIAS*a;
        const bool has_position = bias_type == mjBIAS_AFFINE && bias[1] != 0, has_velocity = bias_type == mjBIAS_AFFINE && bias[2] != 0;
        if (dynamics == mjDYN_INTEGRATOR)  // it integrates the command: <intvelocity>
            return has_position ? JOINT_ACTUATOR::VELOCITY : JOINT_ACTUATOR::OTHER;
        return has_position ? JOINT_ACTUATOR::POSITION : has_velocity ? JOINT_ACTUATOR::VELOCITY : JOINT_ACTUATOR::FORCE;
    }

    /**
     * @brief _motors_of finds the actuators of some joints, which must be motors.
     * @throws std::invalid_argument if an actuator is not a motor (it has its own feedback, as
     *         a position or velocity actuator).
     */
    std::vector<int> _motors_of(const std::vector<std::string>& jointnames)
    {
        for (const std::string& name : jointnames)
            _get_single_dof_joint_handle(name);
        const std::vector<int> actuators = _actuators_of(jointnames);
        for (std::size_t i = 0; i < actuators.size(); i++)
            if (m_->actuator_biastype[actuators[i]] != mjBIAS_NONE || m_->actuator_plugin[actuators[i]] >= 0)
                throw std::invalid_argument("The actuator of the joint \"" + jointnames[i] + "\" is not a motor. "
                                            "The motor commands need a <motor> actuator.");
        return actuators;
    }

    /**
     * @brief _get_joint_force
     * @param jointname Name of the joint to query
     * @return Applied force/torque in Newtons (for prismatic joints) or Newton-meters (for revolute joints)
     *
     * Returns the actual force/torque currently being applied to the joint by the actuator.
     * This value is computed by MuJoCo's actuator controller during mj_step() and stored
     * in d_->qfrc_actuator.
     *
     * For different actuator types, this represents:
     *   - Position actuator: The torque computed by the PD controller
     *     torque = kp * (target_position - actual_position) - kv * actual_velocity
     *
     *   - Velocity actuator: The torque computed by the velocity controller
     *     torque = kv * (target_velocity - actual_velocity)
     *
     *   - Torque actuator: The directly commanded torque
     *     torque = target_force (clamped to ctrlrange if specified)
     *
     * This value represents the actual effort being applied to the joint and can be used for:
     *   - Monitoring actuator saturation
     *   - Implementing torque limits or safety checks
     *   - Feedforward control compensation
     *   - Analyzing control performance
     *
     *
     *   MuJoCo provides several force arrays in mjData:
     *
     * - d_->qfrc_actuator: Forces/torques generated by actuators (what this method returns)
     * - d_->qfrc_passive: Forces from passive elements (springs, dampers)
     * - d_->qfrc_constraint: Constraint forces (contacts, joints limits)
     * - d_->qfrc_inertia: Inertia forces
     * - d_->qfrc_applied: Externally applied forces
     *
     * The total force on a joint is the sum of all these components.
     * For most control applications, qfrc_actuator is the value of interest
     * as it represents the controlled effort.
     *
     *
     * @note The force/torque value is positive in the positive joint direction
     * @note This reflects the actual applied force after any limits (ctrlrange, actuator limits)
     * @see set_joint_target_forces() for commanding torques directly
     * @see set_joint_target_positions() for position-based control that generates torques
     * @see set_joint_target_velocities() for velocity-based control that generates torques
     */
    double _get_joint_force(const mjData* d, const std::string& jointname)
    {
        int dof_adr = m_->jnt_dofadr[_get_single_dof_joint_handle(jointname)];
        // qfrc_actuator (size nv) contains the forces generated by actuators, indexed by DoF
        return d->qfrc_actuator[dof_adr];
    }


};
///------------------------------------------------------------------------------------------------

namespace
{
/**
 * @brief check_vector_size throws if the vector does not have one value per joint name.
 */
void check_vector_size(const std::vector<std::string>& jointnames, const VectorXd& values,
                       const std::string& function_name)
{
    if (static_cast<std::size_t>(values.size()) != jointnames.size())
        throw std::invalid_argument("Bad call in Simulator::" + function_name
                                    + ". Expected a vector of size " + std::to_string(jointnames.size())
                                    + " (one value per joint name), but got a vector of size "
                                    + std::to_string(values.size()) + ".");
}

// One value for each joint, and all of them finite: MuJoCo ignores the commands of all the actuators in a step if one of them is not
void check_joint_values(const std::vector<std::string>& jointnames, const VectorXd& values, const std::string& function_name)
{
    check_vector_size(jointnames, values, function_name);
    for (std::size_t i = 0; i < jointnames.size(); i++)
        if (const double value = values(static_cast<Eigen::Index>(i)); !std::isfinite(value))
            throw std::invalid_argument("Bad call in Simulator::" + function_name + ". The value of the joint \"" + jointnames[i]
                                        + "\" is not finite (" + std::to_string(value) + ").");
}
}

/// @endcond

Simulator::Simulator(const DISPLAY& display,
                     const std::string& window_title,
                     const int& window_width,
                     const int& window_height)
{
    impl_ = std::make_unique<Simulator::Impl>(display, window_title, window_width, window_height);
    impl_->interface_ = this;
}

// Defined here, where Impl is a complete type (required by std::unique_ptr<Impl>)
Simulator::~Simulator()
{
    const MessageScope scope(impl_->messages_);
    impl_->plugins_.remove_all(*this);  // while they can use it
}

void Simulator::_check_model() const
{
    if (!impl_->model_loaded_)
        throw std::runtime_error("Undefined xml model. You must load the model first");
}



/**
 * @brief Load a model from an MJCF (XML) file, and open the window (in WINDOW mode)
 * @param xml_model Path of the XML file.
 *
 * It can be called again to switch models. It stops the real-time simulation, if it is running. The other threads that
 * read or command the robots wait for the new model, where they may not find their joints.
 *
 * @throws std::invalid_argument If the path is empty
 * @throws std::runtime_error If MuJoCo fails to load the model (the message includes MuJoCo's error)
 */
void Simulator::load_model(const std::string &xml_model)
{
    impl_->plugins_.check_model_can_change("load_model");
    impl_->load_model(xml_model);
    impl_->file_history_.add_recent(xml_model);
}

/**
 * @brief Load a model held in memory
 * @param model XML text and the files it refers to (meshes, textures, `<include>` files).
 *
 * Works like load_model(const std::string&), but no file is read from disk: the XML and the
 * assets are given to MuJoCo through a virtual file system. Use it with the models of the
 * robots library (e.g., GenericQuadrupedRobot::description().model) or with models built at runtime.
 *
 * @throws std::invalid_argument If the name or the XML is empty, or an asset has the name of the model
 * @throws std::runtime_error If MuJoCo fails to load the model (the message includes MuJoCo's
 *         error, e.g., a missing asset)
 */
void Simulator::load_model(const Model& model)
{
    impl_->plugins_.check_model_can_change("load_model");
    impl_->load_model(model);
}



/**
 * @brief Advance the simulation by one timestep (stepped simulation)
 *
 * Calls MuJoCo's mj_step() once: the simulation time advances by the timestep of the model
 * (`<option timestep="..."/>`, 0.002 s by default), and the getters then read the state after the
 * step. The commands (set_joint_target_*) written before the call are applied in it. It does not
 * wait: to run in real time, end each cycle with wait_for_next_cycle(), whose period is the timestep
 * unless set_control_period() changes it; otherwise the simulation runs as fast as the computer allows. The viewer thread draws the window meanwhile.
 * @code
 * while (!sim.should_close_window())
 * {
 *     sim.set_joint_target_positions(joints, controller(sim.get_joint_positions(joints)));
 *     sim.trigger_next_simulation_step();
 *     sim.wait_for_next_cycle();  // in real time
 * }
 * @endcode
 *
 * Use it for deterministic experiments and per-step control; start_simulation() runs the
 * simulation in real time instead. The program is then the clock of the simulation: the GUI (see
 * set_gui_enabled()) does not play or step it, until the program calls start_simulation().
 *
 * @throws std::runtime_error If no model is loaded, or the simulation runs in real time
 *         (start_simulation(); call stop_simulation() first)
 */
void Simulator::trigger_next_simulation_step()
{
    _check_model();
    impl_->plugins_.check_model_can_change("trigger_next_simulation_step");
    impl_->step_simulation();
    impl_->stepped_by_program_ = true;
}

/**
 * @brief Simulation time
 * @return The time of the last step, in seconds.
 * @throws std::runtime_error If no model is loaded
 */
double Simulator::get_simulation_time() const
{
    const auto model = impl_->use_model();
    return impl_->read_state([](const mjData* d) { return d->time; });
}

/**
 * @brief Set the period of the loop of the program, i.e., how often wait_for_next_cycle() returns
 * @param period In seconds, e.g., 0.002 for a control loop at 500 Hz. Until it is set, it is the timestep of the model, also if it changes.
 *
 * It is not the timestep of the simulation (see set_timestep()): while the simulation runs in real time, the loop can be slower or faster
 * than it, as that of a real robot. It can be called at any moment, also before load_model(), and the next call of wait_for_next_cycle() uses it.
 *
 * @throws std::invalid_argument If it is not between 1e-6 s and 3600 s
 */
void Simulator::set_control_period(const double& period)
{
    if (!(period >= 1e-6 && period <= 3600))
        throw std::invalid_argument(error_msg_layout_ + "set_control_period. The period must be between 1e-6 s and 3600 s.");
    impl_->control_period_ = period;
}

/**
 * @brief The period of the loop of the program, in seconds (see set_control_period())
 * @throws std::runtime_error If it was not set and no model is loaded
 */
double Simulator::get_control_period() const
{
    const double period = impl_->control_period_;
    return period > 0 ? period : get_timestep();
}

/**
 * @brief Wait until the next cycle of the loop of the program. Call it once, at the end of each cycle
 *
 * The cycles start every set_control_period() seconds: it waits for what is left of the period after the computations of the cycle, so they
 * do not make the loop slower, and the delays do not add up. If a cycle takes longer than the period, it is not recovered: the next one
 * starts at the next multiple of the period.
 * @code
 * sim.start_simulation();
 * sim.set_control_period(0.002);  // 500 Hz
 * while (!sim.should_close_window())
 * {
 *     sim.set_joint_target_positions(joints, controller(sim.get_joint_positions(joints)));
 *     sim.wait_for_next_cycle();
 * }
 * sim.stop_simulation();
 * @endcode
 *
 * The first call waits for a whole period, and so does the one after start_simulation() or after a change of the period. It is the time of
 * the clock, not that of the simulation: the loop goes on while the simulation is paused. It works in HEADLESS mode too.
 *
 * Call it from one thread, that of the loop, which can be other than the main one. It does not process the window events: see should_close_window().
 *
 * @throws std::runtime_error If no model is loaded and the period was not set, or from Plugin::before_step()
 */
void Simulator::wait_for_next_cycle()
{
    impl_->plugins_.check_not_in_before_step("wait_for_next_cycle");
    const double period = get_control_period();
    const bool is_new = !impl_->control_clock_ || period != impl_->control_clock_period_;
    if (is_new)
    {
        impl_->control_clock_ = std::make_unique<marinholab::sas::core::Clock>(period, false);
        impl_->control_clock_period_ = period;
    }
    if (impl_->restart_control_clock_.exchange(false) || is_new)
        impl_->control_clock_->init();
    impl_->control_clock_->update_and_sleep();
}

/**
 * @brief Set the numerical integrator, which computes the velocities and the positions after each step
 * @param integrator IMPLICITFAST, the default of SceneBuilder, is stable with stiff actuators, damping and contacts: it
 *        is the best one for robots. RK4 computes the forces four times per step: it is slower, but much more accurate for smooth
 *        motions without contacts, e.g., it keeps the energy and the angular momentum of a body that turns freely in space.
 *        The models of files that do not have one use EULER, the default of MuJoCo.
 *
 * It takes effect in the next step, also while the simulation runs in real time. It is part of the model: it is kept by
 * edit_scene() and written by save_model(). Another model has its own.
 *
 * @code
 * sim.set_integrator(SceneBuilder::INTEGRATOR::RK4);
 * @endcode
 *
 * @throws std::runtime_error If no model is loaded
 */
void Simulator::set_integrator(const SceneBuilder::INTEGRATOR& integrator)
{
    _check_model();
    impl_->plugins_.check_model_can_change("set_integrator");
    impl_->_set_integrator(integrator);
}

/**
 * @brief The numerical integrator of the model (see set_integrator())
 * @throws std::runtime_error If no model is loaded
 */
SceneBuilder::INTEGRATOR Simulator::get_integrator() const
{
    const auto model = impl_->use_model();
    std::lock_guard<std::mutex> lock(impl_->physics_mutex_);
    return impl_->_integrator();
}

/**
 * @brief Set the timestep, the simulated time of each step
 * @param timestep In seconds (default of SceneBuilder and of MuJoCo: 0.002). With a smaller one, the simulation is more accurate and
 *        more stable, but needs more steps for the same time: if the computer cannot keep up, get_real_time_factor() is below 1.
 *
 * It takes effect in the next step. If the simulation runs in real time, it stops for an instant and continues with the new one.
 * It is part of the model, as the integrator (see set_integrator()).
 *
 * All the steps of a recording have the same timestep: start_state_recording() ends, with a warning, if it changes.
 *
 * @code
 * sim.set_timestep(0.001);
 * @endcode
 *
 * @throws std::invalid_argument If it is not positive
 * @throws std::runtime_error If no model is loaded, or if a recording is being replayed
 */
void Simulator::set_timestep(const double& timestep)
{
    _check_model();
    impl_->plugins_.check_model_can_change("set_timestep");
    if (!std::isfinite(timestep) || timestep <= 0)
        throw std::invalid_argument(error_msg_layout_ + "set_timestep. The timestep must be positive.");
    impl_->_set_timestep(timestep);
}

/**
 * @brief The timestep of the model, in seconds (see set_timestep())
 * @throws std::runtime_error If no model is loaded
 */
double Simulator::get_timestep() const
{
    const auto model = impl_->use_model();
    std::lock_guard<std::mutex> lock(impl_->physics_mutex_);
    return impl_->m_->opt.timestep;
}

/**
 * @brief Start the simulation in real time
 *
 * A physics thread steps the simulation so that the simulation time follows the wall-clock time,
 * like a real robot (and like CoppeliaSim in its default mode). The program does not step it:
 * it reads the state and sends commands at its own rate, e.g.,
 * @code
 * sim.start_simulation();
 * sim.set_control_period(0.002);  // 500 Hz
 * while (!sim.should_close_window())
 * {
 *     VectorXd q = sim.get_joint_positions(joints);
 *     sim.set_joint_target_positions(joints, controller(q));
 *     sim.wait_for_next_cycle();
 * }
 * sim.stop_simulation();
 * @endcode
 *
 * While it runs:
 * - The getters read the state published after the last step, so they never wait for a step.
 * - The set_joint_target_* commands are applied before the next step.
 * - Teleports (set_joint_positions(), set_base_pose(), reset_simulation(), ...) wait for the step
 *   in progress, if any, and take effect at once.
 * - trigger_next_simulation_step() throws: stop the simulation to step it by hand.
 *
 * If the computer cannot keep up, the simulation runs as fast as it can (see
 * get_real_time_factor()). Calling it while the simulation runs does nothing.
 *
 * @throws std::runtime_error If no model is loaded
 */
void Simulator::start_simulation()
{
    _check_model();
    impl_->plugins_.check_not_in_before_step("start_simulation");
    impl_->_start_simulation();
    impl_->stepped_by_program_ = false;  // the GUI can pause and play it again
    impl_->restart_control_clock_ = true;  // a new loop
    impl_->stopped_by_program_ = false;
}

/**
 * @brief Stop the real-time simulation started by start_simulation()
 *
 * The state is kept: the simulation can be started again, stepped with
 * trigger_next_simulation_step(), or reset. Calling it when the simulation is not running does
 * nothing. load_model() and the destructor also stop it. In the function of run(), it ends the loop.
 */
void Simulator::stop_simulation()
{
    impl_->plugins_.check_not_in_before_step("stop_simulation");
    impl_->_stop_simulation();
    impl_->stopped_by_program_ = true;
}

/**
 * @brief Run the simulation in real time, and call a function at a frequency, until the window is closed
 * @param frequency_hz How many times per second the function is called, e.g., 500: in Hz, and not a period in seconds as in set_control_period()
 * @param callback Each cycle of the loop: read the state of the robots and command them
 *
 * @code
 * sim.load_model(robot.model);
 * sim.run(500, [&]()
 * {
 *     sim.set_joint_target_positions(joints, controller(sim.get_joint_positions(joints)));
 * });
 * @endcode
 *
 * It is the same as this loop, which a program can write instead to do something else in it:
 * @code
 * sim.start_simulation();
 * sim.set_control_period(1.0/500);
 * while (!sim.should_close_window())
 * {
 *     callback();
 *     sim.wait_for_next_cycle();
 * }
 * sim.stop_simulation();
 * @endcode
 *
 * The window also responds to the mouse and the keyboard once per cycle: for what is done only now and then, e.g., once per second, count the
 * cycles instead of giving a low frequency.
 *
 * It returns when the window is closed, or when the function calls stop_simulation(), which ends the loop after that cycle. In HEADLESS mode, there
 * is no window to close, so this is the only way to end it, besides an exception. The pause of the GUI does not end it: the function is still called.
 *
 * It stops the simulation at the end, also if the function throws an exception, which the program then receives. If the simulation was already running, it goes on,
 * unless the function stopped it. Call it from the main thread, since it processes the events of the window.
 *
 * @throws std::invalid_argument If the frequency is not between 1 Hz and 1e6 Hz, or if there is no function
 * @throws std::runtime_error If no model is loaded, if it is called in the function of another run(), or from a plugin
 */
void Simulator::run(const double& frequency_hz, const std::function<void()>& callback)
{
    const std::string function_name = error_msg_layout_ + "run";
    if (!(frequency_hz >= 1 && frequency_hz <= 1e6))
        throw std::invalid_argument(function_name + ". The frequency must be between 1 Hz and 1e6 Hz, e.g., 500. It is not a period in seconds.");
    if (!callback)
        throw std::invalid_argument(function_name + ". There is no function to call.");
    _check_model();
    if (impl_->plugins_.is_in_a_call())
        throw std::runtime_error(function_name + ". A plugin cannot call it, since it does not return until the window is closed.");
    if (impl_->in_run_)
        throw std::runtime_error(function_name + ". It is already running: it cannot be called in its own function.");

    const bool was_running = is_simulation_running();
    set_control_period(1 / frequency_hz);
    start_simulation();
    auto finish = [&]() {
        impl_->in_run_ = false;
        if (!was_running)
            stop_simulation();
    };
    impl_->in_run_ = true;
    try
    {
        while (!should_close_window() && !impl_->stopped_by_program_)
        {
            callback();
            if (!impl_->stopped_by_program_)
                wait_for_next_cycle();
        }
    }
    catch (...)
    {
        finish();
        throw;
    }
    finish();
}

/**
 * @brief Whether the simulation runs in real time (between start_simulation() and stop_simulation())
 */
bool Simulator::is_simulation_running() const
{
    return impl_->simulation_running_;
}

/**
 * @brief Simulated time per wall-clock time, measured over the last 0.5 s
 * @return About 1 while the simulation keeps real time, less if the computer cannot keep up, and
 *         0 when the simulation is not running (or during its first 0.5 s).
 */
double Simulator::get_real_time_factor() const
{
    return impl_->real_time_factor_;
}

/**
 * @brief Check whether the user asked to close the window
 * @return true if the window was closed. Always false in HEADLESS mode.
 *
 * It also processes the window events (mouse, resize, close), which GLFW only allows in the main
 * thread, so call it regularly from the main thread, e.g., as the condition of the main loop.
 * Otherwise the window keeps being drawn but does not respond.
 *
 * It updates the plugins too (see add_plugin()), also in HEADLESS mode.
 */
bool Simulator::should_close_window() const
{
    _check_model();
    // A plugin that calls it only asks: what the window does could change the model again
    if (!impl_->plugins_.is_in_a_call())
    {
        if (impl_->restore_cut_objects_)
            impl_->_restore_cut_objects();
        impl_->_change_replay_model();
        impl_->poll_events();
        const MessageScope scope(impl_->messages_);
        impl_->plugins_.update(*impl_->interface_);
    }
    return impl_->window_ && glfwWindowShouldClose(impl_->window_);
}

/**
 * @brief Maximize the window, or give it its previous size back, as the button of its title bar
 * @param flag true to maximize it.
 *
 * Call it before load_model(), which opens the window, to open it maximized: by default it is not. Call it from the main thread. The
 * program mujoco_stage_editor calls it. It has no effect in HEADLESS mode, nor if the desktop does not maximize windows.
 */
void Simulator::set_window_maximized(const bool& flag)
{
    impl_->starts_maximized_ = flag;
    if (!impl_->window_)
        return;
    if (flag)
        glfwMaximizeWindow(impl_->window_);
    else
        glfwRestoreWindow(impl_->window_);
}

/**
 * @brief Close the window, as its close button: should_close_window() is true from then on, so the main loop of the program ends
 *
 * If the GUI is an editor (see set_editor_enabled()) and the model has changes that are not saved, the window asks first.
 * Call it from the main thread. It has no effect in HEADLESS mode.
 */
void Simulator::close_window()
{
    if (!impl_->window_)
        return;
    glfwSetWindowShouldClose(impl_->window_, GLFW_TRUE);
    if (impl_->gui_)
        impl_->_update_document();
}

/**
 * @brief Chooses how the window draws the scene, as the buttons in the top-right corner of its 3D view.
 * @param mode See VIEW_MODE. It is NORMAL by default.
 *
 * Example usage:
 * @code
 * sim.set_view_mode(Simulator::VIEW_MODE::COLLISION);  // what the physics sees
 * @endcode
 *
 * DYNAMIC also shows the centers of mass and the support polygons of the robots, and hides them again when it ends, unless they
 * were already shown or they are changed in the meantime with set_view_option() or in the GUI.
 *
 * REALISTIC draws the 3D view with Filament, as set_image_renderer() does with the images. It takes more of the GPU, and
 * editing the scene takes some tenths of a second more. It has no preview light nor floor. Call set_view_mode() from the main
 * thread to start or to end it.
 *
 * It only changes the drawing: neither the simulation nor the images of the cameras. It can be called before
 * load_model(), and it is kept when the scene is edited or another model is loaded.
 *
 * @throws std::runtime_error If the mode is REALISTIC and Filament is not available (see is_renderer_available())
 */
void Simulator::set_view_mode(const VIEW_MODE& mode)
{
    impl_->_set_view_mode(mode);
}

/**
 * @brief How the window draws the scene, including a change made in the GUI.
 */
Simulator::VIEW_MODE Simulator::get_view_mode() const
{
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    return impl_->view_mode_;
}

/**
 * @brief Choose the floor of the window independently of the preview light, also before load_model().
 * @param mode See FLOOR_MODE. Until a floor is chosen, it follows PREVIEW_ENVIRONMENT: MUJOCO if it is on, as in an editor, and
 *        OFF otherwise.
 *
 * The choice survives a change of model. It is not written to the model or to the editor preferences.
 * Local View temporarily uses GRID. REALISTIC has its own environment outside Local View.
 */
void Simulator::set_floor_mode(const FLOOR_MODE& mode)
{
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    impl_->floor_mode_ = mode;
}

/**
 * @brief The choice for the normal view, including a change made in the GUI, even during Local View.
 */
Simulator::FLOOR_MODE Simulator::get_floor_mode() const
{
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    return impl_->_floor_mode();
}

/**
 * @brief Show or hide something in the window, as the checkboxes of the Visualization panel of the GUI
 * @param option See VIEW_OPTION.
 * @param flag true to show it.
 *
 * Example usage:
 * @code
 * sim.set_view_option(Simulator::VIEW_OPTION::CONTACT_POINTS, true);
 * sim.set_view_option(Simulator::VIEW_OPTION::FOG, false);
 * @endcode
 *
 * It only changes the drawing. The effects of the rendering (SHADOWS, REFLECTIONS, SKYBOX, HAZE and FOG),
 * PREVIEW_ENVIRONMENT, WORLD_AXES, CAMERAS, LIGHTS, SENSORS, JOINT_AXES and MOVE_GUIDE can be set before load_model(), and are kept when another
 * model is loaded. The others start again with each model. All of them are kept when the scene is edited.
 *
 * PREVIEW_ENVIRONMENT, WORLD_AXES, CAMERAS, LIGHTS, SENSORS and MOVE_GUIDE are off by default, except in an editor (see set_editor_enabled()), and JOINT_AXES is always off. The floor of the first one
 * is at z = 0, or at the lowest point of the model if a good part of it is below. They are in the screenshots and videos of the
 * window, and not in the images of the cameras of the model.
 *
 * SENSORS also hides the sites of the sensors when it is turned off. By default, a program draws those sites, and not the sensors.
 *
 * @throws std::runtime_error If no model is loaded (except the effects of the rendering, PREVIEW_ENVIRONMENT, WORLD_AXES, CAMERAS, LIGHTS,
 *         SENSORS, JOINT_AXES and MOVE_GUIDE)
 */
void Simulator::set_view_option(const VIEW_OPTION& option, const bool& flag)
{
    const ViewFlag place = view_flag(option);
    Impl::EditorOption* editor_option = impl_->_editor_option(option);
    if (!place.is_effect && !editor_option)
        _check_model();
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (editor_option)
    {
        *editor_option = {flag, true};
        return;
    }
    const mjtByte value = flag ? 1 : 0;
    if (place.is_effect)
        impl_->effects_[place.index] = impl_->scn_.flags[place.index] = value;
    else if (place.index >= 0)
    {
        impl_->opt_.flags[place.index] = value;
        if (option == VIEW_OPTION::CENTERS_OF_MASS)
            impl_->dynamic_shows_centers_of_mass_ = false;  // chosen by the user, also when the mode ends
    }
    else if (option == VIEW_OPTION::GROUND_PROJECTIONS)
        impl_->center_of_mass_projection_ = flag;
    else
    {
        impl_->support_polygon_view_ = flag;
        impl_->dynamic_shows_support_polygons_ = false;
    }
}

/**
 * @brief Whether the window shows something (see set_view_option()), including a change made in the GUI
 */
bool Simulator::get_view_option(const VIEW_OPTION& option) const
{
    const ViewFlag place = view_flag(option);
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (const Impl::EditorOption* editor_option = impl_->_editor_option(option))
        return editor_option->shown;
    if (place.index >= 0)
        return (place.is_effect ? impl_->effects_[place.index] : impl_->opt_.flags[place.index]) != 0;
    return option == VIEW_OPTION::GROUND_PROJECTIONS ? impl_->center_of_mass_projection_ : impl_->support_polygon_view_;
}

/**
 * @brief Choose the elements of the model whose frames are drawn: those of the sites, by default, or none in an editor (see
 *        set_editor_enabled())
 * @param frames See VIEW_FRAMES. Another model starts again with the default one, except in an editor.
 * @throws std::runtime_error If no model is loaded
 */
void Simulator::set_view_frames(const VIEW_FRAMES& frames)
{
    _check_model();
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    impl_->opt_.frame = static_cast<int>(frames);
    impl_->frames_chosen_ = true;
}

/**
 * @brief The elements whose frames are drawn, including a change made in the GUI
 */
Simulator::VIEW_FRAMES Simulator::get_view_frames() const
{
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    return static_cast<VIEW_FRAMES>(impl_->opt_.frame);
}

/**
 * @brief Choose the elements of the model whose names are written in the window (none, by default)
 * @param labels See VIEW_LABELS.
 * @throws std::runtime_error If no model is loaded
 */
void Simulator::set_view_labels(const VIEW_LABELS& labels)
{
    _check_model();
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    impl_->opt_.label = static_cast<int>(labels);
}

/**
 * @brief The elements whose names are written, including a change made in the GUI
 */
Simulator::VIEW_LABELS Simulator::get_view_labels() const
{
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    return static_cast<VIEW_LABELS>(impl_->opt_.label);
}

/**
 * @brief Show or hide a group of elements. The models usually have their collision geometries in one of them (e.g., 3), which
 *        is hidden by default, as the groups 3, 4 and 5 of everything.
 * @param type See VIEW_GROUP.
 * @param group From 0 to 5 (the attribute group of the elements in the XML).
 * @param flag true to show it.
 * @throws std::invalid_argument If there is no such group
 * @throws std::runtime_error If no model is loaded
 */
void Simulator::set_view_group(const VIEW_GROUP& type, const int& group, const bool& flag)
{
    _check_model();
    if (group < 0 || group >= mjNGROUP)
        throw std::invalid_argument(error_msg_layout_ + "set_view_group. The group must be between 0 and 5.");
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    impl_->_view_groups(type)[group] = flag ? 1 : 0;
}

/**
 * @brief Whether a group of elements is shown, including a change made in the GUI
 * @throws std::invalid_argument If there is no such group
 */
bool Simulator::get_view_group(const VIEW_GROUP& type, const int& group) const
{
    if (group < 0 || group >= mjNGROUP)
        throw std::invalid_argument(error_msg_layout_ + "get_view_group. The group must be between 0 and 5.");
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    return impl_->_view_groups(type)[group] != 0;
}

/**
 * @brief Set the point of view of the window, as the mouse and the navigation gizmo of the GUI
 * @param view See CameraView. To change only a part of it, start from get_camera_view().
 *
 * Example usage:
 * @code
 * sim.set_camera_view({0.5*k_, 2.0, 135, -20});  // 2 m away from the point (0, 0, 0.5)
 * @endcode
 *
 * While the view follows a body (see set_camera_tracking()), it goes on, and the target is not used. The view of a camera of
 * the model (see set_view_camera()) is free again.
 *
 * @throws std::invalid_argument If the target is not a pure quaternion, the distance is not positive, or the elevation is not
 *         between -90 and 90
 * @throws std::runtime_error If no model is loaded
 */
void Simulator::set_camera_view(const CameraView& view)
{
    _check_model();
    const std::string function_name = error_msg_layout_ + "set_camera_view";
    if (!is_pure_quaternion(view.target) || !view.target.q.allFinite())
        throw std::invalid_argument(function_name + ". The target must be a pure quaternion.");
    if (!std::isfinite(view.distance) || view.distance <= 0)
        throw std::invalid_argument(function_name + ". The distance must be positive.");
    if (!std::isfinite(view.azimuth) || !(std::abs(view.elevation) <= 90))
        throw std::invalid_argument(function_name + ". The elevation must be between -90 and 90 degrees.");
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    impl_->_set_camera_view(view);
}

/**
 * @brief The point of view of the window, including the changes made with the mouse. While the window shows the view of a
 *        camera of the model, it is the one from before.
 */
Simulator::CameraView Simulator::get_camera_view() const
{
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    impl_->_move_view();
    return impl_->_camera_view();
}

/**
 * @brief Move the point of view of the window so that an object is seen whole, as the button "Fit to view" of the GUI (F)
 * @param name A body (with all that hangs from it, e.g., the base of a robot is the whole robot), a site, a camera or a light. If
 *        it is empty, the whole scene, without its floor, nor its environment.
 * @param transition_time How long the view takes to get there, in seconds. 0: at once.
 * @param type Its type, only needed if something else has the same name.
 *
 * The camera keeps looking in the same direction: only its target and its distance change. While the view follows a body, it goes
 * on if name is that body, and only the distance changes. An environment is seen from the inside, and the camera does not go
 * through its walls, unless it would be too near.
 *
 * Example usage:
 * @code
 * sim.fit_view("beaker");
 * sim.save_screenshot("beaker.png");
 * @endcode
 * @throws std::invalid_argument If there is nothing with that name, or the time is negative
 * @throws std::runtime_error If no model is loaded
 */
void Simulator::fit_view(const std::string& name, const double& transition_time, const SceneBuilder::ELEMENT& type)
{
    _check_model();
    if (!std::isfinite(transition_time) || transition_time < 0)
        throw std::invalid_argument(error_msg_layout_ + "fit_view. The time must not be negative.");
    using ELEMENT = SceneBuilder::ELEMENT;
    const mjModel* m = impl_->m_;  // it only changes in this thread
    mjtObj found = mjOBJ_UNKNOWN;
    int id = -1;
    auto find = [&](const mjtObj& candidate) {
        if (id < 0 && !name.empty() && (id = mj_name2id(m, candidate, name.c_str())) >= 0)
            found = candidate;
    };
    for (const ELEMENT& t : {ELEMENT::BODY, ELEMENT::SITE, ELEMENT::CAMERA, ELEMENT::LIGHT})
        if (type == ELEMENT::ANY || type == t)
        {
            find(SceneBuilder::Impl::to_mujoco(t));
            if (t == ELEMENT::BODY)
                find(mjOBJ_GEOM);  // e.g., those of the world
        }
    if (id < 0 && !name.empty())
        throw std::invalid_argument(error_msg_layout_ + "fit_view. There is no \"" + name + "\" in the scene.");
    if (found == mjOBJ_BODY && id == 0)
        found = mjOBJ_UNKNOWN;  // the world

    mjtByte geomgroup[mjNGROUP];
    int fixed_camera = -1;          // the camera of the model that the window shows
    mjtNum forward[3] = {0, 0, 0};  // and where it looks
    std::unique_ptr<ScenePoses> poses;
    std::vector<mjtNum> subtree_com;
    HiddenBodies hidden;
    {
        std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
        hidden = impl_->_hidden_bodies();
        std::copy(impl_->opt_.geomgroup, impl_->opt_.geomgroup + mjNGROUP, geomgroup);
        if (impl_->cam_.type == mjCAMERA_FIXED)
            fixed_camera = impl_->cam_.fixedcamid;
    }
    {
        std::lock_guard<std::mutex> lock(impl_->physics_mutex_);
        poses = std::make_unique<ScenePoses>(m, impl_->d_);
        if (found == mjOBJ_BODY)
            subtree_com.assign(impl_->d_->subtree_com + 3*id, impl_->d_->subtree_com + 3*id + 3);
        if (fixed_camera >= 0)
            for (int k = 0; k < 3; k++)
                forward[k] = -impl_->d_->cam_xmat[9*fixed_camera + 3*k + 2];
    }
    FitTarget target;
    if (!find_fit_target(m, *poses, found, id, geomgroup, hidden, target))
    {
        // Only a floor: as the view starts
        mjvCamera start;
        mjv_defaultFreeCamera(m, &start);
        mju_copy3(target.center, start.lookat);
        target.interior = start.distance;
    }

    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    mjvCamera& cam = impl_->cam_;
    impl_->view_transition_.reset();
    const bool follows_it = cam.type == mjCAMERA_TRACKING && found == mjOBJ_BODY && cam.trackbodyid == id;
    if (follows_it)
        mju_copy3(target.center, subtree_com.data());
    else if (cam.type != mjCAMERA_FREE)
    {
        // Free again. From a camera of the model, looking in its direction
        if (fixed_camera >= 0)
        {
            cam.azimuth = mju_atan2(forward[1], forward[0])*180/mjPI;
            cam.elevation = std::asin(std::clamp<double>(forward[2], -1, 1))*180/mjPI;
        }
        cam.type = mjCAMERA_FREE;
        cam.trackbodyid = cam.fixedcamid = -1;
        impl_->camera_tracking_body_.clear();
    }
    double distance = target.interior;
    if (distance <= 0)
        distance = stay_inside(m, *poses, cam, target.center,
                               fit_distance(target.points, cam, target.center, m->vis.global.fovy, impl_->view_aspect_ratio_));
    // From a camera of the model, the view was in another place: it does not move there little by little
    if (transition_time > 0 && fixed_camera < 0 && cam.distance > 0)
    {
        Impl::ViewTransition transition;
        mju_copy3(transition.from, cam.lookat);
        mju_copy3(transition.to, target.center);
        transition.from_distance = cam.distance;
        transition.to_distance = distance;
        transition.start = std::chrono::steady_clock::now();
        transition.duration = transition_time;
        impl_->view_transition_ = transition;
        return;
    }
    if (!follows_it)
        mju_copy3(cam.lookat, target.center);
    cam.distance = distance;
}

/**
 * @brief The body that the view follows (see set_camera_tracking()), or an empty name
 */
std::string Simulator::get_camera_tracking() const
{
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    return impl_->cam_.type == mjCAMERA_TRACKING ? impl_->camera_tracking_body_ : "";
}

/**
 * @brief Hide a body in the window, or show it again, as its eye in the Scene panel of the GUI
 * @param bodyname The body. That of a base (a body in the world, e.g., that of a robot) is the whole model.
 * @param flag false to hide it
 * @param with_children With all that hangs from it, as Shift + click. Otherwise, only the body.
 *
 * It only changes what the window shows: the body still collides, the cameras of the model see it, and it is not saved. Nor does it
 * change its layer (see set_layer_visible()), so a body is seen if its eye, those of the branches that it hangs from and its layer
 * are open. A body and its branch have an eye each, so show it as it was hidden.
 * edit_scene() keeps the eyes, and load_model() opens them.
 *
 * Example usage:
 * @code
 * sim.set_body_visible("forearm", false);        // only that link
 * sim.set_body_visible("forearm", false, true);  // and the hand that it carries
 * @endcode
 * @throws std::invalid_argument If it is the world
 * @throws std::runtime_error If the body does not exist, or it is out of the Local View (see set_local_view())
 */
void Simulator::set_body_visible(const std::string& bodyname, const bool& flag, const bool& with_children)
{
    _check_model();
    const int body = impl_->_get_body_handle(bodyname);
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    impl_->_check_scene_eye(body, "set_body_visible");
    set_scene_eye(impl_->m_, impl_->scene_eyes_, body, with_children, !flag, impl_->_local_body());
}

/**
 * @brief Whether the window shows a body: nothing hides it, neither its eye, those of the branches that it hangs from, its layer,
 *        another isolated body nor the Local View
 * @throws std::runtime_error If the body does not exist
 */
bool Simulator::is_body_visible(const std::string& bodyname) const
{
    _check_model();
    const int body = impl_->_get_body_handle(bodyname);
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    return !is_hidden(impl_->_hidden_bodies(), body);
}

/**
 * @brief Open all the eyes of the Scene panel and end the isolation, as Alt + H. The hidden layers stay hidden, and the Local View goes on.
 * @throws std::runtime_error If no model is loaded
 */
void Simulator::show_all_bodies()
{
    _check_model();
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    toggle_scene_eye(impl_->m_, impl_->scene_eyes_, 0, SceneEyeAction::SHOW_ALL, impl_->_local_body());
}

/**
 * @brief Show only a body in the window, as Alt + click on its eye or Shift + H
 * @param bodyname The body. That of a base is the whole model, and a link is shown alone. An empty name ends the isolation, and
 *        the other bodies are seen as before.
 *
 * The body is shown even if its eye is closed, but not if its layer is hidden. The world (e.g., the floor) is still seen.
 * @throws std::invalid_argument If it is the world
 * @throws std::runtime_error If the body does not exist, or it is out of the Local View
 */
void Simulator::set_isolated_body(const std::string& bodyname)
{
    _check_model();
    const int body = bodyname.empty() ? 0 : impl_->_get_body_handle(bodyname);
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (!bodyname.empty())
        impl_->_check_scene_eye(body, "set_isolated_body");
    isolate_scene_eye(impl_->m_, impl_->scene_eyes_, body, impl_->_local_body());
}

/**
 * @brief The body that is isolated, also from the GUI, or an empty name
 * @throws std::runtime_error If no model is loaded
 */
std::string Simulator::get_isolated_body() const
{
    _check_model();
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    const SceneEyes& eyes = impl_->scene_eyes_;
    const auto eye = std::find_if(eyes.begin(), eyes.end(), [](const SceneEye& e) { return e.isolated; });
    const char* name = eye != eyes.end() ? mj_id2name(impl_->m_, mjOBJ_BODY, static_cast<int>(eye - eyes.begin())) : nullptr;
    return name ? name : "";
}

/**
 * @brief Work on a part of the scene: show only a body and what hangs from it, over the grid, with the camera in front of it, as
 *        View > Local View of the GUI (/)
 * @param bodyname The body, or an empty name to leave the Local View. The camera and the eyes of the Scene panel are then those
 *        from before it.
 *
 * All the eyes of the branch start open, and can be used in it (see set_body_visible()). The hidden layers stay hidden. If the view is
 * REALISTIC, it is NORMAL until the end of the Local View. load_model() ends it, and edit_scene() too if it removes the body.
 *
 * Example usage:
 * @code
 * sim.set_local_view("gripper");
 * sim.save_screenshot("gripper.png", CAPTURE_AREA::VIEW_3D);
 * sim.set_local_view("");
 * @endcode
 * @throws std::invalid_argument If it is the world
 * @throws std::runtime_error If the body does not exist, or its layer and those of all that hangs from it are hidden
 */
void Simulator::set_local_view(const std::string& bodyname)
{
    _check_model();
    const int body = bodyname.empty() ? 0 : impl_->_get_body_handle(bodyname);
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (bodyname.empty())
    {
        if (impl_->local_view_)
            impl_->_leave_local_view();
        return;
    }
    if (body == 0)
        throw std::invalid_argument(error_msg_layout_ + "set_local_view. The world cannot be shown alone.");
    if (!impl_->_enter_local_view(body))
        throw std::runtime_error(error_msg_layout_ + "set_local_view. The layers hide \"" + bodyname + "\" and all that hangs from it.");
}

/**
 * @brief The body of the Local View, also from the GUI, or an empty name
 * @throws std::runtime_error If no model is loaded
 */
std::string Simulator::get_local_view() const
{
    _check_model();
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    const char* name = impl_->local_view_ ? mj_id2name(impl_->m_, mjOBJ_BODY, impl_->local_view_->body) : nullptr;
    return name ? name : "";
}

/**
 * @brief Show the scene as a camera of the model sees it
 * @param cameraname The camera (see get_camera_names()), or an empty name to have the free view again.
 *
 * It is the window that looks from there: to get the images of a camera, see start_camera(), and to show them in a floating
 * window, set_camera_window().
 * @throws std::invalid_argument If there is no such camera
 * @throws std::runtime_error If no model is loaded
 */
void Simulator::set_view_camera(const std::string& cameraname)
{
    _check_model();
    const int camera = cameraname.empty() ? -1 : mj_name2id(impl_->m_, mjOBJ_CAMERA, cameraname.c_str());
    if (camera < 0 && !cameraname.empty())
        throw std::invalid_argument(error_msg_layout_ + "set_view_camera. There is no camera \"" + cameraname
                                    + "\" in the model.");
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    impl_->view_transition_.reset();
    impl_->camera_tracking_body_.clear();
    impl_->cam_.trackbodyid = -1;
    impl_->cam_.fixedcamid = camera;
    impl_->cam_.type = camera >= 0 ? mjCAMERA_FIXED : mjCAMERA_FREE;
}

/**
 * @brief The camera of the model whose view the window shows (see set_view_camera()), or an empty name
 */
std::string Simulator::get_view_camera() const
{
    _check_model();
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    const char* name = impl_->cam_.type == mjCAMERA_FIXED ? mj_id2name(impl_->m_, mjOBJ_CAMERA, impl_->cam_.fixedcamid) : nullptr;
    return name ? name : "";
}

/**
 * @brief Choose the projection of the window: orthographic, or in perspective
 * @param flag true for the orthographic one, in which what is far looks as large as what is near, and parallel lines stay
 *        parallel, e.g., to align objects or to compare their sizes. false for the perspective, as the eye sees.
 *
 * What is at the target of the view (see CameraView) keeps its size in the window, and the distance of the view zooms as before.
 * It is kept by edit_scene(). load_model() starts with that of the model, which is the perspective unless its XML has
 * `<visual><global orthographic="true"/></visual>`, and save_model() saves this choice.
 *
 * It does not change the images of the cameras of the model, nor the view of the window from one of them (see
 * set_view_camera()): they have their own projection.
 *
 * Example usage:
 * @code
 * sim.set_orthographic_view(true);
 * sim.set_camera_view({0.5*k_, 2.0, 90, 0});  // from the front
 * @endcode
 * @throws std::runtime_error If no model is loaded
 */
void Simulator::set_orthographic_view(const bool& flag)
{
    _check_model();
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    impl_->cam_.orthographic = flag;
}

/**
 * @brief Whether the view of the window is orthographic (see set_orthographic_view())
 * @throws std::runtime_error If no model is loaded
 */
bool Simulator::is_orthographic_view() const
{
    _check_model();
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    return impl_->cam_.orthographic != 0;
}

/**
 * @brief Enable or disable wireframe rendering mode
 * @param flag true to enable wireframe view, false to disable
 *
 * When enabled, all geometries are rendered as wireframe outlines instead
 * of solid surfaces. This is useful for:
 * - Debugging collision geometries and joint alignments
 * - Understanding the structure of complex assemblies
 * - Visualizing internal components that would otherwise be hidden
 *
 * Example usage:
 * @code
 * set_wireframe_view(true);   // Enable wireframe
 * set_wireframe_view(false);  // Disable wireframe (back to solid)
 * @endcode
 *
 * @note Wireframe view can also be toggled during simulation for dynamic debugging
 * @note It is the WIREFRAME mode of set_view_mode(): enabling it replaces the current mode, and disabling it
 *       returns to NORMAL (without effect in the other modes).
 */
void Simulator::set_wireframe_view(const bool &flag)
{
    _check_model();
    if (flag)
        set_view_mode(VIEW_MODE::WIREFRAME);
    else if (get_view_mode() == VIEW_MODE::WIREFRAME)
        set_view_mode(VIEW_MODE::NORMAL);
}

/**
 * @brief Turns the shadows of the window on or off (on by default), as the Shadow checkbox of the GUI.
 *        Without shadows, the rendering is faster, e.g. without a GPU. It can be called before
 *        load_model(), and it is kept when the scene is edited.
 * @param flag true for shadows.
 */
void Simulator::set_shadows_enabled(const bool &flag)
{
    set_view_option(VIEW_OPTION::SHADOWS, flag);
}

/**
 * @brief Whether the window draws shadows, including a change made in the GUI.
 */
bool Simulator::is_shadows_enabled() const
{
    return get_view_option(VIEW_OPTION::SHADOWS);
}

/**
 * @brief Turns the reflections of the window on or off (on by default), as the Reflection checkbox of
 *        the GUI. Without reflections, the rendering is faster, e.g. without a GPU. It can be called before
 *        load_model(), and it is kept when the scene is edited.
 * @param flag true for reflections.
 */
void Simulator::set_reflections_enabled(const bool &flag)
{
    set_view_option(VIEW_OPTION::REFLECTIONS, flag);
}

/**
 * @brief Whether the window draws reflections, including a change made in the GUI.
 */
bool Simulator::is_reflections_enabled() const
{
    return get_view_option(VIEW_OPTION::REFLECTIONS);
}


/**
 * @brief Enable or disable joint frame/axis visualization
 * @param flag true to show joint axes, false to hide them
 *
 * When enabled, this visualizes the position and orientation of all joint axes
 * in the model. Each joint is displayed as a line or arrow indicating:
 * - The joint's position in space
 * - The axis direction (revolute joints: rotation axis, prismatic joints: translation axis)
 *
 * This is particularly useful for:
 * - Debugging kinematic chains and joint placements
 * - Verifying joint axis orientations are correct
 * - Understanding robot structure without loading a full GUI
 * - Teaching robot kinematics concepts
 *
 * Example usage:
 * @code
 * robot.set_joint_view(true);   // Show all joint axes
 * robot.set_joint_view(false);  // Hide joint axes
 * @endcode
 *
 * @note Joint axes are typically color-coded:
 *       - Red: X-axis
 *       - Green: Y-axis
 *       - Blue: Z-axis
 *
 * @note This visualizes the FRAMES of joints, not to be confused with:
 *       - set_wireframe_view() for mesh wireframes
 *       - opt_.frame = mjFRAME_SITE for site frames
 *
 * @see set_wireframe_view() for wireframe rendering
 * @see mjVIS_JOINT flag in MuJoCo documentation
 */
void Simulator::set_joint_view(const bool &flag)
{
    set_view_option(VIEW_OPTION::JOINTS, flag);
}

/**
 * @brief Show or hide the contact forces in the viewer
 * @param flag true to show them, false to hide them
 * @throws std::runtime_error If no model is loaded
 */
void Simulator::set_contact_view(const bool &flag)
{
    set_view_option(VIEW_OPTION::CONTACT_FORCES, flag);
}

/**
 * @brief Show or hide the center of mass of all the robots of the scene, with their projections onto the
 *        ground
 *
 * The robots are the kinematic trees with hinge, slide or ball joints: loose objects are not included.
 * To choose the body, the size, the opacity and the projection, use add_center_of_mass().
 */
void Simulator::set_center_of_mass_view(const bool &flag)
{
    set_view_option(VIEW_OPTION::CENTERS_OF_MASS, flag);
}

/**
 * @brief Size the center of mass spheres of set_center_of_mass_view(). Call from any thread, even before load_model().
 * @param mode AUTO uses the mean link size times the model COM scale per robot. MODEL uses the scene mean.
 *        MANUAL sets a fixed radius. Markers of add_center_of_mass() keep their own sizes.
 * @param value Positive multiplier for AUTO or MODEL, or radius in meters for MANUAL.
 * @throws std::invalid_argument For an unknown mode or a nonpositive or nonfinite value.
 */
void Simulator::set_center_of_mass_size(const MARKER_SIZE_MODE& mode, const double& value)
{
    const MarkerSize size = marker_size(mode, value, error_msg_layout_ + "set_center_of_mass_size");
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    impl_->center_size_ = size;
}

/**
 * @brief Return the size setting of the center of mass spheres, including changes from the GUI. Call from any thread.
 */
Simulator::MarkerSize Simulator::get_center_of_mass_size() const
{
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    return impl_->center_size_;
}

/**
 * @brief Size the ground projection discs of set_center_of_mass_view(). Call from any thread, even before load_model().
 * @param mode AUTO uses 0.6 times the mean link size times the model COM scale per robot. MODEL uses the scene mean.
 *        MANUAL sets a fixed radius. Markers of add_center_of_mass() keep their own sizes.
 * @param value Positive multiplier for AUTO or MODEL, or radius in meters for MANUAL.
 * @throws std::invalid_argument For an unknown mode or a nonpositive or nonfinite value.
 */
void Simulator::set_ground_projection_size(const MARKER_SIZE_MODE& mode, const double& value)
{
    const MarkerSize size = marker_size(mode, value, error_msg_layout_ + "set_ground_projection_size");
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    impl_->projection_size_ = size;
}

/**
 * @brief Return the size setting of the ground projection discs, including changes from the GUI. Call from any thread.
 */
Simulator::MarkerSize Simulator::get_ground_projection_size() const
{
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    return impl_->projection_size_;
}

/**
 * @brief Show or hide the support polygon of all the robots of the scene with a floating base
 *
 * They are the kinematic trees with a free joint and hinge, slide or ball joints: loose objects and robots
 * fixed to the world are not included. The polygons of add_support_polygon() are always shown.
 */
void Simulator::set_support_polygon_view(const bool& flag)
{
    set_view_option(VIEW_OPTION::SUPPORT_POLYGONS, flag);
}

/**
 * @brief Show or hide the frames of the sites defined in the XML model
 * @param flag true to show the site frames (the default, except in an editor), false to hide them
 *
 * Hiding them is useful when drawing reference frames (add_reference_frame()) on top of sites.
 * The site geometries themselves (e.g., spheres) are still drawn.
 */
void Simulator::set_site_frame_view(const bool &flag)
{
    set_view_frames(flag ? VIEW_FRAMES::SITES : VIEW_FRAMES::NONE);
}


/**
 * @brief Get current joint positions
 * @param jointnames Vector of joint names to query
 * @return VectorXd containing the current positions of the specified joints
 *
 * Returns the actual joint positions from the simulation state (d_->qpos).
 * These values reflect the current physical positions after all dynamics,
 * constraints, and control actions have been applied.
 *
 * For different joint types:
 * - Revolute joints: Position in radians (range typically -π to π or continuous)
 * - Prismatic joints: Position in meters
 *
 * The order of returned values matches the order of joint names in the input vector.
 *
 * Example usage:
 * @code
 * std::vector<std::string> joints = {"joint1", "joint2", "joint3"};
 * VectorXd positions = robot.get_joint_positions(joints);
 * std::cout << "Current positions: " << positions.transpose() << std::endl;
 *
 * // Get individual joint position
 * double joint1_pos = robot.get_joint_positions({"joint1"})(0);
 * @endcode
 *
 * @note This method reads the actual state after physics simulation
 * @note Use set_joint_target_positions() to command new positions
 * @note Use set_joint_positions() to teleport positions (bypasses physics)
 *
 * @see get_joint_velocities() for reading velocities
 * @see get_joint_forces() for reading applied forces/torques
 * @see set_joint_target_positions() for commanding positions with dynamics
 */
VectorXd Simulator::get_joint_positions(const std::vector<std::string> &jointnames) const
{
    const auto model = impl_->use_model();
    // All the values come from the same simulation step
    return impl_->read_state([&](const mjData* d) {
        const int n = jointnames.size();
        VectorXd joint_positions(n);
        for (int i = 0; i < n; i++)
            joint_positions(i) = impl_->_get_joint_position(d, jointnames.at(i));
        return joint_positions;
    });
}


/**
 * @brief Get current joint velocities
 * @param jointnames Vector of joint names to query
 * @return VectorXd containing the current velocities of the specified joints
 *
 * Returns the actual joint velocities from the simulation state (d_->qvel).
 * These values reflect the current physical velocities after all dynamics,
 * constraints, and control actions have been applied.
 *
 * For different joint types:
 * - Revolute joints: Angular velocity in radians per second (rad/s)
 * - Prismatic joints: Linear velocity in meters per second (m/s)
 *
 * The order of returned values matches the order of joint names in the input vector.
 *
 * Example usage:
 * @code
 * std::vector<std::string> joints = {"joint1", "joint2", "joint3"};
 * VectorXd velocities = robot.get_joint_velocities(joints);
 * std::cout << "Current velocities: " << velocities.transpose() << " rad/s" << std::endl;
 *
 * // Check if robot is moving
 * if (robot.get_joint_velocities(joints).norm() < 0.01) {
 *     std::cout << "Robot is stationary" << std::endl;
 * }
 * @endcode
 *
 * @note Velocities are used by MuJoCo's controllers for damping calculations
 * @note In position control mode, the damping term is: -kv * actual_velocity
 * @note Positive velocity indicates motion in the positive joint direction
 *
 * @see get_joint_positions() for reading positions
 * @see get_joint_forces() for reading applied forces/torques
 * @see set_joint_target_velocities() for commanding velocities with dynamics
 */
VectorXd Simulator::get_joint_velocities(const std::vector<std::string>& jointnames) const
{
    const auto model = impl_->use_model();
    // All the values come from the same simulation step
    return impl_->read_state([&](const mjData* d) {
        const int n = jointnames.size();
        VectorXd joint_velocities(n);
        for (int i = 0; i < n; i++)
            joint_velocities(i) = impl_->_get_joint_velocity(d, jointnames.at(i));
        return joint_velocities;
    });
}


/**
 * @brief Directly set joint positions (teleportation, bypasses physics)
 * @param jointnames Vector of joint names
 * @param angles_rad Vector of desired joint positions (radians or meters)
 *
 * This method teleports the specified joints to the desired positions
 * instantly, completely bypassing MuJoCo's physics engine and actuators.
 * No dynamics, constraints, or actuator limits are applied.
 *
 * @warning This method is NOT suitable for real-time control during simulation.
 *          Use set_joint_target_positions() instead for proper dynamic control.
 *
 * Appropriate use cases:
 * - Initializing robot pose before simulation starts
 * - Resetting simulation to a known configuration
 * - Debugging or testing specific joint configurations
 * - Positioning objects without simulating motion
 *
 * Inappropriate use cases:
 * - Real-time feedback control
 * - Testing controller performance
 * - Any scenario where realistic physics is required
 *
 * Example:
 * @code
 * std::vector<std::string> joints = {"shoulder", "elbow", "wrist"};
 * VectorXd home_pos(3);
 * home_pos << 0.0, 1.57, 0.0;
 *
 * // Initialize robot to home position at start
 * robot.set_joint_positions(joints, home_pos);
 *
 * // Then use dynamic control during simulation
 * while(simulating) {
 *     robot.set_joint_target_positions(joints, desired_positions);
 *     robot.trigger_next_simulation_step();
 * }
 * @endcode
 *
 * If it throws, no joint moves.
 *
 * @throws std::invalid_argument if the sizes are different, a value is not finite, or a joint is free or a ball.
 * @throws std::runtime_error if a joint does not exist.
 * @note The simulation will continue from this teleported state in the next step
 * @see set_joint_target_positions() for dynamic position control with physics
 * @see set_joint_target_velocities() for dynamic velocity control
 * @see set_joint_target_forces() for direct torque control
 */
void Simulator::set_joint_positions(const std::vector<std::string>& jointnames,
                                                    const VectorXd& angles_rad)
{
    const auto model = impl_->use_model();
    check_joint_values(jointnames, angles_rad, "set_joint_positions");
    std::vector<int> addresses;  // all the joints, before any of them moves
    for (const std::string& name : jointnames)
        addresses.push_back(impl_->m_->jnt_qposadr[impl_->_get_single_dof_joint_handle(name)]);
    impl_->modify_state([&]() {
        for (std::size_t i = 0; i < addresses.size(); i++)
            impl_->d_->qpos[addresses[i]] = angles_rad(static_cast<Eigen::Index>(i));
        // update body/site poses, etc. to match the new joint positions
        mj_forward(impl_->m_, impl_->d_);
    });
}


/**
 * @brief Set target positions for position actuators (with dynamics)
 * @param jointnames Vector of joint names
 * @param angles_rad Vector of desired joint positions
 *
 * Uses MuJoCo's built-in PD controller to generate torques that drive the
 * joints toward the target positions. This produces smooth, realistic motion:
 *     torque = kp*(target position - position) - kv*velocity
 * with the gains of the actuator in the XML.
 *
 * A step takes the commands of all the joints or none. If this throws, the previous ones stay.
 *
 * @throws std::invalid_argument if the sizes are different, or a value is not finite.
 * @throws std::runtime_error if a joint does not exist, or has no actuator.
 * @see set_joint_positions() for direct teleportation
 * @see set_joint_target_velocities() for velocity control
 * @see set_joint_target_forces() for torque control
 */
void Simulator::set_joint_target_positions(const std::vector<std::string>& jointnames,
                                           const VectorXd& angles_rad)
{
    const auto model = impl_->use_model();
    check_joint_values(jointnames, angles_rad, "set_joint_target_positions");
    impl_->command(impl_->_actuators_of(jointnames), angles_rad);
}


/**
 * @brief Set target velocities for velocity actuators (with dynamics)
 * @param jointnames Vector of joint names
 * @param velocities_rad_per_sec Vector of desired joint velocities in rad/s
 *
 * Uses MuJoCo's velocity controller to generate torques that drive the
 * joints toward the target velocities:
 *     torque = kv*(target velocity - velocity)
 * with the gain of the actuator in the XML.
 *
 * A step takes the commands of all the joints or none. If this throws, the previous ones stay.
 *
 * @throws std::invalid_argument if the sizes are different, or a value is not finite.
 * @throws std::runtime_error if a joint does not exist, or has no actuator.
 * @see set_joint_target_positions() for position control
 * @see set_joint_target_forces() for torque control
 */
void Simulator::set_joint_target_velocities(const std::vector<std::string>& jointnames,
                                            const VectorXd& velocities_rad_per_sec)
{
    const auto model = impl_->use_model();
    check_joint_values(jointnames, velocities_rad_per_sec, "set_joint_target_velocities");
    impl_->command(impl_->_actuators_of(jointnames), velocities_rad_per_sec);
}

/**
 * @brief Set target forces/torques for torque actuators (direct control)
 * @param jointnames Vector of joint names
 * @param forces Vector of desired forces (N) or torques (Nm)
 *
 * Applies the commanded forces/torques directly to the joints.
 * No PD controller is used - the commanded values are applied as-is
 * (subject to ctrlrange limits if specified in XML).
 *
 * A step takes the commands of all the joints or none. If this throws, the previous ones stay.
 *
 * @throws std::invalid_argument if the sizes are different, or a value is not finite.
 * @throws std::runtime_error if a joint does not exist, or has no actuator.
 * @warning Use with care as there is no built-in damping or position limiting
 * @see set_joint_target_positions() for position control
 * @see set_joint_target_velocities() for velocity control
 */
void Simulator::set_joint_target_forces(const std::vector<std::string>& jointnames,
                                        const VectorXd& forces)
{
    const auto model = impl_->use_model();
    check_joint_values(jointnames, forces, "set_joint_target_forces");
    impl_->command(impl_->_actuators_of(jointnames), forces);
}

/**
 * @brief Set motor commands, as the motors of a real robot (e.g., Unitree's) take them
 * @param jointnames Vector of joint names
 * @param positions Desired joint positions
 * @param velocities Desired joint velocities
 * @param forces Feedforward forces (N) or torques (Nm). (e.g., gravity compensation)
 * @param kp Position gains
 * @param kd Velocity gains
 *
 * Before each step, the force of each motor is
 *     forces + kp*(positions - q) + kd*(velocities - q_dot)
 * with the state of that step (clamped to ctrlrange if specified in XML). A command of
 * set_joint_target_forces() replaces it.
 *
 * A step takes the commands of all the joints or none. If this throws, the previous ones stay.
 *
 * @throws std::invalid_argument if an actuator is not a motor, the sizes are different, or a value is not finite.
 * @throws std::runtime_error if a joint does not exist, or has no actuator.
 */
void Simulator::set_joint_motor_commands(const std::vector<std::string>& jointnames,
                                         const VectorXd& positions,
                                         const VectorXd& velocities,
                                         const VectorXd& forces,
                                         const VectorXd& kp,
                                         const VectorXd& kd)
{
    const auto model = impl_->use_model();
    check_joint_values(jointnames, positions, "set_joint_motor_commands");
    check_joint_values(jointnames, velocities, "set_joint_motor_commands");
    check_joint_values(jointnames, forces, "set_joint_motor_commands");
    check_joint_values(jointnames, kp, "set_joint_motor_commands");
    check_joint_values(jointnames, kd, "set_joint_motor_commands");
    const std::vector<int> motors = impl_->_motors_of(jointnames);
    std::vector<Impl::MotorCommand> commands;
    for (Eigen::Index i = 0; i < positions.size(); i++)
        commands.push_back({positions(i), velocities(i), forces(i), kp(i), kd(i)});
    impl_->motor_command(motors, commands);
}


/**
 * @brief get_joint_forces
 * @param jointnames Vector of joint names to query
 * @return VectorXd containing the applied forces/torques for all specified joints
 *
 * Returns the actual forces/torques currently being applied to the specified joints
 * by their respective actuators. The order of returned values matches the order
 * of joint names in the input vector.
 *
 * Example usage:
 * @code
 * std::vector<std::string> joints = {"joint1", "joint2", "joint3"};
 * VectorXd torques = robot.get_joint_forces(joints);
 * std::cout << "Joint torques: " << torques.transpose() << std::endl;
 * @endcode
 *
 * @note Forces are in Newtons (prismatic joints), torques in Newton-meters (revolute joints)
 * @see set_joint_target_forces()
 * @see get_joint_positions()
 * @see get_joint_velocities()
 */
VectorXd Simulator::get_joint_forces(const std::vector<std::string>& jointnames) const
{
    const auto model = impl_->use_model();
    // All the values come from the same simulation step
    return impl_->read_state([&](const mjData* d) {
        const int n = jointnames.size();
        VectorXd joint_forces(n);
        for (int i = 0; i < n; i++)
            joint_forces(i) = impl_->_get_joint_force(d, jointnames.at(i));
        return joint_forces;
    });
}

/**
 * @brief get_joint_gravity_forces
 * @param jointnames Vector of joint names to query
 * @return g(q) of the joints: the forces (N) or torques (Nm) that hold the current positions
 *         against gravity, with zero velocities (e.g., to compare with a dynamic model)
 *
 * It is computed from the positions that get_joint_positions() returns, with the whole model
 * (for a floating base, the rows of its joints). Contacts are not included: the weight carried by
 * the feet, or by an object held by the robot, is not in g(q).
 *
 * @see get_joint_forces() for the forces of the actuators
 * @see get_joint_bias_forces() for the forces with the current velocities
 */
VectorXd Simulator::get_joint_gravity_forces(const std::vector<std::string>& jointnames) const
{
    const auto model = impl_->use_model();
    return impl_->_get_joint_gravity_forces(jointnames);
}

/**
 * @brief The Coriolis, centrifugal and gravity forces of the joints
 * @param jointnames Names of the joints (hinge or slide)
 * @return h(q, q_dot) = C(q, q_dot)*q_dot + g(q), in the order of the names, in N or Nm, for the current positions and
 *         velocities
 *
 * With get_mass_matrix(), it is the dynamics of the joints: M(q)*q_dot_dot + h(q, q_dot) = tau. In tau are the forces of
 * the actuators (get_joint_forces()), and also what h does not include: the damping, the friction and the springs of
 * the joints, and the contacts.
 *
 * For example, to compare them with the dynamic model of a robot, or for a computed torque control:
 * @code
 * const VectorXd tau = sim.get_mass_matrix(joints)*u + sim.get_joint_bias_forces(joints);
 * sim.set_joint_target_forces(joints, tau);  // with <motor> actuators, the accelerations are u
 * @endcode
 *
 * @throws std::runtime_error If no model is loaded, or it has no joint with one of the names
 * @throws std::invalid_argument If a joint is not a hinge or a slide joint
 * @see get_joint_gravity_forces() for g(q)
 */
VectorXd Simulator::get_joint_bias_forces(const std::vector<std::string>& jointnames) const
{
    const auto model = impl_->use_model();
    return impl_->_get_joint_bias_forces(jointnames);
}

/**
 * @brief The mass matrix of the joints
 * @param jointnames Names of the joints (hinge or slide)
 * @return M(q), symmetric and positive definite, with a row and a column per joint in the order of the names, for the
 *         current positions
 *
 * It includes the armature of the joints (the inertia of the rotors of the motors, in the XML model), which many dynamic
 * models do not have: it adds to the diagonal.
 *
 * It has only the rows and the columns of the given joints. If other joints move them (e.g., a floating base, or the
 * first joints of an arm), the accelerations of the others also need forces, which are not in this matrix.
 *
 * @throws std::runtime_error If no model is loaded, or it has no joint with one of the names
 * @throws std::invalid_argument If a joint is not a hinge or a slide joint
 * @see get_joint_bias_forces()
 */
MatrixXd Simulator::get_mass_matrix(const std::vector<std::string>& jointnames) const
{
    const auto model = impl_->use_model();
    return impl_->_get_mass_matrix(jointnames);
}

/**
 * @brief Pose of a site in the world
 * @param objectname Name of the site.
 * @return The pose, a unit dual quaternion.
 * @throws std::runtime_error If no model is loaded, or it has no site with that name
 */
DQ Simulator::get_site_pose(const std::string &objectname) const
{
    const auto model = impl_->use_model();
    return impl_->read_state([&](const mjData* d) { return impl_->_get_site_pose(d, objectname); });
}

/**
 * @brief Move a site to a pose in the world
 * @param objectname Name of the site.
 * @param pose The new pose, a unit dual quaternion.
 *
 * The pose is stored relative to the parent body of the site: a site in the worldbody stays fixed in
 * the world, and a site on a link of a robot moves with that link.
 *
 * @throws std::runtime_error If the pose is not a unit dual quaternion, no model is loaded, or it has
 *         no site with that name
 */
void Simulator::set_site_pose(const std::string &objectname, const DQ &pose)
{
    // For C++20
    // std::string function_name = static_cast<std::string>(std::source_location::current().function_name());
    std::string function_name = {"Simulator::set_site_pose"};
    if (!is_unit_pose(pose))
        throw std::runtime_error(function_name + ". The pose must be a unit dual quaternion!");
    const auto model = impl_->use_model();
    impl_->modify_state([&]() { impl_->_set_site_pose(objectname, pose); });
}

/**
 * @brief The names of the sensors of the model (MuJoCo `<sensor>` elements, and the sensors added
 *        with SceneBuilder::add_imu(), ...), in the order of the model.
 */
std::vector<std::string> Simulator::get_sensor_names() const
{
    const auto model = impl_->use_model();
    std::vector<std::string> names;
    for (int s = 0; s < impl_->m_->nsensor; s++)
        if (const char* name = mj_id2name(impl_->m_, mjOBJ_SENSOR, s))
            names.push_back(name);
    return names;
}

/**
 * @brief The values of a sensor, by its name: any MuJoCo sensor (e.g., jointpos, framelinvel, touch),
 *        as MuJoCo computes it, also while the simulation runs
 * @param sensorname Name of the sensor (the name of the `<sensor>` element).
 * @return Its values (e.g., 3 for an accelerometer, 4 for a framequat: w, x, y, z).
 *
 * The values are those of the last step of the simulation. For IMUs, force/torque sensors, touch
 * sensors and rangefinders, the typed methods (get_imu_orientation(), get_wrench(), ...) return them
 * as DQ Robotics types, addressed by the site of the sensor.
 * @throws std::runtime_error If there is no sensor with that name
 */
VectorXd Simulator::get_sensor_data(const std::string& sensorname) const
{
    const auto model = impl_->use_model();
    const int id = impl_->_get_sensor_id(sensorname, error_msg_layout_ + "get_sensor_data");
    return impl_->read_state([&](const mjData* d) {
        const mjtNum* data = impl_->_sensor_data(d, id);
        return VectorXd(Map<const VectorXd>(data, impl_->m_->sensor_dim[id]));
    });
}

/**
 * @brief The orientation of an IMU in the world (a MuJoCo framequat sensor on its site)
 * @param sitename The site of the IMU (e.g., added with SceneBuilder::add_imu()).
 * @return A unit quaternion: the rotation from the world to the frame of the IMU.
 * @throws std::runtime_error If there is no such site, or it has no framequat sensor (in the world)
 */
DQ Simulator::get_imu_orientation(const std::string& sitename) const
{
    const auto model = impl_->use_model();
    const int id = impl_->_get_site_sensor_id(sitename, mjSENS_FRAMEQUAT, "IMU (framequat)",
                                              error_msg_layout_ + "get_imu_orientation");
    return impl_->read_state([&](const mjData* d) {
        return rotation_from_mujoco(impl_->_sensor_data(d, id));
    });
}

/**
 * @brief The angular velocity measured by an IMU (a MuJoCo gyro sensor on its site)
 * @param sitename The site of the IMU.
 * @return A pure quaternion, in rad/s, expressed in the frame of the IMU (as a real gyroscope).
 * @throws std::runtime_error If there is no such site, or it has no gyro sensor
 */
DQ Simulator::get_imu_angular_velocity(const std::string& sitename) const
{
    const auto model = impl_->use_model();
    const int id = impl_->_get_site_sensor_id(sitename, mjSENS_GYRO, "IMU (gyro)",
                                              error_msg_layout_ + "get_imu_angular_velocity");
    return impl_->read_state([&](const mjData* d) {
        const mjtNum* w = impl_->_sensor_data(d, id);
        return DQ(0, w[0], w[1], w[2]);
    });
}

/**
 * @brief The linear acceleration measured by an IMU (a MuJoCo accelerometer on its site)
 * @param sitename The site of the IMU.
 * @return A pure quaternion, in m/s^2, expressed in the frame of the IMU. As a real accelerometer,
 *         it includes gravity: at rest it measures 9.81 m/s^2 upwards, and in free fall zero.
 * @note On a FIXED or KINEMATIC body it measures only gravity, also while the program moves the body.
 * @throws std::runtime_error If there is no such site, or it has no accelerometer
 */
DQ Simulator::get_imu_linear_acceleration(const std::string& sitename) const
{
    const auto model = impl_->use_model();
    const int id = impl_->_get_site_sensor_id(sitename, mjSENS_ACCELEROMETER, "IMU (accelerometer)",
                                              error_msg_layout_ + "get_imu_linear_acceleration");
    return impl_->read_state([&](const mjData* d) {
        const mjtNum* a = impl_->_sensor_data(d, id);
        return DQ(0, a[0], a[1], a[2]);
    });
}

/**
 * @brief The wrench measured by a force/torque sensor (MuJoCo force and torque sensors on its site)
 * @param sitename The site of the sensor (e.g., added with
 *        SceneBuilder::add_force_torque_sensor()), on the body whose interaction with its
 *        parent body is measured.
 * @return The wrench f + E_*tau, in N and N·m, expressed in the frame of the site, at its origin: the
 *         force and the torque that the parent body exerts on the body of the site. E.g., a sensor
 *         at a wrist, with nothing in the hand, measures the weight of what is below it, upwards.
 * @throws std::runtime_error If there is no such site, or it has no force or no torque sensor
 */
DQ Simulator::get_wrench(const std::string& sitename) const
{
    const auto model = impl_->use_model();
    const std::string function_name = error_msg_layout_ + "get_wrench";
    const int force_id = impl_->_get_site_sensor_id(sitename, mjSENS_FORCE, "force", function_name);
    const int torque_id = impl_->_get_site_sensor_id(sitename, mjSENS_TORQUE, "torque", function_name);
    return impl_->read_state([&](const mjData* d) {
        const mjtNum* f = impl_->_sensor_data(d, force_id);
        const mjtNum* tau = impl_->_sensor_data(d, torque_id);
        return DQ(0, f[0], f[1], f[2], 0, tau[0], tau[1], tau[2]);  // f + E_*tau
    });
}

/**
 * @brief The normal force measured by a touch sensor (a MuJoCo touch sensor on its site)
 * @param sitename The site of the sensor (e.g., added with SceneBuilder::add_touch_sensor()):
 *        the contacts inside its volume are measured.
 * @return The sum of the normal forces of those contacts, in N (zero without contact).
 * @throws std::runtime_error If there is no such site, or it has no touch sensor
 */
double Simulator::get_touch(const std::string& sitename) const
{
    const auto model = impl_->use_model();
    const int id = impl_->_get_site_sensor_id(sitename, mjSENS_TOUCH, "touch", error_msg_layout_ + "get_touch");
    return impl_->read_state([&](const mjData* d) { return impl_->_sensor_data(d, id)[0]; });
}

/**
 * @brief The distance measured by a rangefinder (a MuJoCo rangefinder on its site)
 * @param sitename The site of the rangefinder (e.g., added with
 *        SceneBuilder::add_rangefinder()), which measures along its z axis.
 * @return The distance to the first geometry along the z axis of the site, in m, or -1 if there is
 *         none. Geometries of the body of the site are not seen.
 * @throws std::runtime_error If there is no such site, or it has no rangefinder
 */
double Simulator::get_range(const std::string& sitename) const
{
    const auto model = impl_->use_model();
    const int id = impl_->_get_site_sensor_id(sitename, mjSENS_RANGEFINDER, "rangefinder",
                                              error_msg_layout_ + "get_range");
    return impl_->read_state([&](const mjData* d) { return impl_->_sensor_data(d, id)[0]; });
}


/**
 * @brief The names of the cameras of the model (MuJoCo `<camera>` elements, and the cameras added
 *        with SceneBuilder::add_camera()), in the order of the model.
 */
std::vector<std::string> Simulator::get_camera_names() const
{
    const auto model = impl_->use_model();
    std::vector<std::string> names;
    for (int c = 0; c < impl_->m_->ncam; c++)
        if (const char* name = mj_id2name(impl_->m_, mjOBJ_CAMERA, c))
            names.push_back(name);
    return names;
}

/**
 * @brief Start rendering a camera: a camera thread renders its images offscreen, at its rate, and
 *        get_camera_image() returns the latest one. Starting it again changes its settings.
 * @param cameraname Name of a camera of the model (see get_camera_names()).
 * @param rate_hz Images per second (in wall-clock time), at most 500. If the computer cannot render
 *        them that fast, images are skipped: the count of the images tells how many were rendered.
 * @param with_depth Also read the depth of each pixel, as distances in meters.
 * @param quality FULL (as the viewer, the default) or FAST (without shadows, reflections and skybox). The renderer is that
 *        of set_image_renderer(), for all the cameras.
 *
 * The size of the images is the resolution of the camera in the model (set by add_camera(), or the
 * resolution attribute of a `<camera>`), or 640x480 if it has none. A camera looks along the -z axis
 * of its frame, with x to the right of the image and y up, and its fovy is the vertical field of view.
 *
 * The camera thread has its own OpenGL context: a hidden window in WINDOW mode, and EGL in HEADLESS
 * mode (no display needed; it needs a library built with EGL). It holds the physics lock only to
 * copy the state (a few microseconds), so the cameras do not delay the simulation. Call it from the
 * main thread (the one that loaded the model).
 *
 * @throws std::invalid_argument If there is no such camera, or the rate is not in (0, 500]
 * @throws std::runtime_error If the OpenGL context of the cameras cannot be created (e.g., HEADLESS
 *         mode without EGL)
 */
void Simulator::start_camera(const std::string& cameraname, const double& rate_hz, const bool& with_depth,
                             const CAMERA_QUALITY& quality)
{
    _check_model();
    impl_->_camera_renderer().start_camera(cameraname, rate_hz, with_depth, quality);
}

/**
 * @brief Stop rendering a camera (its last image is discarded). Call it from the main thread.
 * @throws std::invalid_argument If the camera is not started
 */
void Simulator::stop_camera(const std::string& cameraname)
{
    _check_model();
    if (!impl_->cameras_)
        throw std::invalid_argument(error_msg_layout_ + "stop_camera. The camera \"" + cameraname
                                    + "\" is not started.");
    impl_->cameras_->stop_camera(cameraname);
}

/**
 * @brief The latest image of a started camera, also while the simulation runs
 * @return The image: rgb (and depth) with rows from top to bottom, as a ROS sensor_msgs/Image; the
 *         simulation time of the state it shows; and its count (zero before the first image). Read
 *         it again when the count changes, e.g., to publish each image once.
 * @throws std::runtime_error If the camera is not started
 */
Simulator::CameraImage Simulator::get_camera_image(const std::string& cameraname) const
{
    const auto model = impl_->use_model();
    if (!impl_->cameras_)
        throw std::runtime_error(error_msg_layout_ + "get_camera_image. The camera \"" + cameraname
                                 + "\" is not started (start_camera()).");
    return impl_->cameras_->get_image(cameraname);
}

/**
 * @brief Get the points that a depth camera sees: those of its latest image
 * @param cameraname Name of a camera started with depth: start_camera(cameraname, rate_hz, true).
 * @param stride Take a pixel of every stride rows and columns: with 4, there are 16 times fewer points.
 * @return The points in the world, with the pose that the camera had in that image, and their colors. The sky and the horizon have
 *         no points. It is empty until the first image.
 *
 * To draw them, see add_point_cloud(). They have no noise, unlike those of a real camera.
 *
 * @throws std::invalid_argument If the stride is not positive
 * @throws std::runtime_error If the camera is not started, or was started without depth
 */
Simulator::PointCloud Simulator::get_camera_point_cloud(const std::string& cameraname, const int& stride) const
{
    const auto model = impl_->use_model();
    const std::string function_name = error_msg_layout_ + "get_camera_point_cloud";
    if (stride < 1)
        throw std::invalid_argument(function_name + ". The stride must be positive.");
    if (!impl_->cameras_)
        throw std::runtime_error(function_name + ". The camera \"" + cameraname + "\" is not started (start_camera()).");
    CameraRenderer::Lens lens;
    const CameraImage image = impl_->cameras_->get_image(cameraname, &lens);
    PointCloud cloud;
    cloud.time = image.time;
    if (image.count == 0)
        return cloud;
    if (image.depth.empty())
        throw std::runtime_error(function_name + ". The camera \"" + cameraname + "\" was started without depth.");
    const Vector3d position(lens.position.data()), right(lens.right.data()), up(lens.up.data()), forward(lens.forward.data());
    const Eigen::Index most = static_cast<Eigen::Index>((image.width + stride - 1)/stride)*((image.height + stride - 1)/stride);
    cloud.points.resize(3, most);
    cloud.colors.resize(3, most);
    Eigen::Index n = 0;
    for (int row = stride/2; row < image.height; row += stride)
        for (int col = stride/2; col < image.width; col += stride)
        {
            const int i = image.width*row + col;
            const double distance = image.depth[i];
            const double x = lens.left + (col + 0.5)/image.width*(lens.right_side - lens.left);
            const double y = lens.top - (row + 0.5)/image.height*(lens.top - lens.bottom);
            const double scale = lens.orthographic ? 1 : distance/lens.near_distance;
            const Vector3d from_camera = distance*forward + scale*(x*right + y*up);
            if (std::max(from_camera.head<2>().norm(), std::abs(from_camera.z())) > lens.horizon)
                continue;  // the sky
            cloud.points.col(n) = position + from_camera;
            cloud.colors.col(n) = Vector3d(image.rgb[3*i], image.rgb[3*i + 1], image.rgb[3*i + 2])/255;
            n++;
        }
    cloud.points.conservativeResize(3, n);
    cloud.colors.conservativeResize(3, n);
    return cloud;
}

/**
 * @brief Show or hide the floating window of a camera in the GUI, with its images or its depth
 * @param cameraname Name of a camera of the model (see get_camera_names()).
 * @param flag true to open the window, false to close it.
 * @param show_depth true to show the depth, in gray, instead of the colors.
 * @param show_controls false to hide the controls below the image, so that it has more room. They are seen while the mouse is over the window.
 *
 * The user can also open and close it in the GUI (View > Camera windows). It needs no start_camera(): the
 * camera is then rendered for the window, 30 times per second. If the program started the camera, the
 * window shows the same images that get_camera_image() returns.
 *
 * Call it from the main thread, after load_model(), which closes the windows, and with the GUI enabled. It
 * has no effect in HEADLESS mode, or without the GUI.
 *
 * @throws std::invalid_argument If there is no such camera
 */
void Simulator::set_camera_window(const std::string& cameraname, const bool& flag, const bool& show_depth, const bool& show_controls)
{
    _check_model();
    if (mj_name2id(impl_->m_, mjOBJ_CAMERA, cameraname.c_str()) < 0)
        throw std::invalid_argument(error_msg_layout_ + "set_camera_window. There is no camera \"" + cameraname
                                    + "\" in the model.");
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (impl_->gui_)
    {
        impl_->gui_->show_camera_window(cameraname, flag);
        if (flag)
            impl_->gui_->show_camera_depth(cameraname, show_depth, show_controls);
    }
}

/**
 * @brief Change the resolution of the images that the floating window of a camera shows, e.g., to see more details
 * @param cameraname Name of a camera of the model (see get_camera_names()).
 * @param width,height In pixels, up to 4096, or 0 and 0 for the resolution of the camera (the default).
 *
 * The camera of the model is not changed, nor the images of the program: while it uses the camera (start_camera()), the window shows its
 * images, with the resolution of the camera. The vertical field of view is the same, so other proportions show more or less at the sides.
 *
 * It can be called before set_camera_window(), and it is kept until another model is loaded. Call it from the main thread, after
 * load_model(), and with the GUI enabled. It has no effect in HEADLESS mode, or without the GUI.
 *
 * @throws std::invalid_argument If there is no such camera, or the resolution is out of range
 */
void Simulator::set_camera_window_resolution(const std::string& cameraname, const int& width, const int& height)
{
    const std::string function_name = error_msg_layout_ + "set_camera_window_resolution";
    _check_model();
    if (mj_name2id(impl_->m_, mjOBJ_CAMERA, cameraname.c_str()) < 0)
        throw std::invalid_argument(function_name + ". There is no camera \"" + cameraname + "\" in the model.");
    if ((width != 0 || height != 0) && (std::min(width, height) < 1 || std::max(width, height) > 4096))
        throw std::invalid_argument(function_name + ". The width and the height must be between 1 and 4096, or both 0.");
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (impl_->gui_)
        impl_->gui_->set_camera_window_resolution(cameraname, width, height);
}

/**
 * @brief Divide the 3D view of the GUI, to show at the same time what some cameras of the model see
 * @param layout See LAYOUT. LAYOUT::SINGLE is the 3D view alone.
 * @param cameranames The cameras of the other views, from left to right and from top to bottom (see get_camera_names()). A view without a
 *        name, or with an empty one, keeps the camera that it had, or takes the next one of the model that is not shown. It is empty if
 *        there are no more cameras, until one is added.
 *
 * The 3D view is always the first one, in the top-left corner, and the only one where the objects are selected and moved. The others are
 * as the windows of set_camera_window(): their cameras are rendered 30 times per second while they are shown, without start_camera(), with
 * the renderer of set_camera_renderer() and the resolution of set_camera_window_resolution(). The user can also choose the layout in the GUI
 * (View > Layout) and the camera of each view, and drag the lines between them.
 *
 * The layout is kept when another model is loaded, with its cameras. It is only of the window: it is not saved with the model. Call it from the
 * main thread, after load_model(), and with the GUI enabled. It has no effect in HEADLESS mode, or without the GUI.
 *
 * @throws std::invalid_argument If there is no camera with one of the names, or there are more names than views
 */
void Simulator::set_view_layout(const LAYOUT& layout, const std::vector<std::string>& cameranames)
{
    const std::string function_name = error_msg_layout_ + "set_view_layout";
    _check_model();
    for (const std::string& name : cameranames)
        if (!name.empty() && mj_name2id(impl_->m_, mjOBJ_CAMERA, name.c_str()) < 0)
            throw std::invalid_argument(function_name + ". There is no camera \"" + name + "\" in the model.");
    if (cameranames.size() > MujocoGui::cameras_of(layout))
        throw std::invalid_argument(function_name + ". This layout shows " + std::to_string(MujocoGui::cameras_of(layout))
                                    + " cameras, and " + std::to_string(cameranames.size()) + " were given.");
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (impl_->gui_)
        impl_->gui_->set_view_layout(impl_->m_, layout, cameranames);
}

/**
 * @brief How the 3D view is divided (see set_view_layout()), including a change made in the GUI
 */
Simulator::LAYOUT Simulator::get_view_layout() const
{
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    return impl_->gui_ ? impl_->gui_->view_layout() : LAYOUT::SINGLE;
}

/**
 * @brief The cameras of the views of set_view_layout(), from left to right and from top to bottom. The name of an empty view is empty.
 */
std::vector<std::string> Simulator::get_view_layout_cameras() const
{
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    return impl_->gui_ && impl_->model_loaded_ ? impl_->gui_->view_layout_cameras(impl_->m_) : std::vector<std::string>();
}

/**
 * @brief Add a reference frame that is drawn in the viewer
 * @param name Unique name of the frame. It is also shown as a label at its origin.
 * @param axis_length Length of each axis arrow in meters.
 * @param axis_width Width (radius) of each axis arrow in meters.
 * @param opacity Between 0 (invisible) and 1 (opaque). Use different values to tell frames apart,
 *        e.g., 1.0 for a measured pose and 0.4 for a desired pose.
 * @param show_label Show the name of the frame at its origin.
 *
 * Reference frames do not need to be declared in the XML model, and they are only drawn:
 * they are not part of the simulation (no physics, no collisions) and do not affect it.
 * The frame starts at the world origin; move it with set_reference_frame_pose().
 * The axes are drawn as arrows: x in red, y in green, and z in blue.
 *
 * Example usage:
 * @code
 * sim.add_reference_frame("x_desired", 0.15, 0.005, 0.4);
 * while (!sim.should_close_window()) {
 *     sim.set_reference_frame_pose("x_desired", x_desired);
 *     ...
 * }
 * @endcode
 *
 * @note A model does not need to be loaded. In HEADLESS mode the frames are stored but not drawn.
 * @throws std::invalid_argument if the name is empty or already used, or if a size or the
 *         opacity is out of range.
 */
void Simulator::add_reference_frame(const std::string& name,
                                    const double& axis_length,
                                    const double& axis_width,
                                    const double& opacity,
                                    const bool& show_label)
{
    const std::string function_name = error_msg_layout_ + "add_reference_frame";
    if (name.empty())
        throw std::invalid_argument(function_name + ". The name cannot be empty.");
    std::lock_guard<std::mutex> lock(impl_->reference_frames_mutex_);
    if (impl_->_is_replayed(&Impl::ReplayNames::frames, name))
        return;
    if (impl_->reference_frames_.count(name))
        throw std::invalid_argument(function_name + ". The reference frame \"" + name + "\" already exists.");
    if (axis_length <= 0 || axis_width <= 0)
        throw std::invalid_argument(function_name + ". The axis length and width must be positive.");
    if (opacity < 0 || opacity > 1)
        throw std::invalid_argument(function_name + ". The opacity must be between 0 and 1.");

    Impl::ReferenceFrame frame;
    frame.axis_length = axis_length;
    frame.axis_width = axis_width;
    frame.opacity = static_cast<float>(opacity);
    frame.show_label = show_label;
    impl_->reference_frames_.emplace(name, frame);
    impl_->drawings_version_++;
}

/**
 * @brief Set the pose of a reference frame added with add_reference_frame()
 * @param name Name of the frame.
 * @param pose Unit dual quaternion with the pose of the frame in the world.
 * @throws std::runtime_error if the frame does not exist or the pose is not a unit dual quaternion.
 */
void Simulator::set_reference_frame_pose(const std::string& name, const DQ& pose)
{
    const std::string function_name = error_msg_layout_ + "set_reference_frame_pose";
    if (impl_->_is_replayed(&Impl::ReplayNames::frames, name))
        return;
    std::unique_lock<std::mutex> lock(impl_->reference_frames_mutex_);
    auto it = impl_->reference_frames_.find(name);
    if (it == impl_->reference_frames_.end())
        throw std::runtime_error(function_name + ". The reference frame \"" + name
                                 + "\" does not exist. Add it with add_reference_frame() first.");
    if (!is_unit_pose(pose))
        throw std::runtime_error(function_name + ". The pose must be a unit dual quaternion!");

    Impl::ReferenceFrame& frame = it->second;
    frame.set_pose(pose);
    impl_->frame_poses_version_++;
    const std::array<mjtNum, 3> p = {frame.pos[0], frame.pos[1], frame.pos[2]};
    lock.unlock();

    impl_->_update_frame_trails(name, p.data());
}

/**
 * @brief Get the pose of a reference frame, as last set with set_reference_frame_pose()
 * @param name Name of the frame.
 * @return Unit dual quaternion with the pose of the frame in the world (identity if never set).
 * @throws std::runtime_error if the frame does not exist.
 */
DQ Simulator::get_reference_frame_pose(const std::string& name) const
{
    std::lock_guard<std::mutex> lock(impl_->reference_frames_mutex_);
    auto it = impl_->reference_frames_.find(name);
    if (it == impl_->reference_frames_.end())
        throw std::runtime_error(error_msg_layout_ + "get_reference_frame_pose. The reference frame \""
                                 + name + "\" does not exist.");
    return it->second.pose;
}

/**
 * @brief Remove a reference frame added with add_reference_frame(). Its trails (see add_trail_trajectory()) stay
 *        drawn, but they do not grow anymore.
 * @param name Name of the frame.
 * @throws std::runtime_error if the frame does not exist.
 */
void Simulator::remove_reference_frame(const std::string& name)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::frames, name))
        return;
    impl_->drawings_version_++;
    {
        std::lock_guard<std::mutex> lock(impl_->reference_frames_mutex_);
        if (impl_->reference_frames_.erase(name) == 0)
            throw std::runtime_error(error_msg_layout_ + "remove_reference_frame. The reference frame \""
                                     + name + "\" does not exist.");
    }
    impl_->particles_.update_sources([&name](const Particles::Source& source) {
        return source.source != TRAIL_SOURCE::REFERENCE_FRAME || source.source_name != name;
    });
    std::lock_guard<std::mutex> lock(impl_->trajectories_mutex_);
    for (auto& [trajectory_name, t] : impl_->trajectories_)
        if (t.source == TRAIL_SOURCE::REFERENCE_FRAME && t.source_name == name)
            t.has_source = false;
}

/**
 * @brief Add a trajectory: a line through fixed points, only drawn in the viewer
 * @param name Unique name of the trajectory (also among the trails).
 * @param points Positions in the world (pure quaternions, e.g., x.translation()), at least two.
 * @param rgba Red, green, blue and opacity, from 0 to 1, e.g., {1, 0, 0, 0.5}.
 * @param line_width In pixels.
 *
 * Use it for a path that is known, e.g., the desired one. As the reference frames, a trajectory is not
 * part of the simulation, does not need a model, and stays after load_model() and reset_simulation().
 * In HEADLESS mode it is stored but not drawn, and it is not in the images of the cameras.
 *
 * Example usage:
 * @code
 * std::vector<DQ> circle;
 * for (int i = 0; i <= 100; i++)
 *     circle.push_back(0.4*i_ + 0.2*cos(2*M_PI*i/100)*j_ + (0.4 + 0.2*sin(2*M_PI*i/100))*k_);
 * sim.add_trajectory("desired", circle);
 * @endcode
 *
 * @throws std::invalid_argument if the name is empty or already used, a point is not a pure
 *         quaternion, there are fewer than two, or the color or the line width is out of range.
 */
void Simulator::add_trajectory(const std::string& name,
                               const std::vector<DQ>& points,
                               const Vector4d& rgba,
                               const double& line_width)
{
    const std::string function_name = error_msg_layout_ + "add_trajectory";
    Impl::Trajectory trajectory;
    impl_->_set_trajectory_style(trajectory, rgba, line_width, function_name);
    if (points.size() < 2)
        throw std::invalid_argument(function_name + ". A trajectory needs at least two points.");
    for (const DQ& p : points)
    {
        const auto& q = p.q;
        if (!q.allFinite() || std::abs(q(0)) > DQ_threshold || q.tail(4).cwiseAbs().maxCoeff() > DQ_threshold)
            throw std::invalid_argument(function_name + ". The points must be pure quaternions (e.g., the "
                                                        "translation() of a pose).");
        trajectory.points.push_back({q(1), q(2), q(3)});
    }
    std::lock_guard<std::mutex> lock(impl_->trajectories_mutex_);
    impl_->_insert_trajectory(name, std::move(trajectory), function_name);
}

/**
 * @brief Add a trail: the line that a body, a site or a reference frame leaves as it moves, only drawn in
 *        the viewer
 * @param name Unique name of the trail (also among the trajectories).
 * @param source_name Name of the body, the site or the reference frame.
 * @param source What source_name is: TRAIL_SOURCE::BODY, SITE or REFERENCE_FRAME.
 * @param max_points Size of the buffer, at least 2: when the trail is full, its oldest point is removed
 *        before a new one is added.
 * @param min_distance Distance between two consecutive points, in meters: a point is added when the
 *        source is at least this far from the last one. With 0, each time it moves.
 * @param rgba Red, green, blue and opacity, from 0 to 1, e.g., {1, 0, 0, 0.5}.
 * @param line_width In pixels.
 *
 * With the defaults, the trail shows about the last meter of the motion (500 points, 2 mm apart).
 *
 * The trail of a body or a site grows at each simulation step (whatever the frame rate), and when the
 * program moves it (e.g., set_joint_positions()); that of a reference frame, at each
 * set_reference_frame_pose(). reset_simulation() clears the trails. After another jump, a line joins
 * both positions, unless clear_trajectory() is called.
 *
 * If the source is removed, the trail stays but does not grow anymore. load_model() removes the trails
 * of the bodies and sites of the previous model.
 *
 * Example usage:
 * @code
 * sim.add_trail_trajectory("x_trail", "end_effector", Simulator::TRAIL_SOURCE::SITE);
 * @endcode
 *
 * @throws std::invalid_argument if the name is empty or already used, or max_points, min_distance, the
 *         color or the line width is out of range.
 * @throws std::runtime_error if the source does not exist.
 */
void Simulator::add_trail_trajectory(const std::string& name,
                                     const std::string& source_name,
                                     const TRAIL_SOURCE& source,
                                     const int& max_points,
                                     const double& min_distance,
                                     const Vector4d& rgba,
                                     const double& line_width)
{
    const std::string function_name = error_msg_layout_ + "add_trail_trajectory";
    Impl::Trajectory trail;
    impl_->_set_trajectory_style(trail, rgba, line_width, function_name);
    impl_->_set_trail_length(trail, max_points, min_distance, function_name);
    trail.is_trail = true;
    trail.has_source = true;
    trail.source = source;
    trail.source_name = source_name;

    if (source == TRAIL_SOURCE::REFERENCE_FRAME)
    {
        {
            std::lock_guard<std::mutex> lock(impl_->reference_frames_mutex_);
            const auto it = impl_->reference_frames_.find(source_name);
            if (it == impl_->reference_frames_.end())
                throw std::runtime_error(function_name + ". The reference frame \"" + source_name
                                         + "\" does not exist. Add it with add_reference_frame() first.");
            trail.add_trail_point(it->second.pos, impl_->trails_time_);
        }
        std::lock_guard<std::mutex> lock(impl_->trajectories_mutex_);
        impl_->_insert_trajectory(name, std::move(trail), function_name);
        return;
    }

    const auto model = impl_->use_model();
    const bool is_body = source == TRAIL_SOURCE::BODY;
    std::lock_guard<std::mutex> physics_lock(impl_->physics_mutex_);
    trail.source_id = mj_name2id(impl_->m_, is_body ? mjOBJ_BODY : mjOBJ_SITE, source_name.c_str());
    if (trail.source_id < 0)
        throw std::runtime_error(function_name + ". The " + (is_body ? "body" : "site") + " \"" + source_name
                                 + "\" does not exist in the model.");
    trail.add_trail_point(impl_->_trail_position(trail, impl_->d_), impl_->d_->time);
    std::lock_guard<std::mutex> lock(impl_->trajectories_mutex_);
    impl_->_insert_trajectory(name, std::move(trail), function_name);
}

/**
 * @brief Get the points of a trajectory or a trail, from the oldest to the newest
 * @return Positions in the world, as pure quaternions.
 * @throws std::runtime_error if the trajectory does not exist.
 */
std::vector<DQ> Simulator::get_trajectory(const std::string& name) const
{
    std::lock_guard<std::mutex> lock(impl_->trajectories_mutex_);
    std::vector<DQ> points;
    for (const auto& p : impl_->_trajectory(name, error_msg_layout_ + "get_trajectory").points)
        points.push_back(DQ(0, p[0], p[1], p[2]));
    return points;
}

/**
 * @brief Remove the points of a trajectory or a trail. A trail starts again from where its source is
 *        when it next moves.
 * @throws std::runtime_error if the trajectory does not exist.
 */
void Simulator::clear_trajectory(const std::string& name)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::trajectories, name))
        return;
    impl_->drawings_version_++;
    std::lock_guard<std::mutex> lock(impl_->trajectories_mutex_);
    impl_->_trajectory(name, error_msg_layout_ + "clear_trajectory").clear();
}

/**
 * @brief Remove a trajectory or a trail
 * @throws std::runtime_error if the trajectory does not exist.
 */
void Simulator::remove_trajectory(const std::string& name)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::trajectories, name))
        return;
    impl_->drawings_version_++;
    std::lock_guard<std::mutex> lock(impl_->trajectories_mutex_);
    impl_->_trajectory(name, error_msg_layout_ + "remove_trajectory");  // throws if it does not exist
    impl_->trajectories_.erase(name);
}

/**
 * @brief The names of the trajectories and the trails. Those of the trails that were added in the GUI are gui:body: or
 *        gui:site:, and the name of the body or of the site.
 */
std::vector<std::string> Simulator::get_trajectory_names() const
{
    std::lock_guard<std::mutex> lock(impl_->trajectories_mutex_);
    std::vector<std::string> names;
    for (const auto& [name, t] : impl_->trajectories_)
        names.push_back(name);
    return names;
}

/**
 * @brief Change the color and the width of a trajectory or a trail
 * @param name Name of the trajectory.
 * @param rgba Red, green, blue and opacity, between 0 and 1.
 * @param line_width In pixels.
 * @throws std::runtime_error If the trajectory does not exist
 * @throws std::invalid_argument If the color or the width are not valid
 */
void Simulator::set_trajectory_style(const std::string& name, const Vector4d& rgba, const double& line_width)
{
    impl_->drawings_version_++;
    const std::string function_name = error_msg_layout_ + "set_trajectory_style";
    std::lock_guard<std::mutex> lock(impl_->trajectories_mutex_);
    impl_->_set_trajectory_style(impl_->_trajectory(name, function_name), rgba, line_width, function_name);
}

/**
 * @brief Show or hide a trajectory or a trail. A hidden trail keeps growing.
 * @throws std::runtime_error If the trajectory does not exist
 */
void Simulator::set_trajectory_visible(const std::string& name, const bool& flag)
{
    impl_->drawings_version_++;
    std::lock_guard<std::mutex> lock(impl_->trajectories_mutex_);
    impl_->_trajectory(name, error_msg_layout_ + "set_trajectory_visible").hidden = !flag;
}

/**
 * @brief Whether a trajectory or a trail is shown, including a change made in the GUI
 * @throws std::runtime_error If the trajectory does not exist
 */
bool Simulator::is_trajectory_visible(const std::string& name) const
{
    std::lock_guard<std::mutex> lock(impl_->trajectories_mutex_);
    return !impl_->_trajectory(name, error_msg_layout_ + "is_trajectory_visible").hidden;
}

/**
 * @brief Show or hide all the trajectories and trails that there are now
 */
void Simulator::set_trajectories_visible(const bool& flag)
{
    impl_->drawings_version_++;
    std::lock_guard<std::mutex> lock(impl_->trajectories_mutex_);
    impl_->_for_each_trajectory([&](Impl::Trajectory& t) { t.hidden = !flag; });
}

/**
 * @brief Change how long a trail is
 * @param name Name of the trail.
 * @param max_points The points that it keeps, at least 2.
 * @param min_distance The distance between them, in meters. The trail is about max_points*min_distance long.
 * @throws std::runtime_error If the trail does not exist
 * @throws std::invalid_argument If it is not a trail, or a value is not valid
 */
void Simulator::set_trail_length(const std::string& name, const int& max_points, const double& min_distance)
{
    impl_->drawings_version_++;
    const std::string function_name = error_msg_layout_ + "set_trail_length";
    std::lock_guard<std::mutex> lock(impl_->trajectories_mutex_);
    Impl::Trajectory& trail = impl_->_trajectory(name, function_name);
    if (!trail.is_trail)
        throw std::invalid_argument(function_name + ". The trajectory \"" + name + "\" is not a trail.");
    impl_->_set_trail_length(trail, max_points, min_distance, function_name);
}

/**
 * @brief Change how a trail is drawn
 * @param name Name of the trail.
 * @param style TRAIL_STYLE::LINE, which is that of a new trail, or AIR: the air behind what moves, as that of a bullet in slow motion. It is
 *        a tube with rings, which bends what is behind it. The opacity of the trail is how much it is seen, and its color, a slight tint.
 * @param radius Only AIR: that of the tube where it starts, about that of what moves (m). It opens to about twice that.
 * @param duration Only AIR: the seconds of simulation until it vanishes. Its length is also that of the trail: see set_trail_length().
 *
 * AIR is drawn in the 3D view of the window, also in REALISTIC, but not in the images of the cameras or in the realistic images.
 *
 * @code
 * sim.add_trail_trajectory("trail", "ball", Simulator::TRAIL_SOURCE::BODY, 400, 0.03, {1, 1, 1, 0.8});
 * sim.set_trail_style("trail", Simulator::TRAIL_STYLE::AIR, 0.033, 0.3);
 * @endcode
 * @throws std::runtime_error If the trail does not exist
 * @throws std::invalid_argument If it is not a trail, or a value is not positive
 */
void Simulator::set_trail_style(const std::string& name, const TRAIL_STYLE& style, const double& radius, const double& duration)
{
    impl_->drawings_version_++;
    const std::string function_name = error_msg_layout_ + "set_trail_style";
    std::lock_guard<std::mutex> lock(impl_->trajectories_mutex_);
    Impl::Trajectory& trail = impl_->_trajectory(name, function_name);
    if (!trail.is_trail)
        throw std::invalid_argument(function_name + ". The trajectory \"" + name + "\" is not a trail.");
    impl_->_set_trail_style(trail, style, radius, duration, function_name);
}

/**
 * @brief Remove the points of all the trails, which start again from where their bodies, sites and reference frames are
 */
void Simulator::clear_trails()
{
    impl_->_clear_trails();
}

static void _check_intensity(const double& intensity, const std::string& function_name)
{
    if (!(intensity >= 0 && intensity <= 1))
        throw std::invalid_argument(function_name + ". The intensity must be from 0 to 1.");
}

/**
 * @brief Add smoke that comes out of a body, a site or a reference frame, only drawn in the viewer
 * @param name Unique name of the smoke.
 * @param source_name Name of the body, the site or the reference frame.
 * @param source What source_name is: TRAIL_SOURCE::BODY, SITE or REFERENCE_FRAME.
 * @param intensity How dense it is, from 0 (nothing) to 1 (what is behind is not seen). set_smoke_intensity() changes it.
 * @param size Size of the smoke where it comes out, up to 1 m. It grows as it rises.
 * @param duration How long it takes to vanish, up to 10 s.
 * @param rgb Its color.
 *
 * The smoke does not push anything, and goes through the objects. The images of the cameras also have it, unless
 * set_particles_in_cameras() removes it. It is removed with its source, and load_model() removes that of the bodies and the
 * sites of the previous model.
 *
 * Example usage:
 * @code
 * sim.add_smoke("fumes", "torch_tip", Simulator::TRAIL_SOURCE::SITE);
 * @endcode
 *
 * @throws std::invalid_argument if the name is empty or already used, or the intensity, the size, the duration or the color is
 *         out of range.
 * @throws std::runtime_error if the source does not exist.
 */
void Simulator::add_smoke(const std::string& name,
                          const std::string& source_name,
                          const TRAIL_SOURCE& source,
                          const double& intensity,
                          const double& size,
                          const double& duration,
                          const Vector3d& rgb)
{
    const std::string function_name = error_msg_layout_ + "add_smoke";
    if (name.empty())
        throw std::invalid_argument(function_name + ". The name cannot be empty.");
    _check_intensity(intensity, function_name);
    if (!(size > 0 && size <= 1) || !(duration > 0 && duration <= 10))
        throw std::invalid_argument(function_name + ". The size must be up to 1 m, and the duration up to 10 s, both positive.");
    if (!rgb.allFinite() || rgb.minCoeff() < 0 || rgb.maxCoeff() > 1)
        throw std::invalid_argument(function_name + ". The color must be between 0 and 1.");

    impl_->_check_source(source_name, source, function_name);
    Particles::Smoke smoke;
    smoke.source_name = source_name;
    smoke.source = source;
    smoke.size = static_cast<float>(size);
    smoke.duration = static_cast<float>(duration);
    smoke.intensity = static_cast<float>(intensity);
    for (int k = 0; k < 3; k++)
        smoke.rgb[k] = static_cast<float>(rgb(k));
    if (impl_->_is_replayed(&Impl::ReplayNames::smokes, name))
        return;
    if (!impl_->particles_.add_smoke(name, smoke))
        throw std::invalid_argument(function_name + ". The smoke \"" + name + "\" already exists.");
}

/**
 * @brief Change how dense the smoke that comes out is, also while the simulation runs. That in the air stays as it is
 * @param name Name of the smoke.
 * @param intensity From 0 (nothing comes out) to 1.
 * @throws std::invalid_argument if the intensity is out of range.
 * @throws std::runtime_error if the smoke does not exist.
 */
void Simulator::set_smoke_intensity(const std::string& name, const double& intensity)
{
    const std::string function_name = error_msg_layout_ + "set_smoke_intensity";
    _check_intensity(intensity, function_name);
    if (impl_->_is_replayed(&Impl::ReplayNames::smokes, name))
        return;
    if (!impl_->particles_.set_smoke_intensity(name, static_cast<float>(intensity)))
        throw std::runtime_error(function_name + ". The smoke \"" + name + "\" does not exist.");
}

/**
 * @throws std::runtime_error if the smoke does not exist.
 */
double Simulator::get_smoke_intensity(const std::string& name) const
{
    const auto smokes = impl_->particles_.smokes();
    const auto it = smokes.find(name);
    if (it == smokes.end())
        throw std::runtime_error(error_msg_layout_ + "get_smoke_intensity. The smoke \"" + name + "\" does not exist.");
    return it->second.intensity;
}

/**
 * @brief Choose whether smoke comes out. That in the air vanishes little by little
 * @throws std::runtime_error if the smoke does not exist.
 */
void Simulator::set_smoke_enabled(const std::string& name, const bool& flag)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::smokes, name))
        return;
    if (!impl_->particles_.set_smoke_enabled(name, flag))
        throw std::runtime_error(error_msg_layout_ + "set_smoke_enabled. The smoke \"" + name + "\" does not exist.");
}

/**
 * @throws std::runtime_error if the smoke does not exist.
 */
bool Simulator::is_smoke_enabled(const std::string& name) const
{
    const auto smokes = impl_->particles_.smokes();
    const auto it = smokes.find(name);
    if (it == smokes.end())
        throw std::runtime_error(error_msg_layout_ + "is_smoke_enabled. The smoke \"" + name + "\" does not exist.");
    return it->second.enabled;
}

/**
 * @brief Remove smoke. That in the air vanishes little by little
 * @throws std::runtime_error if the smoke does not exist.
 */
void Simulator::remove_smoke(const std::string& name)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::smokes, name))
        return;
    if (!impl_->particles_.remove_smoke(name))
        throw std::runtime_error(error_msg_layout_ + "remove_smoke. The smoke \"" + name + "\" does not exist.");
}

std::vector<std::string> Simulator::get_smoke_names() const
{
    std::vector<std::string> names;
    for (const auto& [name, smoke] : impl_->particles_.smokes())
        names.push_back(name);
    return names;
}

/**
 * @brief Add a flame that rises from a body, a site or a reference frame, only drawn in the viewer
 * @param name Unique name of the flame.
 * @param source_name Name of the body, the site or the reference frame.
 * @param source What source_name is: TRAIL_SOURCE::BODY, SITE or REFERENCE_FRAME.
 * @param intensity How high it is and how much it shines, from 0 (nothing) to 1. set_flame_intensity() changes it.
 * @param size Its width, up to 1 m. It is up to four times as high, depending on the intensity.
 * @param rgb Its color. It is lighter below and darker above: with {0.1, 0.4, 1}, it is that of a gas burner.
 *
 * It always rises along z, from the origin of its source, and leans back when a body or a site is moved by the physics. It burns nothing, gives no
 * heat, and does not light the objects. For its smoke, see add_smoke(). The images of the cameras also have it, unless
 * set_particles_in_cameras() removes it. It is removed with its source, as the smoke.
 *
 * Example usage:
 * @code
 * sim.add_flame("fire", "candle_top", Simulator::TRAIL_SOURCE::SITE, 0.6, 0.03);
 * @endcode
 *
 * @throws std::invalid_argument if the name is empty or already used, or the intensity, the size or the color is out of range.
 * @throws std::runtime_error if the source does not exist.
 */
void Simulator::add_flame(const std::string& name,
                          const std::string& source_name,
                          const TRAIL_SOURCE& source,
                          const double& intensity,
                          const double& size,
                          const Vector3d& rgb)
{
    const std::string function_name = error_msg_layout_ + "add_flame";
    if (name.empty())
        throw std::invalid_argument(function_name + ". The name cannot be empty.");
    _check_intensity(intensity, function_name);
    if (!(size > 0 && size <= 1))
        throw std::invalid_argument(function_name + ". The size must be positive and up to 1 m.");
    if (!rgb.allFinite() || rgb.minCoeff() < 0 || rgb.maxCoeff() > 1)
        throw std::invalid_argument(function_name + ". The color must be between 0 and 1.");
    impl_->_check_source(source_name, source, function_name);
    Particles::Flame flame;
    flame.source_name = source_name;
    flame.source = source;
    flame.intensity = static_cast<float>(intensity);
    flame.size = static_cast<float>(size);
    for (int k = 0; k < 3; k++)
        flame.rgb[k] = static_cast<float>(rgb(k));
    if (impl_->_is_replayed(&Impl::ReplayNames::flames, name))
        return;
    if (!impl_->particles_.add_flame(name, flame))
        throw std::invalid_argument(function_name + ". The flame \"" + name + "\" already exists.");
}

/**
 * @brief Change how high a flame is, also while the simulation runs
 * @param name Name of the flame.
 * @param intensity From 0 (nothing) to 1.
 * @throws std::invalid_argument if the intensity is out of range.
 * @throws std::runtime_error if the flame does not exist.
 */
void Simulator::set_flame_intensity(const std::string& name, const double& intensity)
{
    const std::string function_name = error_msg_layout_ + "set_flame_intensity";
    _check_intensity(intensity, function_name);
    if (impl_->_is_replayed(&Impl::ReplayNames::flames, name))
        return;
    if (!impl_->particles_.change_flame(name, [&](Particles::Flame& flame) { flame.intensity = static_cast<float>(intensity); }))
        throw std::runtime_error(function_name + ". The flame \"" + name + "\" does not exist.");
}

/**
 * @throws std::runtime_error if the flame does not exist.
 */
double Simulator::get_flame_intensity(const std::string& name) const
{
    return impl_->_flame(name, error_msg_layout_ + "get_flame_intensity").intensity;
}

/**
 * @brief Light a flame or put it out
 * @throws std::runtime_error if the flame does not exist.
 */
void Simulator::set_flame_enabled(const std::string& name, const bool& flag)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::flames, name))
        return;
    if (!impl_->particles_.change_flame(name, [&](Particles::Flame& flame) { flame.enabled = flag; }))
        throw std::runtime_error(error_msg_layout_ + "set_flame_enabled. The flame \"" + name + "\" does not exist.");
}

/**
 * @throws std::runtime_error if the flame does not exist.
 */
bool Simulator::is_flame_enabled(const std::string& name) const
{
    return impl_->_flame(name, error_msg_layout_ + "is_flame_enabled").enabled;
}

/**
 * @throws std::runtime_error if the flame does not exist.
 */
void Simulator::remove_flame(const std::string& name)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::flames, name))
        return;
    if (!impl_->particles_.remove_flame(name))
        throw std::runtime_error(error_msg_layout_ + "remove_flame. The flame \"" + name + "\" does not exist.");
}

std::vector<std::string> Simulator::get_flame_names() const
{
    std::vector<std::string> names;
    for (const auto& [name, flame] : impl_->particles_.flames())
        names.push_back(name);
    return names;
}

/**
 * @brief Add a laser: a ray of light along the z axis of a body, a site or a reference frame, up to the first object, only drawn
 * @param name Unique name of the laser.
 * @param source_name Name of the body, site or reference frame.
 * @param source What source_name is.
 * @param intensity How bright it is, from 0 (nothing) to 1. See set_laser_intensity().
 * @param rgb Color, between 0 and 1.
 * @param width In meters, up to 0.1. From far away it is drawn as thin as a pixel or two.
 * @param range How far it goes if nothing stops it, in meters, up to 1000.
 *
 * It does not heat, cut or push anything, and no sensor detects it. The objects that are seen by default stop it, except those of
 * its body, as a rangefinder, and that in which it starts. There are no reflections. The smoke that it crosses shines. It is
 * removed with its source, as the smoke.
 *
 * Example usage:
 * @code
 * sim.add_laser("laser", "torch_tip", Simulator::TRAIL_SOURCE::SITE, 0.5, {1, 0, 0});
 * DQ p = sim.get_laser_point("laser");  // where it hits
 * @endcode
 *
 * @throws std::invalid_argument if an argument is out of range, or the name is used.
 * @throws std::runtime_error if the source does not exist.
 */
void Simulator::add_laser(const std::string& name,
                          const std::string& source_name,
                          const TRAIL_SOURCE& source,
                          const double& intensity,
                          const Vector3d& rgb,
                          const double& width,
                          const double& range)
{
    const std::string function_name = error_msg_layout_ + "add_laser";
    if (name.empty())
        throw std::invalid_argument(function_name + ". The name cannot be empty.");
    _check_intensity(intensity, function_name);
    if (!(width > 0 && width <= 0.1) || !(range > 0 && range <= 1000))
        throw std::invalid_argument(function_name + ". The width must be up to 0.1 m, and the range up to 1000 m, both positive.");
    if (!rgb.allFinite() || rgb.minCoeff() < 0 || rgb.maxCoeff() > 1)
        throw std::invalid_argument(function_name + ". The color must be between 0 and 1.");
    impl_->_check_source(source_name, source, function_name);
    Particles::Laser laser;
    laser.source_name = source_name;
    laser.source = source;
    laser.intensity = static_cast<float>(intensity);
    laser.width = static_cast<float>(width);
    laser.range = static_cast<float>(range);
    for (int k = 0; k < 3; k++)
        laser.rgb[k] = static_cast<float>(rgb(k));
    if (impl_->_is_replayed(&Impl::ReplayNames::lasers, name))
        return;
    if (!impl_->particles_.add_laser(name, laser))
        throw std::invalid_argument(function_name + ". The laser \"" + name + "\" already exists.");
}

/**
 * @brief Change how bright a laser is, also while the simulation runs
 * @param name Name of the laser.
 * @param intensity From 0 (it is not seen) to 1.
 * @throws std::invalid_argument if the intensity is out of range.
 * @throws std::runtime_error if the laser does not exist.
 */
void Simulator::set_laser_intensity(const std::string& name, const double& intensity)
{
    const std::string function_name = error_msg_layout_ + "set_laser_intensity";
    _check_intensity(intensity, function_name);
    if (impl_->_is_replayed(&Impl::ReplayNames::lasers, name))
        return;
    if (!impl_->particles_.change_laser(name, [&](Particles::Laser& l) { l.intensity = static_cast<float>(intensity); }))
        throw std::runtime_error(function_name + ". The laser \"" + name + "\" does not exist.");
}

/**
 * @throws std::runtime_error if the laser does not exist.
 */
double Simulator::get_laser_intensity(const std::string& name) const
{
    return impl_->_laser(name, error_msg_layout_ + "get_laser_intensity").intensity;
}

/**
 * @brief Turn a laser on or off
 * @throws std::runtime_error if the laser does not exist.
 */
void Simulator::set_laser_enabled(const std::string& name, const bool& flag)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::lasers, name))
        return;
    if (!impl_->particles_.change_laser(name, [&](Particles::Laser& l) { l.enabled = flag; }))
        throw std::runtime_error(error_msg_layout_ + "set_laser_enabled. The laser \"" + name + "\" does not exist.");
}

/**
 * @throws std::runtime_error if the laser does not exist.
 */
bool Simulator::is_laser_enabled(const std::string& name) const
{
    return impl_->_laser(name, error_msg_layout_ + "is_laser_enabled").enabled;
}

/**
 * @throws std::runtime_error if the laser does not exist.
 */
void Simulator::remove_laser(const std::string& name)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::lasers, name))
        return;
    if (!impl_->particles_.remove_laser(name))
        throw std::runtime_error(error_msg_layout_ + "remove_laser. The laser \"" + name + "\" does not exist.");
}

std::vector<std::string> Simulator::get_laser_names() const
{
    std::vector<std::string> names;
    for (const auto& [name, laser] : impl_->particles_.lasers())
        names.push_back(name);
    return names;
}

/**
 * @brief Get where a laser ends, now, also if it is off: the point that it hits, or that of its range if there is nothing
 * @return A pure quaternion, in the world.
 * @throws std::runtime_error if the laser does not exist.
 */
DQ Simulator::get_laser_point(const std::string& name) const
{
    const auto beam = impl_->_beam(name, error_msg_layout_ + "get_laser_point");
    return DQ(0, beam.end[0], beam.end[1], beam.end[2]);
}

/**
 * @brief Get the distance from the source of a laser to what it hits, now, also if it is off
 * @return In meters, or -1 if it hits nothing, as get_range().
 * @throws std::runtime_error if the laser does not exist.
 */
double Simulator::get_laser_distance(const std::string& name) const
{
    const auto beam = impl_->_beam(name, error_msg_layout_ + "get_laser_distance");
    return beam.hits ? std::hypot(beam.end[0] - beam.start[0], beam.end[1] - beam.start[1], beam.end[2] - beam.start[2]) : -1.0;
}

/**
 * @brief Add a pen: it draws on the surface that it touches, as the ink of a marker or the cut of a laser
 * @param name Unique name of the pen.
 * @param source_name Name of the body, site or reference frame of its tip. It draws along its z axis.
 * @param source What source_name is.
 * @param rgba Color and opacity, between 0 and 1. See set_pen_color().
 * @param width That of the line, in meters, up to 1.
 * @param range How far from the tip it draws, in meters, up to 1000: some millimeters for a marker, and more for a laser, which draws
 *        what add_laser() hits.
 *
 * What it draws stays on the body that it touches, and moves with it. It draws at each step, while it is enabled (see
 * set_pen_enabled()), on the objects that are seen by default, but not on its own body, nor on those that are fixed to it. It pushes
 * nothing: a marker that is pressed on a board needs its own geometry. If the tip is up to 5 mm inside of the object, it draws too.
 *
 * reset_simulation() and clear_pen() remove what it drew. It is removed with its pen, and also with the body where it is. A pen is removed
 * with its source, as the smoke.
 *
 * Example usage:
 * @code
 * sim.add_pen("marker", "marker_tip", Simulator::TRAIL_SOURCE::SITE, {0.1, 0.2, 0.8, 1}, 0.004);
 * sim.set_pen_enabled("marker", false);  // it touches the board, but it does not draw
 * @endcode
 *
 * @throws std::invalid_argument if an argument is out of range, or the name is used.
 * @throws std::runtime_error if the source does not exist.
 */
void Simulator::add_pen(const std::string& name,
                        const std::string& source_name,
                        const TRAIL_SOURCE& source,
                        const Vector4d& rgba,
                        const double& width,
                        const double& range)
{
    const std::string function_name = error_msg_layout_ + "add_pen";
    if (name.empty())
        throw std::invalid_argument(function_name + ". The name cannot be empty.");
    if (!(width > 0 && width <= 1) || !(range > 0 && range <= 1000))
        throw std::invalid_argument(function_name + ". The width must be up to 1 m, and the range up to 1000 m, both positive.");
    Particles::Pen pen;
    pen.rgba = Impl::_color(rgba, function_name);
    impl_->_check_source(source_name, source, function_name);
    pen.source_name = source_name;
    pen.source = source;
    pen.width = static_cast<float>(width);
    pen.range = static_cast<float>(range);
    if (impl_->_is_replayed(&Impl::ReplayNames::pens, name))
        return;
    if (!impl_->particles_.add_pen(name, pen))
        throw std::invalid_argument(function_name + ". The pen \"" + name + "\" already exists.");
}

/**
 * @brief Choose whether a pen draws, e.g., to move it to another place without a line. What it drew stays
 * @throws std::runtime_error if the pen does not exist.
 */
void Simulator::set_pen_enabled(const std::string& name, const bool& flag)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::pens, name))
        return;
    if (!impl_->particles_.change_pen(name, [&](Particles::Pen& pen) { pen.enabled = flag; }))
        throw std::runtime_error(error_msg_layout_ + "set_pen_enabled. The pen \"" + name + "\" does not exist.");
}

/**
 * @throws std::runtime_error if the pen does not exist.
 */
bool Simulator::is_pen_enabled(const std::string& name) const
{
    return impl_->_pen(name, error_msg_layout_ + "is_pen_enabled").enabled;
}

/**
 * @brief Change the color and the opacity of what a pen draws from now on. What it drew does not change
 * @throws std::invalid_argument if a value is not between 0 and 1.
 * @throws std::runtime_error if the pen does not exist.
 */
void Simulator::set_pen_color(const std::string& name, const Vector4d& rgba)
{
    const std::string function_name = error_msg_layout_ + "set_pen_color";
    const std::array<float, 4> color = Impl::_color(rgba, function_name);
    if (impl_->_is_replayed(&Impl::ReplayNames::pens, name))
        return;
    if (!impl_->particles_.change_pen(name, [&](Particles::Pen& pen) { pen.rgba = color; }))
        throw std::runtime_error(function_name + ". The pen \"" + name + "\" does not exist.");
}

/**
 * @brief Whether a pen drew in the last step: it is enabled, and it touches an object
 * @throws std::runtime_error if the pen does not exist.
 */
bool Simulator::is_pen_drawing(const std::string& name) const
{
    bool is_touching = false;
    if (!impl_->particles_.use_drawing(name, [&](const InkDrawing& drawing) { is_touching = drawing.is_touching(); }))
        throw std::runtime_error(error_msg_layout_ + "is_pen_drawing. The pen \"" + name + "\" does not exist.");
    return is_touching;
}

/**
 * @brief Get what a pen drew, where it is now
 * @return The points of each stroke, in the world (pure quaternions). A straight line only has its ends, and long strokes are divided.
 * @throws std::runtime_error if the pen does not exist.
 */
std::vector<std::vector<DQ>> Simulator::get_pen_strokes(const std::string& name) const
{
    std::vector<std::vector<DQ>> strokes;
    std::lock_guard<std::mutex> lock(impl_->physics_mutex_);
    const auto get = [&](const InkDrawing& drawing) {
        for (const InkDrawing::Stroke& stroke : drawing.strokes())
        {
            std::vector<DQ>& points = strokes.emplace_back();
            for (const InkDrawing::Mark& mark : stroke.marks)
            {
                const mjtNum local[3] = {mark.position[0], mark.position[1], mark.position[2]};
                mjtNum p[3];
                mju_mulMatVec3(p, impl_->d_->xmat + 9 * stroke.body, local);
                mju_addTo3(p, impl_->d_->xpos + 3 * stroke.body);
                points.push_back(DQ(0, p[0], p[1], p[2]));
            }
        }
    };
    if (!impl_->particles_.use_drawing(name, get))
        throw std::runtime_error(error_msg_layout_ + "get_pen_strokes. The pen \"" + name + "\" does not exist.");
    return strokes;
}

/**
 * @brief Remove what a pen drew. It can draw again
 * @throws std::runtime_error if the pen does not exist.
 */
void Simulator::clear_pen(const std::string& name)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::pens, name))
        return;
    if (!impl_->particles_.use_drawing(name, [](InkDrawing& drawing) { drawing.clear(); }))
        throw std::runtime_error(error_msg_layout_ + "clear_pen. The pen \"" + name + "\" does not exist.");
}

/**
 * @brief Remove a pen, and what it drew
 * @throws std::runtime_error if the pen does not exist.
 */
void Simulator::remove_pen(const std::string& name)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::pens, name))
        return;
    if (!impl_->particles_.remove_pen(name))
        throw std::runtime_error(error_msg_layout_ + "remove_pen. The pen \"" + name + "\" does not exist.");
}

std::vector<std::string> Simulator::get_pen_names() const
{
    std::vector<std::string> names;
    for (const auto& [name, pen] : impl_->particles_.pens())
        names.push_back(name);
    return names;
}

/**
 * @brief Add an arrow: a vector that starts at a body, a site or a reference frame, e.g., a force or a velocity, only drawn
 * @param name Unique name of the arrow.
 * @param source_name Name of the body, site or reference frame where it starts.
 * @param source What source_name is.
 * @param vector The vector, in the world (a pure quaternion). See set_arrow().
 * @param scale Meters per unit of the vector, e.g., 0.01 to draw 10 N with 0.1 m.
 * @param rgba Color and opacity, between 0 and 1.
 * @param width That of its line, in meters, up to 1. Far away it is wider, and an arrow shorter than its head is smaller.
 *
 * It follows its source, but it does not turn with it. The objects in front hide it. It is removed with its source, as the smoke.
 *
 * Example usage:
 * @code
 * sim.add_arrow("weight", "box", Simulator::TRAIL_SOURCE::BODY, -9.81*mass*k_, 0.01);
 *
 * // A force in the frame of its sensor, in each iteration of the control loop
 * const DQ r = sim.get_site_pose("wrist").P();
 * sim.set_arrow("force", r*sim.get_wrench("wrist").P()*conj(r));
 * @endcode
 *
 * @throws std::invalid_argument if an argument is out of range, or the name is used.
 * @throws std::runtime_error if the source does not exist.
 */
void Simulator::add_arrow(const std::string& name,
                          const std::string& source_name,
                          const TRAIL_SOURCE& source,
                          const DQ& vector,
                          const double& scale,
                          const Vector4d& rgba,
                          const double& width)
{
    const std::string function_name = error_msg_layout_ + "add_arrow";
    if (name.empty())
        throw std::invalid_argument(function_name + ". The name cannot be empty.");
    if (!is_pure_quaternion(vector) || !vector.q.allFinite())
        throw std::invalid_argument(function_name + ". The vector must be a pure quaternion.");
    if (!(scale > 0 && std::isfinite(scale)) || !(width > 0 && width <= 1))
        throw std::invalid_argument(function_name + ". The scale and the width must be positive, and the width up to 1 m.");
    if (!rgba.allFinite() || rgba.minCoeff() < 0 || rgba.maxCoeff() > 1)
        throw std::invalid_argument(function_name + ". The color must be between 0 and 1.");
    impl_->_check_source(source_name, source, function_name);
    Particles::Arrow arrow;
    arrow.source_name = source_name;
    arrow.source = source;
    arrow.vector = {vector.q(1), vector.q(2), vector.q(3)};
    arrow.scale = static_cast<float>(scale);
    arrow.width = static_cast<float>(width);
    for (int k = 0; k < 4; k++)
        arrow.rgba[k] = static_cast<float>(rgba(k));
    if (impl_->_is_replayed(&Impl::ReplayNames::arrows, name))
        return;
    if (!impl_->particles_.add_arrow(name, arrow))
        throw std::invalid_argument(function_name + ". The arrow \"" + name + "\" already exists.");
}

/**
 * @brief Change the vector of an arrow, also while the simulation runs
 * @param name Name of the arrow.
 * @param vector The vector, in the world (a pure quaternion). The arrow is not seen with DQ(0).
 * @throws std::invalid_argument if it is not a pure quaternion.
 * @throws std::runtime_error if the arrow does not exist.
 */
void Simulator::set_arrow(const std::string& name, const DQ& vector)
{
    const std::string function_name = error_msg_layout_ + "set_arrow";
    if (!is_pure_quaternion(vector) || !vector.q.allFinite())
        throw std::invalid_argument(function_name + ". The vector must be a pure quaternion.");
    if (impl_->_is_replayed(&Impl::ReplayNames::arrows, name))
        return;
    if (!impl_->particles_.set_arrow(name, {vector.q(1), vector.q(2), vector.q(3)}))
        throw std::runtime_error(function_name + ". The arrow \"" + name + "\" does not exist.");
}

/**
 * @brief Get the vector of an arrow, in the world (a pure quaternion)
 * @throws std::runtime_error if the arrow does not exist.
 */
DQ Simulator::get_arrow(const std::string& name) const
{
    const std::array<double, 3> v = impl_->_arrow(name, error_msg_layout_ + "get_arrow").vector;
    return DQ(0, v[0], v[1], v[2]);
}

/**
 * @brief Show or hide an arrow
 * @throws std::runtime_error if the arrow does not exist.
 */
void Simulator::set_arrow_visible(const std::string& name, const bool& flag)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::arrows, name))
        return;
    if (!impl_->particles_.set_arrow_visible(name, flag))
        throw std::runtime_error(error_msg_layout_ + "set_arrow_visible. The arrow \"" + name + "\" does not exist.");
}

/**
 * @throws std::runtime_error if the arrow does not exist.
 */
bool Simulator::is_arrow_visible(const std::string& name) const
{
    return impl_->_arrow(name, error_msg_layout_ + "is_arrow_visible").enabled;
}

/**
 * @throws std::runtime_error if the arrow does not exist.
 */
void Simulator::remove_arrow(const std::string& name)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::arrows, name))
        return;
    if (!impl_->particles_.remove_arrow(name))
        throw std::runtime_error(error_msg_layout_ + "remove_arrow. The arrow \"" + name + "\" does not exist.");
}

std::vector<std::string> Simulator::get_arrow_names() const
{
    std::vector<std::string> names;
    for (const auto& [name, arrow] : impl_->particles_.arrows())
        names.push_back(name);
    return names;
}

/**
 * @brief Add a text next to a body, a site or a reference frame, e.g., its name or a value, only drawn
 * @param name Unique name of the text.
 * @param source_name Name of the body, site or reference frame that it follows.
 * @param source What source_name is.
 * @param text What it says (UTF-8), up to 1000 bytes. It can have several lines, separated by \\n. See set_text().
 * @param offset From the source to the text, below it and in its middle, in meters and in the world (a pure quaternion).
 * @param size Height of the capital letters, in meters, up to 10. Far away they are greater, so that the text can be read.
 * @param rgba Color and opacity, between 0 and 1. The letters have a black outline.
 *
 * It always faces the camera. The objects in front hide it, so the offset must take it out of its body. It is removed with its
 * source, as the arrows. The letters are Latin, Greek and Cyrillic, with a few symbols: the others are shown as "?".
 *
 * Example usage:
 * @code
 * sim.add_text("state", "arm_link6", Simulator::TRAIL_SOURCE::BODY, "Waiting", 0.2*k_);
 * sim.set_text("state", "Grasping");
 * @endcode
 *
 * @throws std::invalid_argument if an argument is out of range, or the name is used.
 * @throws std::runtime_error if the source does not exist.
 */
void Simulator::add_text(const std::string& name,
                         const std::string& source_name,
                         const TRAIL_SOURCE& source,
                         const std::string& text,
                         const DQ& offset,
                         const double& size,
                         const Vector4d& rgba)
{
    const std::string function_name = error_msg_layout_ + "add_text";
    if (name.empty())
        throw std::invalid_argument(function_name + ". The name cannot be empty.");
    impl_->_check_words(text, function_name);
    if (!is_pure_quaternion(offset) || !offset.q.allFinite())
        throw std::invalid_argument(function_name + ". The offset must be a pure quaternion.");
    if (!(size > 0 && size <= 10))
        throw std::invalid_argument(function_name + ". The size must be positive, up to 10 m.");
    if (!rgba.allFinite() || rgba.minCoeff() < 0 || rgba.maxCoeff() > 1)
        throw std::invalid_argument(function_name + ". The color must be between 0 and 1.");
    impl_->_check_source(source_name, source, function_name);
    Particles::Text t;
    t.source_name = source_name;
    t.source = source;
    t.text = text;
    t.offset = {offset.q(1), offset.q(2), offset.q(3)};
    t.size = static_cast<float>(size);
    for (int k = 0; k < 4; k++)
        t.rgba[k] = static_cast<float>(rgba(k));
    if (impl_->_is_replayed(&Impl::ReplayNames::texts, name))
        return;
    if (!impl_->particles_.add_text(name, t))
        throw std::invalid_argument(function_name + ". The text \"" + name + "\" already exists.");
}

/**
 * @brief Change what a text says, also while the simulation runs
 * @param name Name of the text.
 * @param text What it says (UTF-8), up to 1000 bytes. It is not seen with "".
 * @throws std::invalid_argument if it is too long.
 * @throws std::runtime_error if the text does not exist.
 */
void Simulator::set_text(const std::string& name, const std::string& text)
{
    const std::string function_name = error_msg_layout_ + "set_text";
    impl_->_check_words(text, function_name);
    if (impl_->_is_replayed(&Impl::ReplayNames::texts, name))
        return;
    if (!impl_->particles_.set_text(name, text))
        throw std::runtime_error(function_name + ". The text \"" + name + "\" does not exist.");
}

/**
 * @brief Get what a text says
 * @throws std::runtime_error if the text does not exist.
 */
std::string Simulator::get_text(const std::string& name) const
{
    return impl_->_text(name, error_msg_layout_ + "get_text").text;
}

/**
 * @brief Show or hide a text
 * @throws std::runtime_error if the text does not exist.
 */
void Simulator::set_text_visible(const std::string& name, const bool& flag)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::texts, name))
        return;
    if (!impl_->particles_.set_text_visible(name, flag))
        throw std::runtime_error(error_msg_layout_ + "set_text_visible. The text \"" + name + "\" does not exist.");
}

/**
 * @throws std::runtime_error if the text does not exist.
 */
bool Simulator::is_text_visible(const std::string& name) const
{
    return impl_->_text(name, error_msg_layout_ + "is_text_visible").enabled;
}

/**
 * @throws std::runtime_error if the text does not exist.
 */
void Simulator::remove_text(const std::string& name)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::texts, name))
        return;
    if (!impl_->particles_.remove_text(name))
        throw std::runtime_error(error_msg_layout_ + "remove_text. The text \"" + name + "\" does not exist.");
}

std::vector<std::string> Simulator::get_text_names() const
{
    std::vector<std::string> names;
    for (const auto& [name, text] : impl_->particles_.texts())
        names.push_back(name);
    return names;
}

/**
 * @brief Add a measurement: a line between two bodies, with the distance between them in meters, only drawn
 * @param name Unique name of the measurement.
 * @param bodyname,other_bodyname Names of the bodies, e.g., two objects, or an object and the "world", which is the floor.
 * @param type SURFACES (default): the shortest distance between them, as get_distance(). Each one includes everything attached below it, and it
 *        is negative if one is inside the other. ORIGINS: from the origin of the frame of one to that of the other one.
 * @param rgba Color and opacity, between 0 and 1.
 *
 * It follows the bodies, also while the simulation runs, and is seen through what is in front. It is removed with any of them. The measurements
 * are at first in the layer "measurements", to show or hide them all at once (see set_layer_visible()). save_model() saves them.
 *
 * Example usage:
 * @code
 * sim.add_measurement("gap", "box", "table");
 * const double gap = sim.get_measurement("gap").distance;  // the one that is seen
 * @endcode
 *
 * @note With SURFACES, only the geometries that can collide count, unless a body has none. The line does not jump from one place to another when
 *       several ones are almost as close: between two parallel faces, it is in the middle of what is in front of each other. So its points can be
 *       a little farther than those of get_distance(), but the distance is the same.
 * @throws std::invalid_argument if the name is empty or used, the color is out of range, or both are the same body.
 * @throws std::runtime_error if a body does not exist, or the distance cannot be measured: see get_distance().
 */
void Simulator::add_measurement(const std::string& name,
                                const std::string& bodyname,
                                const std::string& other_bodyname,
                                const MEASUREMENT& type,
                                const Eigen::Vector4d& rgba)
{
    add_measurement(name, bodyname, other_bodyname, type, BODY_SCOPE::BRANCH, BODY_SCOPE::BRANCH, rgba);
}

static void check_body_scopes(Simulator::BODY_SCOPE from, Simulator::BODY_SCOPE to, const std::string& function_name)
{
    for (const auto scope : {from, to})
        if (scope != Simulator::BODY_SCOPE::BODY && scope != Simulator::BODY_SCOPE::BRANCH)
            throw std::invalid_argument(function_name + ". Choose BODY or BRANCH for each end.");
}

/**
 * @brief Add a measurement with independent choices of surfaces. Can be called from any thread.
 * @param name Unique name of the measurement.
 * @param bodyname,other_bodyname Names of the first and second bodies.
 * @param type SURFACES or ORIGINS. Distances are in meters, with points in the world frame.
 * @param from,to BODY or BRANCH for the first and second bodies. ORIGINS keeps these choices for later.
 * @param rgba Color and opacity, each between 0 and 1.
 * @throws std::invalid_argument for an invalid scope, name, color or two identical bodies.
 * @throws std::runtime_error if either body is missing or the distance cannot be measured.
 * @code
 * using Scope = Simulator::BODY_SCOPE;
 * sim.add_measurement("gap", "torso", "arm", Simulator::MEASUREMENT::SURFACES, Scope::BODY, Scope::BRANCH);
 * @endcode
 */
void Simulator::add_measurement(const std::string& name,
                                const std::string& bodyname,
                                const std::string& other_bodyname,
                                const MEASUREMENT& type,
                                const BODY_SCOPE& from,
                                const BODY_SCOPE& to,
                                const Eigen::Vector4d& rgba)
{
    const std::string function_name = error_msg_layout_ + "add_measurement";
    check_body_scopes(from, to, function_name);
    if (name.empty())
        throw std::invalid_argument(function_name + ". The name cannot be empty.");
    const std::array<float, 4> color = Impl::_color(rgba, function_name);
    if (bodyname == other_bodyname)
        throw std::invalid_argument(function_name + ". Both are the body \"" + bodyname + "\".");
    const auto model = impl_->use_model();
    Particles::Measurement measurement;
    measurement.source_name = bodyname;
    measurement.other_name = other_bodyname;
    measurement.type = type;
    measurement.scopes = {from, to};
    measurement.layer = Layers::MEASUREMENTS;
    measurement.rgba = color;
    impl_->read_state([&](const mjData* d) { return impl_->_get_measurement(d, measurement, function_name).distance; });
    if (impl_->_is_replayed(&Impl::ReplayNames::measurements, name))
        return;
    if (!impl_->particles_.add_measurement(name, measurement))
        throw std::invalid_argument(function_name + ". The measurement \"" + name + "\" already exists.");
    if (impl_->layers_.add(Layers::MEASUREMENTS))
        impl_->measurement_layer_added_ = true;
    impl_->layers_version_++;
}

/**
 * @brief Change both surface choices together from any thread. ORIGINS keeps them for later.
 * @param name Name of the measurement.
 * @param from,to BODY or BRANCH for the first and second bodies.
 * @throws std::invalid_argument for an invalid scope.
 * @throws std::runtime_error if the measurement does not exist or cannot measure those surfaces.
 */
void Simulator::set_measurement_scopes(const std::string& name, const BODY_SCOPE& from, const BODY_SCOPE& to)
{
    const std::string function_name = error_msg_layout_ + "set_measurement_scopes";
    check_body_scopes(from, to, function_name);
    if (impl_->_is_replayed(&Impl::ReplayNames::measurements, name))
        return;
    const auto model = impl_->use_model();
    Particles::Measurement measurement = impl_->_measurement(name, function_name);
    measurement.scopes = {from, to};
    impl_->read_state([&](const mjData* d) { return impl_->_get_measurement(d, measurement, function_name).distance; });
    impl_->particles_.change_measurement(name, [&](Particles::Measurement& m) { m.scopes = measurement.scopes; });
}

/**
 * @brief Get the saved surface choices for both ends from any thread.
 * @param name Name of the measurement.
 * @throws std::runtime_error if the measurement does not exist.
 */
Simulator::MeasurementScopes Simulator::get_measurement_scopes(const std::string& name) const
{
    return impl_->_measurement(name, error_msg_layout_ + "get_measurement_scopes").scopes;
}

/**
 * @brief Change between what a measurement measures
 * @throws std::runtime_error if the measurement does not exist, or it cannot measure that: see add_measurement().
 */
void Simulator::set_measurement_type(const std::string& name, const MEASUREMENT& type)
{
    const std::string function_name = error_msg_layout_ + "set_measurement_type";
    if (impl_->_is_replayed(&Impl::ReplayNames::measurements, name))
        return;
    const auto model = impl_->use_model();
    Particles::Measurement measurement = impl_->_measurement(name, function_name);
    measurement.type = type;
    impl_->read_state([&](const mjData* d) { return impl_->_get_measurement(d, measurement, function_name).distance; });
    impl_->particles_.change_measurement(name, [&](Particles::Measurement& m) { m.type = type; });
}

/**
 * @throws std::runtime_error if the measurement does not exist.
 */
Simulator::MEASUREMENT Simulator::get_measurement_type(const std::string& name) const
{
    return impl_->_measurement(name, error_msg_layout_ + "get_measurement_type").type;
}

/**
 * @brief Get what a measurement measures now, also if it is hidden
 * @return The distance, its two points, and the bodies that they belong to (see Distance)
 * @throws std::runtime_error if the measurement does not exist.
 */
Simulator::Distance Simulator::get_measurement(const std::string& name) const
{
    const std::string function_name = error_msg_layout_ + "get_measurement";
    const auto model = impl_->use_model();
    const Particles::Measurement measurement = impl_->_measurement(name, function_name);
    return impl_->read_state([&](const mjData* d) {
        return impl_->_public_distance(impl_->_get_measurement(d, measurement, function_name));
    });
}

/**
 * @brief Change the color of a measurement
 * @param name Name of the measurement.
 * @param rgba Color and opacity of its line and its text, between 0 and 1.
 * @throws std::invalid_argument if it is out of range.
 * @throws std::runtime_error if the measurement does not exist.
 */
void Simulator::set_measurement_color(const std::string& name, const Vector4d& rgba)
{
    const std::string function_name = error_msg_layout_ + "set_measurement_color";
    const std::array<float, 4> color = Impl::_color(rgba, function_name);
    if (impl_->_is_replayed(&Impl::ReplayNames::measurements, name))
        return;
    if (!impl_->particles_.change_measurement(name, [&](Particles::Measurement& m) { m.rgba = color; }))
        throw std::runtime_error(function_name + ". The measurement \"" + name + "\" does not exist.");
}

/**
 * @brief Get the color and the opacity of a measurement
 * @throws std::runtime_error if the measurement does not exist.
 */
Vector4d Simulator::get_measurement_color(const std::string& name) const
{
    const std::array<float, 4> rgba = impl_->_measurement(name, error_msg_layout_ + "get_measurement_color").rgba;
    return {rgba[0], rgba[1], rgba[2], rgba[3]};
}

/**
 * @brief Show or hide a measurement
 * @throws std::runtime_error if the measurement does not exist.
 */
void Simulator::set_measurement_visible(const std::string& name, const bool& flag)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::measurements, name))
        return;
    if (!impl_->particles_.change_measurement(name, [&](Particles::Measurement& m) { m.enabled = flag; }))
        throw std::runtime_error(error_msg_layout_ + "set_measurement_visible. The measurement \"" + name + "\" does not exist.");
}

/**
 * @throws std::runtime_error if the measurement does not exist.
 */
bool Simulator::is_measurement_visible(const std::string& name) const
{
    return impl_->_measurement(name, error_msg_layout_ + "is_measurement_visible").enabled;
}

/**
 * @throws std::runtime_error if the measurement does not exist.
 */
void Simulator::remove_measurement(const std::string& name)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::measurements, name))
        return;
    if (!impl_->particles_.remove_measurement(name))
        throw std::runtime_error(error_msg_layout_ + "remove_measurement. The measurement \"" + name + "\" does not exist.");
    impl_->_update_measurement_layer();
}

std::vector<std::string> Simulator::get_measurement_names() const
{
    std::vector<std::string> names;
    for (const auto& [name, measurement] : impl_->particles_.measurements())
        names.push_back(name);
    return names;
}

/**
 * @brief Add a text on the screen, over the 3D view, e.g., a title or the state of the program
 * @param name Unique name of the text.
 * @param text What it says (UTF-8), up to 1000 bytes. It can have several lines, separated by \\n. See set_screen_text().
 * @param position Of the middle of the text, from the top left corner of the 3D view (0, 0) to the bottom right one (1, 1). The text never
 *        leaves the view: in the corners, it is next to the sides.
 * @param font_size In pixels of a view with a height of 1080, from 1 to 500. It follows the height of the 3D view, down to 11 pixels.
 * @param rgba Color and opacity, between 0 and 1. The letters have a black outline.
 *
 * It does not need a model, and it stays there until it is removed. It is also in the screenshots and in the videos of the window, but not in
 * the images of the cameras, nor in those rendered with Filament.
 *
 * Example usage:
 * @code
 * sim.add_screen_text("title", "Pick and place", {0.5, 0.06}, 48);
 * sim.set_screen_text_font("title", "fonts/MyFont.ttf");
 * @endcode
 *
 * @throws std::invalid_argument if an argument is out of range, or the name is used.
 */
void Simulator::add_screen_text(const std::string& name,
                                const std::string& text,
                                const Eigen::Vector2d& position,
                                const double& font_size,
                                const Vector4d& rgba)
{
    Particles::Caption caption;
    caption.source_name = "world";
    caption.text = text;
    impl_->_add_caption(Impl::CAPTION::SCREEN_TEXT, name, caption, position, font_size, rgba, error_msg_layout_ + "add_screen_text");
}

/**
 * @brief Change what a text on the screen says, also while the simulation runs
 * @param name Name of the text.
 * @param text What it says (UTF-8), up to 1000 bytes. It is not seen with "".
 * @throws std::invalid_argument if it is too long.
 * @throws std::runtime_error if the text does not exist.
 */
void Simulator::set_screen_text(const std::string& name, const std::string& text)
{
    const std::string function_name = error_msg_layout_ + "set_screen_text";
    impl_->_check_words(text, function_name);
    if (!impl_->_is_caption_replayed(Impl::CAPTION::SCREEN_TEXT, name) && !impl_->particles_.set_caption_text(Impl::CAPTION::SCREEN_TEXT, name, text))
        impl_->_throw_no_caption(Impl::CAPTION::SCREEN_TEXT, name, function_name);
}

/**
 * @brief Get what a text on the screen says
 * @throws std::runtime_error if the text does not exist.
 */
std::string Simulator::get_screen_text(const std::string& name) const
{
    return impl_->_caption(Impl::CAPTION::SCREEN_TEXT, name, error_msg_layout_ + "get_screen_text").text;
}

/**
 * @brief Move a text on the screen
 * @param name Name of the text.
 * @param position Of the middle of the text, from the top left corner of the 3D view (0, 0) to the bottom right one (1, 1).
 * @throws std::invalid_argument if it is out of range.
 * @throws std::runtime_error if the text does not exist.
 */
void Simulator::set_screen_text_position(const std::string& name, const Eigen::Vector2d& position)
{
    const std::string function_name = error_msg_layout_ + "set_screen_text_position";
    const std::array<float, 2> p = Impl::_screen_position(position, function_name);
    impl_->_change_caption(Impl::CAPTION::SCREEN_TEXT, name, function_name, [&](Particles::Caption& c) { c.position = p; });
}

/**
 * @throws std::runtime_error if the text does not exist.
 */
Eigen::Vector2d Simulator::get_screen_text_position(const std::string& name) const
{
    const std::array<float, 2> p = impl_->_caption(Impl::CAPTION::SCREEN_TEXT, name, error_msg_layout_ + "get_screen_text_position").position;
    return {p[0], p[1]};
}

/**
 * @brief Change the color of a text on the screen
 * @param name Name of the text.
 * @param rgba Color and opacity, between 0 and 1. They have a black outline.
 * @throws std::invalid_argument if it is out of range.
 * @throws std::runtime_error if the text does not exist.
 */
void Simulator::set_screen_text_color(const std::string& name, const Vector4d& rgba)
{
    const std::string function_name = error_msg_layout_ + "set_screen_text_color";
    const std::array<float, 4> color = Impl::_color(rgba, function_name);
    impl_->_change_caption(Impl::CAPTION::SCREEN_TEXT, name, function_name, [&](Particles::Caption& c) { c.rgba = color; });
}

/**
 * @throws std::runtime_error if the text does not exist.
 */
Vector4d Simulator::get_screen_text_color(const std::string& name) const
{
    const std::array<float, 4> c = impl_->_caption(Impl::CAPTION::SCREEN_TEXT, name, error_msg_layout_ + "get_screen_text_color").rgba;
    return {c[0], c[1], c[2], c[3]};
}

/**
 * @brief Change the size of the font of a text on the screen
 * @param name Name of the text.
 * @param font_size In pixels of a view with a height of 1080, from 1 to 500. It follows the height of the 3D view, down to 11 pixels.
 * @throws std::invalid_argument if it is out of range.
 * @throws std::runtime_error if the text does not exist.
 */
void Simulator::set_screen_text_font_size(const std::string& name, const double& font_size)
{
    const std::string function_name = error_msg_layout_ + "set_screen_text_font_size";
    const float size = Impl::_font_size(font_size, function_name);
    impl_->_change_caption(Impl::CAPTION::SCREEN_TEXT, name, function_name, [&](Particles::Caption& c) { c.size = size; });
}

/**
 * @throws std::runtime_error if the text does not exist.
 */
double Simulator::get_screen_text_font_size(const std::string& name) const
{
    return impl_->_caption(Impl::CAPTION::SCREEN_TEXT, name, error_msg_layout_ + "get_screen_text_font_size").size;
}

/**
 * @brief Change the font of a text on the screen, with one of the library
 * @param name Name of the text.
 * @param font SANS (the default), CONDENSED, SERIF, MONO or HANDWRITTEN.
 *
 * A letter that a font does not have, e.g., a Greek one, is that of SANS.
 *
 * @code{.cpp}
 * sim.set_screen_text_font("title", Simulator::FONT::CONDENSED);
 * @endcode
 * @throws std::invalid_argument if the font is CUSTOM: give its file instead.
 * @throws std::runtime_error if the text does not exist.
 */
void Simulator::set_screen_text_font(const std::string& name, const FONT& font)
{
    const std::string function_name = error_msg_layout_ + "set_screen_text_font";
    const auto f = Impl::_font(font, function_name);
    impl_->_change_caption(Impl::CAPTION::SCREEN_TEXT, name, function_name, [&](Particles::Caption& c) { c.font = f; });
}

/**
 * @brief Change the font of a text on the screen, with that of a file
 * @param name Name of the text.
 * @param file A TrueType or OpenType file (.ttf, .otf), e.g., "/usr/share/fonts/truetype/dejavu/DejaVuSerif.ttf". "": the default one, Roboto.
 *
 * The file is read now. A recording only keeps its name: where it is not, the text has the default font.
 * @throws std::runtime_error if the file does not exist, or it is not a font.
 * @throws std::runtime_error if the text does not exist.
 */
void Simulator::set_screen_text_font(const std::string& name, const std::string& file)
{
    const std::string function_name = error_msg_layout_ + "set_screen_text_font";
    const auto font = Impl::_font(file, function_name);
    impl_->_change_caption(Impl::CAPTION::SCREEN_TEXT, name, function_name, [&](Particles::Caption& c) { c.font = font; });
}

/**
 * @brief Get which font of the library it has, or CUSTOM if it is that of a file (see get_screen_text_font())
 * @throws std::runtime_error if the text does not exist.
 */
Simulator::FONT Simulator::get_screen_text_font_type(const std::string& name) const
{
    return impl_->_caption(Impl::CAPTION::SCREEN_TEXT, name, error_msg_layout_ + "get_screen_text_font_type").font->type();
}

/**
 * @brief Get the file of its font. "": it is one of the library (see get_screen_text_font_type())
 * @throws std::runtime_error if the text does not exist.
 */
std::string Simulator::get_screen_text_font(const std::string& name) const
{
    return impl_->_caption(Impl::CAPTION::SCREEN_TEXT, name, error_msg_layout_ + "get_screen_text_font").font->file();
}

/**
 * @brief Show or hide a text on the screen
 * @throws std::runtime_error if the text does not exist.
 */
void Simulator::set_screen_text_visible(const std::string& name, const bool& flag)
{
    impl_->_change_caption(Impl::CAPTION::SCREEN_TEXT, name, error_msg_layout_ + "set_screen_text_visible", [&](Particles::Caption& c) { c.enabled = flag; });
}

/**
 * @throws std::runtime_error if the text does not exist.
 */
bool Simulator::is_screen_text_visible(const std::string& name) const
{
    return impl_->_caption(Impl::CAPTION::SCREEN_TEXT, name, error_msg_layout_ + "is_screen_text_visible").enabled;
}

/**
 * @throws std::runtime_error if the text does not exist.
 */
void Simulator::remove_screen_text(const std::string& name)
{
    if (!impl_->_is_caption_replayed(Impl::CAPTION::SCREEN_TEXT, name) && !impl_->particles_.remove_caption(Impl::CAPTION::SCREEN_TEXT, name))
        impl_->_throw_no_caption(Impl::CAPTION::SCREEN_TEXT, name, error_msg_layout_ + "remove_screen_text");
}

std::vector<std::string> Simulator::get_screen_text_names() const
{
    std::vector<std::string> names;
    for (const auto& [name, caption] : impl_->particles_.captions(Impl::CAPTION::SCREEN_TEXT))
        names.push_back(name);
    return names;
}

/**
 * @brief Add a callout: a text on the screen with a line to an object, which has the corners of a frame around it, e.g., to explain a demo
 * @param name Unique name of the callout.
 * @param source_name Name of the body, site or reference frame that it points at.
 * @param source What source_name is.
 * @param text What it says (UTF-8), up to 1000 bytes. It can have several lines, separated by \\n. See set_callout_text().
 * @param position Of the middle of the text, from the top left corner of the 3D view (0, 0) to the bottom right one (1, 1). The text never
 *        leaves the view, and it does not move with the object.
 * @param font_size In pixels of a view with a height of 1080, from 1 to 500. It follows the height of the 3D view, down to 11 pixels.
 * @param rgba Color and opacity of the text, the line and the frame, between 0 and 1. They have a black outline. See also set_callout_style().
 *
 * The frame and the line follow the object, over everything, also while the simulation runs or the camera moves. The frame is around what is
 * seen of the body, or also of what hangs from it (see set_callout_with_children()). That of a site or a reference frame is small, around its
 * origin. The callout is not seen while its object is out of the view, or hidden by its layer. It is removed with its object, as the texts of
 * add_text(). It is also in the screenshots and in the videos of the window, but not in the images of the cameras, nor in those rendered with
 * Filament.
 *
 * Example usage:
 * @code
 * sim.add_callout("tool", "arm_link6", Simulator::TRAIL_SOURCE::BODY, "End effector", {0.75, 0.2});
 * sim.set_callout_color("tool", {1, 0.8, 0.2, 1});
 * @endcode
 *
 * @throws std::invalid_argument if an argument is out of range, or the name is used.
 * @throws std::runtime_error if the source does not exist.
 */
void Simulator::add_callout(const std::string& name,
                            const std::string& source_name,
                            const TRAIL_SOURCE& source,
                            const std::string& text,
                            const Eigen::Vector2d& position,
                            const double& font_size,
                            const Vector4d& rgba)
{
    Particles::Caption caption;
    caption.source_name = source_name;
    caption.source = source;
    caption.text = text;
    impl_->_add_caption(Impl::CAPTION::CALLOUT, name, caption, position, font_size, rgba, error_msg_layout_ + "add_callout");
}

/**
 * @brief Change what a callout says, also while the simulation runs
 * @param name Name of the callout.
 * @param text What it says (UTF-8), up to 1000 bytes. With "", only the frame is seen.
 * @throws std::invalid_argument if it is too long.
 * @throws std::runtime_error if the callout does not exist.
 */
void Simulator::set_callout_text(const std::string& name, const std::string& text)
{
    const std::string function_name = error_msg_layout_ + "set_callout_text";
    impl_->_check_words(text, function_name);
    if (!impl_->_is_caption_replayed(Impl::CAPTION::CALLOUT, name) && !impl_->particles_.set_caption_text(Impl::CAPTION::CALLOUT, name, text))
        impl_->_throw_no_caption(Impl::CAPTION::CALLOUT, name, function_name);
}

/**
 * @brief Get what a callout says
 * @throws std::runtime_error if the callout does not exist.
 */
std::string Simulator::get_callout_text(const std::string& name) const
{
    return impl_->_caption(Impl::CAPTION::CALLOUT, name, error_msg_layout_ + "get_callout_text").text;
}

/**
 * @brief Move the text of a callout
 * @param name Name of the callout.
 * @param position Of the middle of the text, from the top left corner of the 3D view (0, 0) to the bottom right one (1, 1).
 * @throws std::invalid_argument if it is out of range.
 * @throws std::runtime_error if the callout does not exist.
 */
void Simulator::set_callout_position(const std::string& name, const Eigen::Vector2d& position)
{
    const std::string function_name = error_msg_layout_ + "set_callout_position";
    const std::array<float, 2> p = Impl::_screen_position(position, function_name);
    impl_->_change_caption(Impl::CAPTION::CALLOUT, name, function_name, [&](Particles::Caption& c) { c.position = p; });
}

/**
 * @throws std::runtime_error if the callout does not exist.
 */
Eigen::Vector2d Simulator::get_callout_position(const std::string& name) const
{
    const std::array<float, 2> p = impl_->_caption(Impl::CAPTION::CALLOUT, name, error_msg_layout_ + "get_callout_position").position;
    return {p[0], p[1]};
}

/**
 * @brief Change the color of a callout
 * @param name Name of the callout.
 * @param rgba Color and opacity, between 0 and 1. It is that of the bar, the line under the text or the label (see CALLOUT_STYLE).
 *
 * With the style FRAME, it is also that of the text, the line to the object and the frame, and with UNDERLINE, that of the line to the object and
 * the ring, unless they have another one: see set_callout_line_color() and set_callout_text_color().
 * @throws std::invalid_argument if it is out of range.
 * @throws std::runtime_error if the callout does not exist.
 */
void Simulator::set_callout_color(const std::string& name, const Vector4d& rgba)
{
    const std::string function_name = error_msg_layout_ + "set_callout_color";
    const std::array<float, 4> color = Impl::_color(rgba, function_name);
    impl_->_change_caption(Impl::CAPTION::CALLOUT, name, function_name, [&](Particles::Caption& c) { c.rgba = color; });
}

/**
 * @throws std::runtime_error if the callout does not exist.
 */
Vector4d Simulator::get_callout_color(const std::string& name) const
{
    const std::array<float, 4> c = impl_->_caption(Impl::CAPTION::CALLOUT, name, error_msg_layout_ + "get_callout_color").rgba;
    return {c[0], c[1], c[2], c[3]};
}

/**
 * @brief Change the color of the line of a callout, from the text to the object, and of the frame or the ring of the object
 * @param name Name of the callout.
 * @param rgba Color and opacity, between 0 and 1.
 *
 * Without it, the line is white with the styles CARD and LABEL, and it has the color of set_callout_color() with FRAME and UNDERLINE. The color
 * that is chosen here stays when the style changes, until reset_callout_colors().
 *
 * Example usage:
 * @code
 * sim.set_callout_style("crate", Simulator::CALLOUT_STYLE::CARD);
 * sim.set_callout_color("crate", {1, 0.8, 0.2, 1});         // the bar
 * sim.set_callout_line_color("crate", {1, 0.8, 0.2, 1});    // the line and the ring
 * sim.set_callout_text_color("crate", {0.9, 0.95, 1, 1});   // the text
 * @endcode
 *
 * @throws std::invalid_argument if it is out of range.
 * @throws std::runtime_error if the callout does not exist.
 */
void Simulator::set_callout_line_color(const std::string& name, const Vector4d& rgba)
{
    const std::string function_name = error_msg_layout_ + "set_callout_line_color";
    const std::array<float, 4> color = Impl::_color(rgba, function_name);
    impl_->_change_caption(Impl::CAPTION::CALLOUT, name, function_name, [&](Particles::Caption& c) { c.line_rgba = color; });
}

/**
 * @brief Get the color of the line of a callout: the one that was chosen, or that of its style
 * @throws std::runtime_error if the callout does not exist.
 */
Vector4d Simulator::get_callout_line_color(const std::string& name) const
{
    const std::array<float, 4> c = impl_->_caption(Impl::CAPTION::CALLOUT, name, error_msg_layout_ + "get_callout_line_color").line_color();
    return {c[0], c[1], c[2], c[3]};
}

/**
 * @brief Change the color of the text of a callout
 * @param name Name of the callout.
 * @param rgba Color and opacity, between 0 and 1. With the style LABEL, it is that of the first line: the text on the label is always black or
 *        white, what is read better.
 *
 * Without it, the text is white, but with the style FRAME, where it has the color of set_callout_color(). The color that is chosen here stays when the style changes, until reset_callout_colors().
 * @throws std::invalid_argument if it is out of range.
 * @throws std::runtime_error if the callout does not exist.
 */
void Simulator::set_callout_text_color(const std::string& name, const Vector4d& rgba)
{
    const std::string function_name = error_msg_layout_ + "set_callout_text_color";
    const std::array<float, 4> color = Impl::_color(rgba, function_name);
    impl_->_change_caption(Impl::CAPTION::CALLOUT, name, function_name, [&](Particles::Caption& c) { c.text_rgba = color; });
}

/**
 * @brief Get the color of the text of a callout: the one that was chosen, or that of the first line with its style
 * @throws std::runtime_error if the callout does not exist.
 */
Vector4d Simulator::get_callout_text_color(const std::string& name) const
{
    const std::array<float, 4> c = impl_->_caption(Impl::CAPTION::CALLOUT, name, error_msg_layout_ + "get_callout_text_color").text_color();
    return {c[0], c[1], c[2], c[3]};
}

/**
 * @brief Give the line and the text of a callout the colors of its style again. That of set_callout_color() stays
 * @throws std::runtime_error if the callout does not exist.
 */
void Simulator::reset_callout_colors(const std::string& name)
{
    const std::string function_name = error_msg_layout_ + "reset_callout_colors";
    impl_->_change_caption(Impl::CAPTION::CALLOUT, name, function_name, [&](Particles::Caption& c) {
        c.line_rgba.reset();
        c.text_rgba.reset();
    });
}

/**
 * @brief Change the size of the font of a callout
 * @param name Name of the callout.
 * @param font_size In pixels of a view with a height of 1080, from 1 to 500. It follows the height of the 3D view, down to 11 pixels.
 * @throws std::invalid_argument if it is out of range.
 * @throws std::runtime_error if the callout does not exist.
 */
void Simulator::set_callout_font_size(const std::string& name, const double& font_size)
{
    const std::string function_name = error_msg_layout_ + "set_callout_font_size";
    const float size = Impl::_font_size(font_size, function_name);
    impl_->_change_caption(Impl::CAPTION::CALLOUT, name, function_name, [&](Particles::Caption& c) { c.size = size; });
}

/**
 * @throws std::runtime_error if the callout does not exist.
 */
double Simulator::get_callout_font_size(const std::string& name) const
{
    return impl_->_caption(Impl::CAPTION::CALLOUT, name, error_msg_layout_ + "get_callout_font_size").size;
}

/**
 * @brief Change the font of a callout, with one of the library
 * @param name Name of the callout.
 * @param font SANS (the default), CONDENSED, SERIF, MONO or HANDWRITTEN.
 *
 * A letter that a font does not have, e.g., a Greek one, is that of SANS.
 *
 * @code{.cpp}
 * sim.set_callout_font("tool", Simulator::FONT::CONDENSED);
 * @endcode
 * @throws std::invalid_argument if the font is CUSTOM: give its file instead.
 * @throws std::runtime_error if the callout does not exist.
 */
void Simulator::set_callout_font(const std::string& name, const FONT& font)
{
    const std::string function_name = error_msg_layout_ + "set_callout_font";
    const auto f = Impl::_font(font, function_name);
    impl_->_change_caption(Impl::CAPTION::CALLOUT, name, function_name, [&](Particles::Caption& c) { c.font = f; });
}

/**
 * @brief Change the font of a callout, with that of a file
 * @param name Name of the callout.
 * @param file A TrueType or OpenType file (.ttf, .otf), e.g., "/usr/share/fonts/truetype/dejavu/DejaVuSerif.ttf". "": the default one, Roboto.
 *
 * The file is read now. A recording only keeps its name: where it is not, the text has the default font.
 * @throws std::runtime_error if the file does not exist, or it is not a font.
 * @throws std::runtime_error if the callout does not exist.
 */
void Simulator::set_callout_font(const std::string& name, const std::string& file)
{
    const std::string function_name = error_msg_layout_ + "set_callout_font";
    const auto font = Impl::_font(file, function_name);
    impl_->_change_caption(Impl::CAPTION::CALLOUT, name, function_name, [&](Particles::Caption& c) { c.font = font; });
}

/**
 * @brief Get which font of the library it has, or CUSTOM if it is that of a file (see get_callout_font())
 * @throws std::runtime_error if the callout does not exist.
 */
Simulator::FONT Simulator::get_callout_font_type(const std::string& name) const
{
    return impl_->_caption(Impl::CAPTION::CALLOUT, name, error_msg_layout_ + "get_callout_font_type").font->type();
}

/**
 * @brief Get the file of its font. "": it is one of the library (see get_callout_font_type())
 * @throws std::runtime_error if the callout does not exist.
 */
std::string Simulator::get_callout_font(const std::string& name) const
{
    return impl_->_caption(Impl::CAPTION::CALLOUT, name, error_msg_layout_ + "get_callout_font").font->file();
}

/**
 * @brief Choose how a callout looks: with a frame around the object (the default), or a ring on it and a text with the look of a video
 * @param name Name of the callout.
 * @param style See CALLOUT_STYLE.
 *
 * In all of them but FRAME, the first line of the text is its title, with the size of set_callout_font_size(), and the other lines are smaller.
 * The color of set_callout_color() is that of the bar, of the line under the title or of the label. The line to the object and the text have those
 * of the style, or others: see set_callout_line_color() and set_callout_text_color().
 * The ring is in the middle of what is seen of the body, without what hangs from it: set_callout_with_children() is only for the frame.
 *
 * Example usage:
 * @code
 * sim.add_callout("crate", "crate", Simulator::TRAIL_SOURCE::BODY, "Crate\nmass: 2 kg", {0.75, 0.2});
 * sim.set_callout_style("crate", Simulator::CALLOUT_STYLE::CARD);
 * sim.set_callout_color("crate", {1, 0.8, 0.2, 1});
 * @endcode
 *
 * @throws std::runtime_error if the callout does not exist.
 */
void Simulator::set_callout_style(const std::string& name, const CALLOUT_STYLE& style)
{
    const std::string function_name = error_msg_layout_ + "set_callout_style";
    impl_->_change_caption(Impl::CAPTION::CALLOUT, name, function_name, [&](Particles::Caption& c) { c.style = style; });
}

/**
 * @throws std::runtime_error if the callout does not exist.
 */
Simulator::CALLOUT_STYLE Simulator::get_callout_style(const std::string& name) const
{
    return impl_->_caption(Impl::CAPTION::CALLOUT, name, error_msg_layout_ + "get_callout_style").style;
}

/**
 * @brief Choose what the frame of a callout has inside
 * @param name Name of the callout.
 * @param flag true: the body and what hangs from it, e.g., the whole robot with its base. false (default): only the body.
 *
 * It has no effect on those of a site or a reference frame, which are places, nor with the styles without a frame (see CALLOUT_STYLE).
 * @throws std::runtime_error if the callout does not exist.
 */
void Simulator::set_callout_with_children(const std::string& name, const bool& flag)
{
    const std::string function_name = error_msg_layout_ + "set_callout_with_children";
    impl_->_change_caption(Impl::CAPTION::CALLOUT, name, function_name, [&](Particles::Caption& c) { c.with_children = flag; });
}

/**
 * @throws std::runtime_error if the callout does not exist.
 */
bool Simulator::is_callout_with_children(const std::string& name) const
{
    return impl_->_caption(Impl::CAPTION::CALLOUT, name, error_msg_layout_ + "is_callout_with_children").with_children;
}

/**
 * @brief Show or hide a callout
 * @throws std::runtime_error if the callout does not exist.
 */
void Simulator::set_callout_visible(const std::string& name, const bool& flag)
{
    impl_->_change_caption(Impl::CAPTION::CALLOUT, name, error_msg_layout_ + "set_callout_visible", [&](Particles::Caption& c) { c.enabled = flag; });
}

/**
 * @throws std::runtime_error if the callout does not exist.
 */
bool Simulator::is_callout_visible(const std::string& name) const
{
    return impl_->_caption(Impl::CAPTION::CALLOUT, name, error_msg_layout_ + "is_callout_visible").enabled;
}

/**
 * @throws std::runtime_error if the callout does not exist.
 */
void Simulator::remove_callout(const std::string& name)
{
    if (!impl_->_is_caption_replayed(Impl::CAPTION::CALLOUT, name) && !impl_->particles_.remove_caption(Impl::CAPTION::CALLOUT, name))
        impl_->_throw_no_caption(Impl::CAPTION::CALLOUT, name, error_msg_layout_ + "remove_callout");
}

std::vector<std::string> Simulator::get_callout_names() const
{
    std::vector<std::string> names;
    for (const auto& [name, caption] : impl_->particles_.captions(Impl::CAPTION::CALLOUT))
        names.push_back(name);
    return names;
}

/**
 * @brief Add a zone: a transparent shape, e.g., a workspace, a forbidden region or a safe distance, only drawn
 * @param name Unique name of the zone.
 * @param source_name Name of the body, site or reference frame that it moves and turns with. The body "world" does not move.
 * @param source What source_name is.
 * @param shape Its shape.
 * @param size In meters, up to 1000, as in SceneBuilder: the radius of a SPHERE, the three half sizes of a BOX, the radius and half
 *        of the length of a CYLINDER, and the two half sizes of a PLANE. The other numbers are ignored. See set_zone_size().
 * @param rgba Color and opacity, between 0 and 1. See set_zone_color().
 * @param pose Of the zone, in the frame of its source (a unit dual quaternion). A CYLINDER is along its z axis, which is the normal
 *        of a PLANE.
 *
 * Nothing collides with a zone, and the simulator does not check what is inside: the program can do it, and change its color. The
 * objects in front hide it, and with an opacity of 1, it hides what is behind it. It is removed with its source, as the arrows.
 *
 * Example usage:
 * @code
 * using ZONE = Simulator::ZONE;
 * sim.add_zone("safe_distance", "obstacle", Simulator::TRAIL_SOURCE::BODY, ZONE::SPHERE, {0.25, 0, 0});
 * sim.add_zone("workspace", "world", Simulator::TRAIL_SOURCE::BODY, ZONE::BOX, {0.5, 0.4, 0.3}, {0.2, 0.8, 0.3, 0.15},
 *              1 + 0.5*E_*(0.6*i_ + 0.3*k_));
 * @endcode
 *
 * @throws std::invalid_argument if an argument is out of range, or the name is used.
 * @throws std::runtime_error if the source does not exist.
 */
void Simulator::add_zone(const std::string& name,
                         const std::string& source_name,
                         const TRAIL_SOURCE& source,
                         const ZONE& shape,
                         const Vector3d& size,
                         const Vector4d& rgba,
                         const DQ& pose)
{
    const std::string function_name = error_msg_layout_ + "add_zone";
    if (name.empty())
        throw std::invalid_argument(function_name + ". The name cannot be empty.");
    Particles::Zone zone;
    zone.source_name = source_name;
    zone.source = source;
    zone.shape = shape;
    zone.size = Impl::_zone_size(shape, size, function_name);
    zone.rgba = Impl::_color(rgba, function_name);
    if (!pose.q.allFinite() || !is_unit(pose))
        throw std::invalid_argument(function_name + ". The pose must be a unit dual quaternion.");
    const DQ p = pose.translation(), r = pose.P();
    zone.position = {p.q(1), p.q(2), p.q(3)};
    zone.rotation = {r.q(0), r.q(1), r.q(2), r.q(3)};
    impl_->_check_source(source_name, source, function_name);
    if (impl_->_is_replayed(&Impl::ReplayNames::zones, name))
        return;
    if (!impl_->particles_.add_zone(name, zone))
        throw std::invalid_argument(function_name + ". The zone \"" + name + "\" already exists.");
}

/**
 * @brief Change the size of a zone, also while the simulation runs
 * @param name Name of the zone.
 * @param size In meters. See add_zone().
 * @throws std::invalid_argument if it is out of range.
 * @throws std::runtime_error if the zone does not exist.
 */
void Simulator::set_zone_size(const std::string& name, const Vector3d& size)
{
    const std::string function_name = error_msg_layout_ + "set_zone_size";
    if (impl_->_is_replayed(&Impl::ReplayNames::zones, name))
        return;
    const std::array<double, 3> checked = Impl::_zone_size(impl_->_zone(name, function_name).shape, size, function_name);
    if (!impl_->particles_.set_zone_size(name, checked))
        throw std::runtime_error(function_name + ". The zone \"" + name + "\" does not exist.");
}

/**
 * @brief Get the size of a zone, in meters. The numbers that its shape does not use are 0
 * @throws std::runtime_error if the zone does not exist.
 */
Vector3d Simulator::get_zone_size(const std::string& name) const
{
    const std::array<double, 3> size = impl_->_zone(name, error_msg_layout_ + "get_zone_size").size;
    return {size[0], size[1], size[2]};
}

/**
 * @brief Change the color of a zone, also while the simulation runs, e.g., when something enters it
 * @param name Name of the zone.
 * @param rgba Color and opacity, between 0 and 1.
 * @throws std::invalid_argument if it is out of range.
 * @throws std::runtime_error if the zone does not exist.
 */
void Simulator::set_zone_color(const std::string& name, const Vector4d& rgba)
{
    const std::string function_name = error_msg_layout_ + "set_zone_color";
    const std::array<float, 4> color = Impl::_color(rgba, function_name);
    if (impl_->_is_replayed(&Impl::ReplayNames::zones, name))
        return;
    if (!impl_->particles_.set_zone_color(name, color))
        throw std::runtime_error(function_name + ". The zone \"" + name + "\" does not exist.");
}

/**
 * @brief Get the color and the opacity of a zone
 * @throws std::runtime_error if the zone does not exist.
 */
Vector4d Simulator::get_zone_color(const std::string& name) const
{
    const std::array<float, 4> rgba = impl_->_zone(name, error_msg_layout_ + "get_zone_color").rgba;
    return {rgba[0], rgba[1], rgba[2], rgba[3]};
}

/**
 * @brief Show or hide a zone
 * @throws std::runtime_error if the zone does not exist.
 */
void Simulator::set_zone_visible(const std::string& name, const bool& flag)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::zones, name))
        return;
    if (!impl_->particles_.set_zone_visible(name, flag))
        throw std::runtime_error(error_msg_layout_ + "set_zone_visible. The zone \"" + name + "\" does not exist.");
}

/**
 * @throws std::runtime_error if the zone does not exist.
 */
bool Simulator::is_zone_visible(const std::string& name) const
{
    return impl_->_zone(name, error_msg_layout_ + "is_zone_visible").enabled;
}

/**
 * @brief Choose whether the Visualization and Layers panels list a zone. At first, they do
 *
 * It does not change what is drawn. For the zones that the user does not have to know about, e.g., many small ones that a program or
 * a plugin adds and removes all the time, which would hide the others in the list. The names of all are in get_zone_names().
 *
 * @throws std::runtime_error if the zone does not exist.
 */
void Simulator::set_zone_listed(const std::string& name, const bool& flag)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::zones, name))
        return;
    if (!impl_->particles_.set_zone_listed(name, flag))
        throw std::runtime_error(error_msg_layout_ + "set_zone_listed. The zone \"" + name + "\" does not exist.");
}

/**
 * @throws std::runtime_error if the zone does not exist.
 */
bool Simulator::is_zone_listed(const std::string& name) const
{
    return impl_->_zone(name, error_msg_layout_ + "is_zone_listed").listed;
}

/**
 * @throws std::runtime_error if the zone does not exist.
 */
void Simulator::remove_zone(const std::string& name)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::zones, name))
        return;
    if (!impl_->particles_.remove_zone(name))
        throw std::runtime_error(error_msg_layout_ + "remove_zone. The zone \"" + name + "\" does not exist.");
}

std::vector<std::string> Simulator::get_zone_names() const
{
    std::vector<std::string> names;
    for (const auto& [name, zone] : impl_->particles_.zones())
        names.push_back(name);
    return names;
}

/**
 * @brief Add a ghost: a transparent copy of a robot, or of a part of it, with other joint positions, e.g., the desired ones, only drawn
 * @param name Unique name of the ghost.
 * @param bodyname Name of the body that is copied, with everything attached below it: the base of a robot for all of it.
 * @param rgba Color and opacity, between 0 and 1. See set_ghost_color().
 *
 * The ghost is where its robot is, and moves with it, until the program changes its joints with set_ghost_joint_positions(), or
 * its base with set_ghost_base_pose(). It is not seen where it coincides with the robot. Nothing collides with it. It is removed
 * with its body, as the arrows.
 *
 * Example usage:
 * @code
 * sim.add_ghost("desired", "arm_base");
 * while (...)
 * {
 *     sim.set_joint_target_positions(robot.joint_names, q_desired);
 *     sim.set_ghost_joint_positions("desired", robot.joint_names, q_desired);
 * }
 * @endcode
 *
 * @throws std::invalid_argument if an argument is out of range, the name is used, or the body is the world.
 * @throws std::runtime_error if the body does not exist.
 */
void Simulator::add_ghost(const std::string& name, const std::string& bodyname, const Vector4d& rgba)
{
    const ModelLock::Use model(impl_->model_lock_);
    const std::string function_name = error_msg_layout_ + "add_ghost";
    if (name.empty())
        throw std::invalid_argument(function_name + ". The name cannot be empty.");
    Particles::Ghost ghost;
    ghost.source_name = bodyname;
    ghost.source = TRAIL_SOURCE::BODY;
    ghost.rgba = Impl::_color(rgba, function_name);
    impl_->_check_source(bodyname, TRAIL_SOURCE::BODY, function_name);
    if (bodyname == "world")
        throw std::invalid_argument(function_name + ". The world cannot have a ghost.");
    if (impl_->_is_replayed(&Impl::ReplayNames::ghosts, name))
        return;
    if (!impl_->particles_.add_ghost(name, ghost))
        throw std::invalid_argument(function_name + ". The ghost \"" + name + "\" already exists.");
}

/**
 * @brief Set the positions of some joints of a ghost, also while the simulation runs
 * @param name Name of the ghost.
 * @param jointnames Names of joints of its robot with one degree of freedom. The others keep their positions.
 * @param positions Their positions, in radians or meters.
 * @throws std::invalid_argument if the sizes are different, a position is not finite, or a joint is not of its robot or has several
 *         degrees of freedom.
 * @throws std::runtime_error if the ghost or a joint does not exist.
 */
void Simulator::set_ghost_joint_positions(const std::string& name, const std::vector<std::string>& jointnames,
                                          const VectorXd& positions)
{
    const ModelLock::Use model(impl_->model_lock_);
    const std::string function_name = error_msg_layout_ + "set_ghost_joint_positions";
    check_vector_size(jointnames, positions, "set_ghost_joint_positions");
    if (!positions.allFinite())
        throw std::invalid_argument(function_name + ". The positions must be finite.");
    if (impl_->_is_replayed(&Impl::ReplayNames::ghosts, name))
        return;
    const std::string source = impl_->_ghost(name, function_name).source_name;
    impl_->read_state([&](const mjData*) {
        for (const std::string& joint : jointnames)
            impl_->_ghost_joint(source, joint, function_name);  // it throws if the ghost does not have it
    });
    impl_->_change_ghost(name, function_name, [&](Particles::Ghost& ghost) {
        bool changed = false;
        for (std::size_t i = 0; i < jointnames.size(); i++)
        {
            const auto [it, is_new] = ghost.joints.try_emplace(jointnames[i], positions(i));
            changed = changed || is_new || it->second != positions(i);
            it->second = positions(i);
        }
        return changed;
    });
}

/**
 * @brief Get the positions of some joints of a ghost: those that were set, and those of its robot for the others
 * @param name Name of the ghost.
 * @param jointnames Names of joints of its robot with one degree of freedom.
 * @return Their positions, in radians or meters.
 * @throws std::invalid_argument if a joint is not of its robot or has several degrees of freedom.
 * @throws std::runtime_error if the ghost or a joint does not exist.
 */
VectorXd Simulator::get_ghost_joint_positions(const std::string& name, const std::vector<std::string>& jointnames) const
{
    const ModelLock::Use model(impl_->model_lock_);
    const std::string function_name = error_msg_layout_ + "get_ghost_joint_positions";
    const Particles::Ghost ghost = impl_->_ghost(name, function_name);
    VectorXd positions(jointnames.size());
    impl_->read_state([&](const mjData* d) {
        for (std::size_t i = 0; i < jointnames.size(); i++)
        {
            const int joint = impl_->_ghost_joint(ghost.source_name, jointnames[i], function_name);
            const auto it = ghost.joints.find(jointnames[i]);
            positions(i) = it != ghost.joints.end() ? it->second : d->qpos[impl_->m_->jnt_qposadr[joint]];
        }
    });
    return positions;
}

/**
 * @brief Set the pose of the base of a ghost, also while the simulation runs, e.g., the desired one of a humanoid
 * @param name Name of the ghost.
 * @param pose Pose of its body in the world (a unit dual quaternion). If the body has joints of one degree of freedom, the pose is
 *        that with them at their reference position, which is usually 0.
 * @throws std::invalid_argument if the pose is not a unit dual quaternion.
 * @throws std::runtime_error if the ghost does not exist.
 */
void Simulator::set_ghost_base_pose(const std::string& name, const DQ& pose)
{
    const ModelLock::Use model(impl_->model_lock_);
    const std::string function_name = error_msg_layout_ + "set_ghost_base_pose";
    if (!pose.q.allFinite() || !is_unit(pose))
        throw std::invalid_argument(function_name + ". The pose must be a unit dual quaternion.");
    const DQ p = pose.translation(), r = pose.P();
    const std::array<double, 7> base = {p.q(1), p.q(2), p.q(3), r.q(0), r.q(1), r.q(2), r.q(3)};
    impl_->_change_ghost(name, function_name, [&base](Particles::Ghost& ghost) {
        const bool changed = !ghost.has_base || ghost.base != base;
        ghost.has_base = true;
        ghost.base = base;
        return changed;
    });
}

/**
 * @brief Get the pose of a body of a ghost in the world, e.g., the desired pose of the hand that results from the desired joints
 * @param name Name of the ghost.
 * @param bodyname Name of a body of its robot.
 * @return A unit dual quaternion.
 * @throws std::invalid_argument if the body is not of its robot.
 * @throws std::runtime_error if the ghost or the body does not exist.
 */
DQ Simulator::get_ghost_body_pose(const std::string& name, const std::string& bodyname) const
{
    const ModelLock::Use model(impl_->model_lock_);
    const std::string function_name = error_msg_layout_ + "get_ghost_body_pose";
    const Particles::Ghost ghost = impl_->_ghost(name, function_name);
    return impl_->read_state([&](const mjData* d) {
        const int body = impl_->_get_body_handle(bodyname), root = mj_name2id(impl_->m_, mjOBJ_BODY, ghost.source_name.c_str());
        if (root < 0 || !impl_->_is_below(body, root))
            throw std::invalid_argument(function_name + ". The body \"" + bodyname + "\" is not \"" + ghost.source_name
                                        + "\" nor below it.");
        const Particles::BodyPose pose = Particles::ghost_poses(ghost, impl_->m_, d, root).at(body - root);
        return pose_from_mujoco(pose.position.data(), pose.rotation.data());
    });
}

/**
 * @brief Change the color of a ghost, also while the simulation runs, e.g., if the error is too large
 * @param name Name of the ghost.
 * @param rgba Color and opacity, between 0 and 1.
 * @throws std::invalid_argument if it is out of range.
 * @throws std::runtime_error if the ghost does not exist.
 */
void Simulator::set_ghost_color(const std::string& name, const Vector4d& rgba)
{
    const std::string function_name = error_msg_layout_ + "set_ghost_color";
    const std::array<float, 4> color = Impl::_color(rgba, function_name);
    impl_->_change_ghost(name, function_name, [&color](Particles::Ghost& ghost) {
        const bool changed = ghost.rgba != color;
        ghost.rgba = color;
        return changed;
    });
}

/**
 * @brief Get the color and the opacity of a ghost
 * @throws std::runtime_error if the ghost does not exist.
 */
Vector4d Simulator::get_ghost_color(const std::string& name) const
{
    const std::array<float, 4> rgba = impl_->_ghost(name, error_msg_layout_ + "get_ghost_color").rgba;
    return {rgba[0], rgba[1], rgba[2], rgba[3]};
}

/**
 * @brief Show or hide a ghost
 * @throws std::runtime_error if the ghost does not exist.
 */
void Simulator::set_ghost_visible(const std::string& name, const bool& flag)
{
    impl_->_change_ghost(name, error_msg_layout_ + "set_ghost_visible", [&flag](Particles::Ghost& ghost) {
        const bool changed = ghost.enabled != flag;
        ghost.enabled = flag;
        return changed;
    });
}

/**
 * @throws std::runtime_error if the ghost does not exist.
 */
bool Simulator::is_ghost_visible(const std::string& name) const
{
    return impl_->_ghost(name, error_msg_layout_ + "is_ghost_visible").enabled;
}

/**
 * @throws std::runtime_error if the ghost does not exist.
 */
void Simulator::remove_ghost(const std::string& name)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::ghosts, name))
        return;
    if (!impl_->particles_.remove_ghost(name))
        throw std::runtime_error(error_msg_layout_ + "remove_ghost. The ghost \"" + name + "\" does not exist.");
}

std::vector<std::string> Simulator::get_ghost_names() const
{
    std::vector<std::string> names;
    for (const auto& [name, ghost] : impl_->particles_.ghosts())
        names.push_back(name);
    return names;
}

/**
 * @brief Add a point cloud, e.g., what a depth camera or a LIDAR sees, or the points of a map. Only drawn
 * @param name Unique name of the point cloud.
 * @param source_name Name of what the points move with: a body, a site or a reference frame. The body "world" does not move.
 * @param source What the source is.
 * @param points A point per column, in meters, in the frame of the points, which is the source (see pose). At most a million. Those
 *        that are not finite are ignored, e.g., those that a sensor did not see. See set_point_cloud().
 * @param point_size Side of each point, in meters. The points are squares that face the camera.
 * @param rgba Color and opacity, between 0 and 1. The color is that of the points without their own one.
 * @param pose Pose of the frame of the points in the frame of the source (a unit dual quaternion), e.g., that of a sensor.
 *
 * It is drawn in the window, in the images of the cameras (see set_annotations_in_cameras()) and in the recordings, but not in the
 * depth. It is removed with its source, as the arrows.
 *
 * Example usage, with what a camera sees:
 * @code
 * sim.start_camera("head", 30, true);
 * sim.set_annotations_in_cameras(false);  // the camera must not see the points
 * sim.add_point_cloud("seen", "world", Simulator::TRAIL_SOURCE::BODY);
 * while (...)
 * {
 *     const auto cloud = sim.get_camera_point_cloud("head", 4);
 *     sim.set_point_cloud("seen", cloud.points, cloud.colors);
 * }
 * @endcode
 *
 * @throws std::invalid_argument if an argument is out of range, or the name is used.
 * @throws std::runtime_error if the source does not exist.
 */
void Simulator::add_point_cloud(const std::string& name,
                                const std::string& source_name,
                                const TRAIL_SOURCE& source,
                                const Eigen::Matrix3Xd& points,
                                const double& point_size,
                                const Vector4d& rgba,
                                const DQ& pose)
{
    const std::string function_name = error_msg_layout_ + "add_point_cloud";
    if (name.empty())
        throw std::invalid_argument(function_name + ". The name cannot be empty.");
    if (!(point_size > 0 && point_size <= 1))
        throw std::invalid_argument(function_name + ". The size of the points must be greater than 0 and at most 1 m.");
    if (!pose.q.allFinite() || !is_unit(pose))
        throw std::invalid_argument(function_name + ". The pose must be a unit dual quaternion.");
    Particles::Cloud cloud;
    cloud.source_name = source_name;
    cloud.source = source;
    cloud.points = Impl::_points(points, {}, function_name);
    cloud.size = static_cast<float>(point_size);
    cloud.rgba = Impl::_color(rgba, function_name);
    const DQ p = pose.translation(), r = pose.P();
    cloud.position = {p.q(1), p.q(2), p.q(3)};
    cloud.rotation = {r.q(0), r.q(1), r.q(2), r.q(3)};
    impl_->_check_source(source_name, source, function_name);
    if (impl_->_is_replayed(&Impl::ReplayNames::clouds, name))
        return;
    if (!impl_->particles_.add_cloud(name, cloud))
        throw std::invalid_argument(function_name + ". The point cloud \"" + name + "\" already exists.");
}

/**
 * @brief Set the points of a cloud, which replace the previous ones, also while the simulation runs
 * @param name Name of the point cloud.
 * @param points A point per column, in meters. Those that are not finite are ignored. Without points, nothing is drawn.
 * @param colors Red, green and blue of each point, per column, between 0 and 1. Without colors, that of the cloud.
 * @throws std::invalid_argument if there are more than a million points, there is not a color per point, or they are out of range.
 * @throws std::runtime_error if the point cloud does not exist.
 */
void Simulator::set_point_cloud(const std::string& name, const Eigen::Matrix3Xd& points, const Eigen::Matrix3Xd& colors)
{
    const std::string function_name = error_msg_layout_ + "set_point_cloud";
    const PointDataPtr data = Impl::_points(points, colors, function_name);
    if (impl_->_is_replayed(&Impl::ReplayNames::clouds, name))
        return;
    if (!impl_->particles_.set_cloud_points(name, data))
        throw std::runtime_error(function_name + ". The point cloud \"" + name + "\" does not exist.");
}

/**
 * @brief Get the points of a cloud, without those that were ignored
 * @return A point per column, in the frame of the points.
 * @throws std::runtime_error if the point cloud does not exist.
 */
Eigen::Matrix3Xd Simulator::get_point_cloud(const std::string& name) const
{
    const PointDataPtr points = impl_->_cloud(name, error_msg_layout_ + "get_point_cloud").points;
    return Eigen::Map<const Eigen::Matrix3Xf>(points->positions.data(), 3, static_cast<Eigen::Index>(points->size())).cast<double>();
}

/**
 * @brief Show or hide a point cloud
 * @throws std::runtime_error if the point cloud does not exist.
 */
void Simulator::set_point_cloud_visible(const std::string& name, const bool& flag)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::clouds, name))
        return;
    if (!impl_->particles_.set_cloud_visible(name, flag))
        throw std::runtime_error(error_msg_layout_ + "set_point_cloud_visible. The point cloud \"" + name + "\" does not exist.");
}

/**
 * @throws std::runtime_error if the point cloud does not exist.
 */
bool Simulator::is_point_cloud_visible(const std::string& name) const
{
    return impl_->_cloud(name, error_msg_layout_ + "is_point_cloud_visible").enabled;
}

/**
 * @throws std::runtime_error if the point cloud does not exist.
 */
void Simulator::remove_point_cloud(const std::string& name)
{
    if (impl_->_is_replayed(&Impl::ReplayNames::clouds, name))
        return;
    if (!impl_->particles_.remove_cloud(name))
        throw std::runtime_error(error_msg_layout_ + "remove_point_cloud. The point cloud \"" + name + "\" does not exist.");
}

std::vector<std::string> Simulator::get_point_cloud_names() const
{
    std::vector<std::string> names;
    for (const auto& [name, cloud] : impl_->particles_.clouds())
        names.push_back(name);
    return names;
}

/**
 * @brief Move an element to a layer, to show or hide everything in the layer at once with set_layer_visible()
 * @param type What the element is: a zone and an arrow can have the same name.
 * @param name Name of the element.
 * @param layer Name of the layer, which is created if it does not exist.
 *
 * Each element is in one layer, so it leaves the one where it was. At first, it is in the layer "default", or "sensors". What moves with a robot,
 * e.g., a zone, has its own layer.
 *
 * The bodies that hang from another one are in its layer, unless they have another one. So a robot moves whole, and a hand can have its
 * own layer. A body that goes to the layer of its parent follows it again. What is in the world itself, such as a floor, is always
 * shown.
 *
 * A camera or a light of the model is in the layer of its body too, unless it has another one. Its layer hides only its drawing (see
 * VIEW_OPTION::CAMERAS and VIEW_OPTION::LIGHTS): the camera has the same images, and the light shines the same.
 *
 * The sensors on the sites of the model are at first in the layer "sensors", to show or hide them all at once. LAYER_ELEMENT::SENSOR is a
 * site with all its sensors, e.g., those of an IMU, by the name of the site. Its layer hides the site too, and it measures the same. It is not
 * seen either if its body is hidden.
 *
 * The layers only change the view: a hidden body is simulated, and collides. save_model() writes the layers of the bodies, the cameras, the lights and the sensors as custom
 * texts of the model, which any program that uses MuJoCo ignores, and load_model() reads them.
 *
 * The recordings of start_state_recording() have the layers of everything, and their changes. In a replay, what the recording draws stays
 * in its layers: this does nothing with it.
 *
 * Example usage:
 * @code
 * for (const std::string& name : {"table limit", "wall limit"})
 *     sim.set_layer(Simulator::LAYER_ELEMENT::ZONE, name, "constraints");
 * sim.set_layer_visible("constraints", false);
 * sim.set_layer(Simulator::LAYER_ELEMENT::BODY, "shelf", "obstacles");
 * @endcode
 *
 * @throws std::invalid_argument if the name of the layer is empty, or the body is the world.
 * @throws std::runtime_error if the element does not exist.
 */
void Simulator::set_layer(const LAYER_ELEMENT& type, const std::string& name, const std::string& layer)
{
    const ModelLock::Use model(impl_->model_lock_);
    const std::string function_name = error_msg_layout_ + "set_layer";
    if (layer.empty())
        throw std::invalid_argument(function_name + ". The name of the layer cannot be empty.");
    if (!has_parent_layer(type) && impl_->_is_replayed(Impl::_replay_names(type), name))
        return;
    impl_->_change_layer(type, name, function_name, [&layer](std::string& current) { current = layer; });
    impl_->layers_.add(layer);
    impl_->layers_version_++;
}

/**
 * @brief The layer of an element
 * @throws std::runtime_error if the element does not exist.
 */
std::string Simulator::get_layer(const LAYER_ELEMENT& type, const std::string& name) const
{
    const ModelLock::Use model(impl_->model_lock_);
    std::string layer;
    impl_->_change_layer(type, name, error_msg_layout_ + "get_layer", [&layer](const std::string& current) { layer = current; });
    return layer;
}

/**
 * @brief Add an empty layer. It is not necessary before set_layer(), which creates it.
 * @throws std::invalid_argument if the name is empty or already used.
 */
void Simulator::add_layer(const std::string& layer)
{
    const std::string function_name = error_msg_layout_ + "add_layer";
    if (layer.empty())
        throw std::invalid_argument(function_name + ". The name of the layer cannot be empty.");
    if (!impl_->layers_.add(layer))
        throw std::invalid_argument(function_name + ". The layer \"" + layer + "\" already exists.");
    impl_->layers_version_++;
}

/**
 * @brief Show or hide everything in a layer
 *
 * An element is seen if it is shown (e.g., see set_zone_visible()) and its layer too. So what was hidden on its own stays hidden
 * when its layer is shown again. The elements of a hidden layer are not in the images of the cameras either, except its bodies: the
 * cameras are part of the simulation, and see what is there.
 *
 * A recording has everything, also what was hidden, so this can show it in the replay (see load_state_recording()). What is shown or
 * hidden during the replay stays like that until its end, although the layer was shown or hidden later in the simulation.
 *
 * @throws std::runtime_error if the layer does not exist.
 */
void Simulator::set_layer_visible(const std::string& layer, const bool& flag)
{
    if (!impl_->layers_.set_visible(layer, flag))
        throw std::runtime_error(error_msg_layout_ + "set_layer_visible. The layer \"" + layer + "\" does not exist.");
    impl_->layers_version_++;
}

/**
 * @throws std::runtime_error if the layer does not exist.
 */
bool Simulator::is_layer_visible(const std::string& layer) const
{
    if (!impl_->layers_.exists(layer))
        throw std::runtime_error(error_msg_layout_ + "is_layer_visible. The layer \"" + layer + "\" does not exist.");
    return impl_->layers_.is_visible(layer);
}

/**
 * @brief Remove a layer. Its elements are not removed: they go to the layer "default". In a replay, it does nothing if the layer has
 *        something that the recording draws.
 * @throws std::invalid_argument if it is the layer "default".
 * @throws std::runtime_error if the layer does not exist.
 */
void Simulator::remove_layer(const std::string& layer)
{
    const ModelLock::Use model(impl_->model_lock_);
    const std::string function_name = error_msg_layout_ + "remove_layer";
    if (layer == Layers::DEFAULT)
        throw std::invalid_argument(function_name + ". The layer \"" + layer + "\" cannot be removed.");
    if (!impl_->layers_.exists(layer))
        throw std::runtime_error(function_name + ". The layer \"" + layer + "\" does not exist.");
    if (impl_->replaying_)
        for (const LayerElement& element : impl_->_drawn_layer_elements())
            if (element.layer == layer && impl_->_is_replayed(Impl::_replay_names(element.type), element.name))
                return;
    impl_->body_layers_.empty_layer(impl_->m_, layer);
    impl_->particles_.empty_layer(layer);
    {
        std::lock_guard<std::mutex> lock(impl_->reference_frames_mutex_);
        for (auto& [name, frame] : impl_->reference_frames_)
            if (frame.layer == layer)
                frame.layer = Layers::DEFAULT;
    }
    {
        std::lock_guard<std::mutex> lock(impl_->trajectories_mutex_);
        impl_->_for_each_trajectory([&layer](Impl::Trajectory& t) {
            if (t.layer == layer)
                t.layer = Layers::DEFAULT;
        });
    }
    impl_->layers_.remove(layer);
    impl_->layers_version_++;
}

/**
 * @return The names of all the layers, in alphabetical order. There is always one: "default". There is another one, "sensors", if the model has
 *         sensors on its sites (see set_layer()), and "measurements" while there are some (see add_measurement()).
 */
std::vector<std::string> Simulator::get_layer_names() const
{
    return impl_->layers_.names();
}

/**
 * @brief Choose whether the images of the cameras have the arrows, the texts, the zones, the ghosts and the point clouds (the
 *        default)
 *
 * A real camera would not see them: turn them off if a program processes the images. The depth never has them, nor the images
 * rendered with Filament (set_image_renderer()).
 */
void Simulator::set_annotations_in_cameras(const bool& flag)
{
    impl_->particles_.annotations_in_cameras = flag;
}

bool Simulator::are_annotations_in_cameras() const
{
    return impl_->particles_.annotations_in_cameras;
}

/**
 * @brief Choose whether the images of the cameras have the smoke, the flames, the sparks, the confetti, the lasers and what the pens
 *        drew (the default), as those of a real camera
 *
 * The depth never has them, nor the images rendered with Filament (set_image_renderer()).
 */
void Simulator::set_particles_in_cameras(const bool& flag)
{
    impl_->particles_.in_cameras = flag;
}

bool Simulator::are_particles_in_cameras() const
{
    return impl_->particles_.in_cameras;
}

/**
 * @brief check_burst checks the arguments of emit_sparks() and emit_confetti()
 * @return The position, and the unit direction.
 */
static std::pair<Particles::Vector, Particles::Vector> check_burst(const DQ& position, const DQ& direction, const double& intensity,
                                                                   const double& speed, const std::string& function_name)
{
    if (!is_pure_quaternion(position) || !is_pure_quaternion(direction) || !position.q.allFinite() || !direction.q.allFinite())
        throw std::invalid_argument(function_name + ". The position and the direction must be pure quaternions.");
    const VectorXd p = position.vec3(), v = direction.vec3();
    if (v.norm() < DQ_threshold)
        throw std::invalid_argument(function_name + ". The direction cannot be zero.");
    _check_intensity(intensity, function_name);
    if (!(speed > 0 && speed <= 20))
        throw std::invalid_argument(function_name + ". The speed must be positive, up to 20 m/s.");
    auto to_float = [](const VectorXd& a) {
        return Particles::Vector{static_cast<float>(a(0)), static_cast<float>(a(1)), static_cast<float>(a(2))};
    };
    return {to_float(p), to_float(v.normalized())};
}

/**
 * @brief Make sparks jump from a point, only drawn
 * @param position Where they start, in the world (a pure quaternion).
 * @param direction Where they go, more or less (a pure quaternion, of any length).
 * @param intensity How many (100 with 1), how thick they are, and the size of the flash, from 0 (nothing) to 1.
 * @param speed That of the fastest ones, up to 20 m/s.
 *
 * They fall with the gravity of the model and bounce on its geometries, but they push nothing. For a continuous jet (e.g., of a
 * welding torch), call it many times with a low intensity.
 *
 * Example usage:
 * @code
 * sim.emit_sparks(sim.get_site_pose("torch_tip").translation(), k_, 0.5);
 * @endcode
 *
 * @throws std::invalid_argument if an argument is out of range.
 */
void Simulator::emit_sparks(const DQ& position, const DQ& direction, const double& intensity, const double& speed)
{
    const auto burst = check_burst(position, direction, intensity, speed, error_msg_layout_ + "emit_sparks");
    if (impl_->replay_has_particles_)  // the recording has its sparks
        return;
    const auto& [point, towards] = burst;
    impl_->particles_.emit_sparks(point, towards, static_cast<float>(intensity), static_cast<float>(speed));
    impl_->_record_burst(RecordedEvent::Type::SPARKS, point, towards, {intensity, speed});
}

/**
 * @brief Throw confetti from a point, e.g., when a robot does its task. Only drawn
 * @param position Where it starts, in the world (a pure quaternion).
 * @param direction Where it goes, more or less (a pure quaternion, of any length).
 * @param intensity How many pieces, from 0 (nothing) to 1 (300).
 * @param speed That of the fastest ones, up to 20 m/s. The air stops them soon: with 5 m/s, they go up about 1.5 m.
 * @param size Length of the pieces, up to 0.2 m. To see them from far away, larger ones are better.
 *
 * The pieces of paper tumble, fall slowly, and lie on the objects that they find, also if those move. They push nothing, and
 * vanish after 5 to 8 seconds.
 *
 * Example usage:
 * @code
 * sim.emit_confetti(sim.get_body_pose("box").translation(), k_, 0.5);
 * @endcode
 *
 * @throws std::invalid_argument if an argument is out of range.
 */
void Simulator::emit_confetti(const DQ& position, const DQ& direction, const double& intensity, const double& speed, const double& size)
{
    const auto burst = check_burst(position, direction, intensity, speed, error_msg_layout_ + "emit_confetti");
    if (!(size > 0 && size <= 0.2))
        throw std::invalid_argument(error_msg_layout_ + "emit_confetti. The size must be positive, up to 0.2 m.");
    if (impl_->replay_has_particles_)  // the recording has its confetti
        return;
    const auto& [point, towards] = burst;
    impl_->particles_.emit_confetti(point, towards, static_cast<float>(intensity), static_cast<float>(speed), static_cast<float>(size));
    impl_->_record_burst(RecordedEvent::Type::CONFETTI, point, towards, {intensity, speed, size});
}

/**
 * @brief Get the center of mass of a body and everything attached below it
 * @param bodyname Name of the body: the floating base for a whole robot, or, e.g., the first link of an
 *        arm for the arm.
 * @return Position in the world (a pure quaternion).
 *
 * @note MuJoCo computes it (subtree_com) from the masses of the model. As get_body_pose(), after
 *       trigger_next_simulation_step() it corresponds to the state before that step.
 * @note An object held by the robot is not included, unless it is attached to it in the model.
 * @throws std::runtime_error If the body does not exist
 */
DQ Simulator::get_center_of_mass(const std::string& bodyname) const
{
    const auto model = impl_->use_model();
    return impl_->read_state([&](const mjData* d) {
        const mjtNum* p = d->subtree_com + 3 * impl_->_get_body_handle(bodyname);
        return DQ(0, p[0], p[1], p[2]);
    });
}

/**
 * @brief Draw the center of mass of a body and everything attached below it (see get_center_of_mass())
 * @param bodyname Name of the body, e.g., the floating base of a robot.
 * @param radius Radius of the sphere, in meters.
 * @param opacity Between 0 (invisible) and 1 (opaque).
 * @param project_on_ground Draw a vertical line to the ground, with a disc where it lands.
 * @param projection_radius Radius of the disc, in meters. With 0, it is 0.6*radius.
 *
 * It is a sphere with a chess pattern, only drawn in the viewer. As the center of mass is usually inside
 * the robot, it is also seen through it, fainter. The projection is on the first surface below that
 * collides and is not of the robot (e.g., the floor, a step), or on z = 0 if there is none.
 *
 * Calling it again for the same body replaces its options. It is removed with its body, and by
 * load_model(). In HEADLESS mode it is stored but not drawn.
 *
 * @throws std::runtime_error If the body does not exist
 * @throws std::invalid_argument If the body is the world or has no mass, or the radius or the opacity is
 *         out of range
 */
void Simulator::add_center_of_mass(const std::string& bodyname,
                                   const double& radius,
                                   const double& opacity,
                                   const bool& project_on_ground,
                                   const double& projection_radius)
{
    const std::string function_name = error_msg_layout_ + "add_center_of_mass";
    const auto model = impl_->use_model();
    const int body = impl_->_get_body_handle(bodyname);
    if (body == 0 || impl_->m_->body_subtreemass[body] <= 0)
        throw std::invalid_argument(function_name + ". The body \"" + bodyname + "\" is the world or has no mass.");
    if (!std::isfinite(radius) || radius <= 0)
        throw std::invalid_argument(function_name + ". The radius must be positive.");
    if (!std::isfinite(projection_radius) || projection_radius < 0)
        throw std::invalid_argument(function_name + ". The radius of the projection must be non-negative.");
    if (!(opacity >= 0 && opacity <= 1))
        throw std::invalid_argument(function_name + ". The opacity must be between 0 and 1.");
    std::lock_guard<std::mutex> lock(impl_->centers_of_mass_mutex_);
    impl_->centers_of_mass_[bodyname] = {body, radius, opacity, project_on_ground, projection_radius};
}

/**
 * @brief Remove the drawing of a center of mass added with add_center_of_mass()
 * @throws std::runtime_error If it was not added
 */
void Simulator::remove_center_of_mass(const std::string& bodyname)
{
    std::lock_guard<std::mutex> lock(impl_->centers_of_mass_mutex_);
    if (impl_->centers_of_mass_.erase(bodyname) == 0)
        throw std::runtime_error(error_msg_layout_ + "remove_center_of_mass. The center of mass of \"" + bodyname
                                 + "\" was not added.");
}

/**
 * @brief Get the contacts of a body and everything attached below it, e.g., to know if a gripper touches an
 *        object, if a robot collides, or the force on each foot
 * @param bodyname Name of the body: the last link of an arm for its hand, or the base for the whole robot. With
 *        "world", all the contacts of the scene.
 * @return The contact points (see Contact). There can be several between the same two bodies, e.g., one at each
 *         corner of a box on the floor: the total force is their sum. It is empty if nothing touches the body.
 *
 * @code
 * for (const auto& contact : sim.get_contacts("arm_link6"))
 *     if (contact.other_body == "crate")
 *         sim.set_weld_enabled("grasp", true);
 * @endcode
 *
 * A contact between two bodies that are both included (e.g., a robot with itself) is given once.
 *
 * @note The contacts are those that MuJoCo computed in the last step, or when the robot was last moved. While
 *       the simulation runs, a program that reads them at a lower rate can miss a short one.
 * @note MuJoCo does not compute contacts between a body and its parent, between the objects on the same body
 *       (see SceneBuilder), nor between two that never move (e.g., a FIXED box and the floor).
 * @throws std::runtime_error If the body does not exist
 */
std::vector<Simulator::Contact> Simulator::get_contacts(const std::string& bodyname) const
{
    const auto model = impl_->use_model();
    const int body = impl_->_get_body_handle(bodyname);
    return impl_->read_state([&](const mjData* d) {
        const mjModel* m = impl_->m_;
        auto name_of = [m](const int& id) -> std::string {
            const char* name = id < 0 ? nullptr : mj_id2name(m, mjOBJ_BODY, id);
            return name ? name : "";
        };
        std::vector<Contact> contacts;
        for (const BodyContact& c : impl_->_get_contacts(d))
        {
            const bool includes[2] = {is_attached_to(m, c.bodies[0], body), is_attached_to(m, c.bodies[1], body)};
            if (!includes[0] && !includes[1])
                continue;
            // If both are included, the other one is that with the lowest id, e.g., the world
            const int k = includes[0] && includes[1] ? (c.bodies[1] >= c.bodies[0] ? 1 : 0) : (includes[1] ? 1 : 0);
            const double sign = k == 1 ? 1 : -1;  // the normal and the force are those on bodies[1]
            Contact& contact = contacts.emplace_back();
            contact.body = name_of(c.bodies[k]);
            contact.other_body = name_of(c.bodies[1 - k]);
            contact.point = DQ(0, c.point[0], c.point[1], c.point[2]);
            contact.normal = DQ(0, sign*c.normal[0], sign*c.normal[1], sign*c.normal[2]);
            contact.force = DQ(0, sign*c.force[0], sign*c.force[1], sign*c.force[2]);
            contact.distance = c.distance;
        }
        return contacts;
    });
}

/**
 * @brief Get the shortest distance between two bodies, e.g., to avoid a collision before there is a contact
 * @param bodyname,other_bodyname Names of the bodies. Each one includes everything attached below it, e.g.,
 *        the base is the whole robot. If one is attached below the other, only the geometries of the upper one
 *        itself count: two links of an arm, or a robot and the "world", which is the floor.
 * @return The distance, the closest points, and the bodies that they belong to (see Distance)
 *
 * @code
 * const auto d = sim.get_distance("arm_base", "table");
 * if (d.distance < 0.05)
 *     std::cout << d.body << " is close to the table" << std::endl;
 * @endcode
 *
 * Only the geometries that can collide count (not those that are only seen), even if MuJoCo does not compute
 * the contacts between these two. A mesh is its convex hull, as in the contacts.
 *
 * @note The joined links of a robot usually overlap: their distance is negative.
 * @note While the simulation runs, the next step waits until the distance is computed.
 * @throws std::runtime_error If a body does not exist or has no geometries that collide, if one is a height
 *         field or an SDF, or if both are planes
 * @throws std::invalid_argument If both are the same body
 */
Simulator::Distance Simulator::get_distance(const std::string& bodyname,
                                            const std::string& other_bodyname) const
{
    return get_distance(bodyname, other_bodyname, BODY_SCOPE::BRANCH, BODY_SCOPE::BRANCH);
}

/**
 * @brief Get the shortest distance between two sets of collision geometries from any thread.
 * @param bodyname,other_bodyname Names of the first and second bodies.
 * @param from,to BODY uses only that body's geometries. BRANCH includes its descendants unless the other body is one of them.
 * @return Signed distance in meters, closest points in the world frame and the names of their bodies.
 * @note While the simulation runs, the next step waits until the distance is computed.
 * @throws std::invalid_argument If a scope is invalid or both names refer to the same body.
 * @throws std::runtime_error If a body is missing, either set has no collision geometries or the geometry pair is unsupported.
 * @code
 * using Scope = Simulator::BODY_SCOPE;
 * const auto d = sim.get_distance("torso", "robot_base", Scope::BODY, Scope::BRANCH);
 * @endcode
 */
Simulator::Distance Simulator::get_distance(const std::string& bodyname, const std::string& other_bodyname,
                                            const BODY_SCOPE& from, const BODY_SCOPE& to) const
{
    const std::string function_name = error_msg_layout_ + "get_distance";
    check_body_scopes(from, to, function_name);
    const auto model = impl_->use_model();
    const int body = impl_->_get_body_handle(bodyname);
    const int other_body = impl_->_get_body_handle(other_bodyname);
    if (body == other_body)
        throw std::invalid_argument(function_name + ". Both are the body \"" + bodyname + "\".");
    return impl_->read_state([&](const mjData* d) {
        return impl_->_public_distance(impl_->_get_distance(d, body, other_body, function_name, {from, to}));
    });
}

/**
 * @brief Get the support polygon of a robot: the convex hull, seen from above, of its contacts with the
 *        environment
 * @param bodyname Name of the body: the floating base for the whole robot. As in get_center_of_mass(), it
 *        includes everything attached below it.
 * @return The vertices in the world (pure quaternions), counterclockwise from above. Each one is a contact
 *         point, with its own height. There are two if the support is a line (e.g., the trot of a quadruped),
 *         one if it is a point, and none in the air.
 *
 * Only the contacts that hold the robot from below count: those whose normal is at most 60 degrees from the
 * vertical (e.g., not a hand on a wall), and that are not of the robot with itself. A foot that carries less
 * than 1% of the weight does not count either, so that the polygon does not flicker when it grazes the ground.
 *
 * @note The contacts are those that MuJoCo computed in the last step, or when the robot was last moved.
 * @throws std::runtime_error If the body does not exist
 * @throws std::invalid_argument If the body is the world
 */
std::vector<DQ> Simulator::get_support_polygon(const std::string& bodyname) const
{
    const auto model = impl_->use_model();
    const int body = impl_->_get_body_handle(bodyname);
    if (body == 0)
        throw std::invalid_argument(error_msg_layout_ + "get_support_polygon. The body is the world.");
    const std::vector<Point> polygon = impl_->read_state([&](const mjData* d) {
        return impl_->_get_support_polygon(d, body);
    });
    std::vector<DQ> vertices;
    for (const Point& p : polygon)
        vertices.push_back(DQ(0, p[0], p[1], p[2]));
    return vertices;
}

/**
 * @brief Get the static stability margin of a robot: the horizontal distance from its center of mass to the
 *        border of its support polygon (see get_center_of_mass() and get_support_polygon())
 * @param bodyname Name of the body, e.g., the floating base of a robot.
 * @return Distance in meters: positive if the center of mass is above the polygon, negative if it is outside
 *         or the support is a line or a point, and -infinity if there is no support.
 *
 * @note It tells if the robot is balanced when it is still or moves slowly. A robot that walks fast can have a
 *       negative margin without falling. The polygon is horizontal, so on stairs and steep slopes it is an
 *       approximation.
 * @throws std::runtime_error If the body does not exist
 * @throws std::invalid_argument If the body is the world
 */
double Simulator::get_stability_margin(const std::string& bodyname) const
{
    const auto model = impl_->use_model();
    const int body = impl_->_get_body_handle(bodyname);
    if (body == 0)
        throw std::invalid_argument(error_msg_layout_ + "get_stability_margin. The body is the world.");
    return impl_->read_state([&](const mjData* d) {
        return stability_margin(impl_->_get_support_polygon(d, body), d->subtree_com + 3 * body);
    });
}

/**
 * @brief Draw the support polygon of a robot (see get_support_polygon())
 * @param bodyname Name of the body, e.g., the floating base of a robot.
 * @param opacity Of the area, between 0 (only the border) and 1 (opaque).
 *
 * It is green if the center of mass is above it, and red otherwise. It is only drawn in the viewer, and
 * also seen through the robot, fainter. With add_center_of_mass(), the projection of the center of mass is
 * drawn too.
 *
 * Calling it again for the same body replaces its opacity. It is removed with its body, and by
 * load_model(). In HEADLESS mode it is stored but not drawn.
 *
 * @throws std::runtime_error If the body does not exist
 * @throws std::invalid_argument If the body is the world, or the opacity is out of range
 */
void Simulator::add_support_polygon(const std::string& bodyname, const double& opacity)
{
    const std::string function_name = error_msg_layout_ + "add_support_polygon";
    const auto model = impl_->use_model();
    const int body = impl_->_get_body_handle(bodyname);
    if (body == 0)
        throw std::invalid_argument(function_name + ". The body is the world.");
    if (!(opacity >= 0 && opacity <= 1))
        throw std::invalid_argument(function_name + ". The opacity must be between 0 and 1.");
    std::lock_guard<std::mutex> lock(impl_->support_polygons_mutex_);
    impl_->support_polygons_[bodyname] = {body, opacity};
}

/**
 * @brief Remove the drawing of a support polygon added with add_support_polygon()
 * @throws std::runtime_error If it was not added
 */
void Simulator::remove_support_polygon(const std::string& bodyname)
{
    std::lock_guard<std::mutex> lock(impl_->support_polygons_mutex_);
    if (impl_->support_polygons_.erase(bodyname) == 0)
        throw std::runtime_error(error_msg_layout_ + "remove_support_polygon. The support polygon of \"" + bodyname
                                 + "\" was not added.");
}

/**
 * @brief add_harness holds a body towards an anchor point in the world, as the harness a robot
 *        hangs from while it is tested
 * @param bodyname The body
 * @param anchor The anchor point in the world (a pure quaternion, e.g., 3*k_)
 * @param length The length of the harness (m)
 * @param stiffness (N/m)
 * @param damping (N s/m)
 * @param type ROPE (only pulls, when it is taut) or SPRING (also pushes)
 * @param attachment Where the harness pulls the body, in the body frame (a pure quaternion, e.g.,
 *        0.2*k_). By default, the origin of the body.
 * @param swing_damping How fast the robot stops swinging and turning (1/s), for any mass: the swing
 *        decays as exp(-swing_damping*t/2). With the default, 0.5, it halves about every 3 s. With 0,
 *        the robot swings forever.
 *
 * Before each step, the body is pulled towards the anchor with
 *     stiffness*(distance - length) - damping*(velocity of the attachment point towards the anchor)
 * which does not stop the swing, sideways: swing_damping does, with a force and a torque against the
 * linear and angular momentum of the whole robot. Both act only while the harness pulls or pushes
 * (not when a rope is slack).
 * The default stiffness and damping are those of the elastic band of unitree_mujoco. The harness
 * stays after a reset, and a new one replaces the one of the body, if any.
 *
 * @throws std::runtime_error if the body does not exist, or the anchor or the attachment point is
 *         not a pure quaternion
 * @throws std::invalid_argument if the body is the world, or a value is negative
 */
void Simulator::add_harness(const std::string& bodyname,
                            const DQ& anchor,
                            const double& length,
                            const double& stiffness,
                            const double& damping,
                            const HARNESS_TYPE& type,
                            const DQ& attachment,
                            const double& swing_damping)
{
    const auto model = impl_->use_model();
    const int body = impl_->_get_body_handle(bodyname);
    if (body == 0)
        throw std::invalid_argument(error_msg_layout_ + "add_harness. The world cannot have a harness.");
    if (impl_->_ignore_in_replay())
        return;
    impl_->drawings_version_++;

    Impl::Harness harness;
    harness.body = body;
    impl_->_set_harness_values(harness, {anchor, length, stiffness, damping, type, attachment, swing_damping, true},
                               error_msg_layout_ + "add_harness");
    std::lock_guard<std::mutex> lock(impl_->command_mutex_);
    impl_->harnesses_[bodyname] = harness;
}

/**
 * @brief set_harness_length changes the length of the harness of a body, e.g., to lower the body
 *        to the ground
 * @throws std::runtime_error if the body has no harness
 * @throws std::invalid_argument if the length is negative
 */
void Simulator::set_harness_length(const std::string& bodyname, const double& length)
{
    const ModelLock::Use model(impl_->model_lock_);
    if (impl_->_ignore_in_replay())
        return;
    impl_->drawings_version_++;
    if (length < 0)
        throw std::invalid_argument(error_msg_layout_ + "set_harness_length. The length must be non-negative.");
    std::lock_guard<std::mutex> lock(impl_->command_mutex_);
    impl_->_harness(bodyname).length = length;
}

/**
 * @brief set_harness_enabled releases (false) or holds again (true) the body of a harness
 * @throws std::runtime_error if the body has no harness
 */
void Simulator::set_harness_enabled(const std::string& bodyname, const bool& flag)
{
    const ModelLock::Use model(impl_->model_lock_);
    if (impl_->_ignore_in_replay())
        return;
    impl_->drawings_version_++;
    std::lock_guard<std::mutex> lock(impl_->command_mutex_);
    impl_->_harness(bodyname).enabled = flag;
}

/**
 * @brief remove_harness
 * @throws std::runtime_error if the body has no harness
 */
void Simulator::remove_harness(const std::string& bodyname)
{
    const ModelLock::Use model(impl_->model_lock_);
    if (impl_->_ignore_in_replay())
        return;
    impl_->drawings_version_++;
    std::lock_guard<std::mutex> lock(impl_->command_mutex_);
    impl_->_harness(bodyname);
    impl_->harnesses_.erase(bodyname);
}

/**
 * @brief The names of the bodies that have a harness
 */
std::vector<std::string> Simulator::get_harness_names() const
{
    const ModelLock::Use model(impl_->model_lock_);
    std::lock_guard<std::mutex> lock(impl_->command_mutex_);
    std::vector<std::string> names;
    for (const auto& [name, harness] : impl_->harnesses_)
        names.push_back(name);
    return names;
}

/**
 * @brief The values of the harness of a body, including the changes made in the GUI
 * @throws std::runtime_error if the body has no harness
 */
Simulator::Harness Simulator::get_harness(const std::string& bodyname) const
{
    const ModelLock::Use model(impl_->model_lock_);
    std::lock_guard<std::mutex> lock(impl_->command_mutex_);
    return impl_->_harness_values(impl_->_harness(bodyname));
}

/**
 * @brief Change the values of the harness of a body, as the Properties panel of the GUI, also while the simulation runs
 * @code
 * Simulator::Harness harness = sim.get_harness("trunk");
 * harness.anchor = harness.anchor + 0.1*i_;
 * sim.set_harness("trunk", harness);
 * @endcode
 * @throws std::runtime_error if the body has no harness, or a point is not a pure quaternion
 * @throws std::invalid_argument if a value is negative
 */
void Simulator::set_harness(const std::string& bodyname, const Harness& harness)
{
    const ModelLock::Use model(impl_->model_lock_);
    if (impl_->_ignore_in_replay())
        return;
    impl_->drawings_version_++;
    std::lock_guard<std::mutex> lock(impl_->command_mutex_);
    impl_->_set_harness_values(impl_->_harness(bodyname), harness, error_msg_layout_ + "set_harness");
}

/**
 * @brief The names of the welds of the model (those added with SceneBuilder::add_weld(), and the
 *        MuJoCo `<weld>` elements), in the order of the model
 */
std::vector<std::string> Simulator::get_weld_names() const
{
    const auto model = impl_->use_model();
    std::vector<std::string> names;
    for (int i = 0; i < impl_->m_->neq; i++)
        if (const char* name = mj_id2name(impl_->m_, mjOBJ_EQUALITY, i); name && impl_->m_->eq_type[i] == mjEQ_WELD)
            names.push_back(name);
    return names;
}

/**
 * @brief Enable or disable a weld, e.g., to grasp and release an object, also while the simulation runs
 * @param weldname Name of the weld (see SceneBuilder::add_weld()).
 * @param flag True: from now on, its bodies keep the relative pose that they have now, whether they touch or
 *        not. If it was already enabled, nothing changes. False: they are released.
 *
 * reset_simulation() leaves the welds as they start (those of add_weld(), disabled), and edit_scene()
 * keeps them as they are.
 *
 * @note It is a constraint of MuJoCo, which is a bit soft: the relative pose can change slightly under load.
 * @note The bodies still collide with each other. Do not enable a weld while they are pressed together.
 * @note To teleport a welded object (e.g., set_base_pose()), disable the weld first: otherwise, it pulls it
 *       back.
 * @note The object does not become part of the robot: get_center_of_mass() and get_joint_gravity_forces() do
 *       not include it.
 * @note For a MuJoCo `<weld>` between sites, it holds one site at the other one.
 * @throws std::runtime_error If there is no weld with that name
 */
void Simulator::set_weld_enabled(const std::string& weldname, const bool& flag)
{
    const auto model = impl_->use_model();
    impl_->modify_state([&]() { impl_->_set_weld_enabled(weldname, flag); });
}

/**
 * @brief Check if a weld is enabled (see set_weld_enabled())
 * @throws std::runtime_error If there is no weld with that name
 */
bool Simulator::is_weld_enabled(const std::string& weldname) const
{
    const auto model = impl_->use_model();
    return impl_->read_state([&](const mjData* d) { return d->eq_active[impl_->_weld_id(weldname)] != 0; });
}


/**
 * @brief Get names of all joints in the loaded model
 * @param only_single_dof If true, return only the named hinge and slide joints, which are the
 *        ones the joint methods (get_joint_positions(), etc.) accept. Use it with floating-base
 *        robots, whose free joint (often unnamed) is accessed with get_base_pose() instead.
 * @return Vector containing the names of the joints
 *
 * Returns the names of all joints defined in the MuJoCo XML model.
 * The order of joint names corresponds to the joint indices in MuJoCo.
 *
 * Example usage:
 * @code
 * Simulator robot;
 * robot.load_model("robot.xml");
 * std::vector<std::string> all_joints = robot.get_joint_names();
 * std::cout << "Robot has " << all_joints.size() << " joints:" << std::endl;
 * for (const auto& joint : all_joints) {
 *     std::cout << "  - " << joint << std::endl;
 * }
 * @endcode
 *
 * @note This method is useful for discovering available joints without
 *       manually specifying them from the XML file.
 */
std::vector<std::string> Simulator::get_joint_names(const bool& only_single_dof) const
{
    const auto model = impl_->use_model();
    return impl_->_get_joint_names(only_single_dof);
}


/**
 * @brief Get what the actuator of a joint takes as its command, to know which function moves it: e.g., the velocity given to an actuator
 *        of positions would be an angle for it
 * @param jointname Name of a hinge or slide joint
 * @return Its kind (see JOINT_ACTUATOR). If the joint has several actuators, it is that of the first one, which is the one that
 *         the methods of this class command.
 *
 * It can be called from any thread.
 *
 * @code
 * if (sim.get_joint_actuator("elbow") == Simulator::JOINT_ACTUATOR::VELOCITY)
 *     sim.set_joint_target_velocities({"elbow"}, VectorXd::Constant(1, 0.5));
 * @endcode
 *
 * @throws std::runtime_error If the joint does not exist
 * @throws std::invalid_argument If it is not a hinge nor a slide joint
 */
Simulator::JOINT_ACTUATOR Simulator::get_joint_actuator(const std::string& jointname) const
{
    const auto model = impl_->use_model();
    return impl_->_get_joint_actuator(jointname);
}


/**
 * @brief Reset simulation to initial state
 *
 * Resets all simulation state variables (joint positions, velocities, actuator states,
 * contact forces, and simulation time) to the initial conditions defined in the XML model.
 * Site poses modified with set_site_pose() are also restored, and the objects cut with cut_object() are whole again (if it is
 * called from a thread that is not the main one, in the next call of should_close_window()).
 *
 * @throws std::runtime_error If no model is loaded
 *
 * @warning This instantly teleports the robot without dynamics. Use only for resetting
 *          experiments or recovering from invalid states, not during active control.
 *
 * @see load_model() for loading initial configuration
 * @see set_joint_positions() for teleporting to specific configurations
 */
void Simulator::reset_simulation() {
    if (impl_->replaying_)
    {
        impl_->_set_replay_step(0);
        return;
    }
    impl_->_restore_cut_objects();
    const auto model = impl_->use_model();
    impl_->reset();
}

/**
 * @brief Reset simulation to a keyframe defined in the XML model
 * @param keyframe Name of the keyframe (`<keyframe><key name="..."/></keyframe>`)
 *
 * Like reset_simulation(), but the state (qpos, qvel, ctrl, time, etc.) is taken from the
 * keyframe. Floating-base robots usually need it: their initial configuration (qpos0) often
 * places the base inside the floor or the legs straight, and models such as the ones in MuJoCo
 * Menagerie provide a standing keyframe (e.g., "home" or "stand"), whose ctrl also makes the
 * position actuators hold that pose.
 *
 * @throws std::runtime_error If no model is loaded or the keyframe does not exist
 */
void Simulator::reset_simulation(const std::string& keyframe)
{
    auto find_keyframe = [&]() {
        const int id = mj_name2id(impl_->m_, mjOBJ_KEY, keyframe.c_str());
        if (id == -1)
            throw std::runtime_error(error_msg_layout_ + "reset_simulation. The keyframe \"" + keyframe
                                     + "\" does not exist in the XML model.");
        return id;
    };
    {
        const auto model = impl_->use_model();
        find_keyframe();
    }
    if (impl_->replaying_)
    {
        impl_->_set_replay_step(0);
        return;
    }
    impl_->_restore_cut_objects();
    const auto model = impl_->use_model();
    impl_->reset(find_keyframe());
}

struct Simulator::SimulationState::Data
{
    Impl::SavedState state;
};

/**
 * @brief Get the state of the simulation, to go back to it later with set_state()
 * @return The simulation time; the positions and velocities of the joints and the floating bases, the poses of the kinematic
 *         bodies and of the sites, which welds are enabled, the commands of the actuators, the external wrenches and
 *         the harnesses.
 *
 * The properties of the scene (masses, colors, lights, etc.) are not part of the state.
 *
 * @throws std::runtime_error If no model is loaded
 */
Simulator::SimulationState Simulator::get_state() const
{
    const auto model = impl_->use_model();
    SimulationState state;
    state.data_ = std::make_shared<const SimulationState::Data>(SimulationState::Data{impl_->save_state()});
    state.time_ = state.data_->state.time;
    return state;
}

/**
 * @brief Go back to a state of the simulation
 * @param state From get_state(), of this object or of another one with the same scene. It can be used many times.
 *
 * In the same scene, the simulation continues exactly as it did from that state if it gets the same commands in
 * the same steps, which needs the stepped simulation (trigger_next_simulation_step()). In real time, the commands arrive at
 * slightly different steps each time.
 *
 * If the scene was edited in between, the elements are found by their names, and the new ones stay as they are. The harnesses
 * that were added or removed later are not removed or added. As in reset_simulation(), the plots and the trails start again.
 *
 * @throws std::invalid_argument If the state is empty
 * @throws std::runtime_error If no model is loaded, or the state is of another scene
 */
void Simulator::set_state(const SimulationState& state)
{
    const auto model = impl_->use_model();
    const std::string function_name = error_msg_layout_ + "set_state";
    if (state.empty())
        throw std::invalid_argument(function_name + ". The state is empty: use one from get_state().");
    impl_->restore_state(state.data_->state, function_name);
}


/**
 * @brief Record the simulation in a file, to replay it later (see load_state_recording())
 * @param file Its name must end in .mjrec. It is replaced, if it exists.
 *
 * The file has the model, with its meshes and textures, so it can be opened in another computer; the state and the commands
 * of each step; and what the program gives: the signals of plot(), the messages of log_message(), the reference frames, the
 * trajectories, the harnesses and the layers (see set_layer()). For a video of the window, see start_recording().
 *
 * It works in the two ways to run the simulation, also if it is already running. Each step only copies its values in memory,
 * and another thread writes them. In real time, if the disk cannot keep up for about 10 s, the steps that do not fit are not
 * recorded, and a message tells how many. With trigger_next_simulation_step(), the simulation waits for the disk instead.
 *
 * The recording ends with stop_state_recording(), when the scene is edited (edit_scene(), but not cut_object()), or when another
 * model is loaded. If the program crashes, the file can be replayed until about a second before.
 *
 * Call it from the main thread.
 *
 * @throws std::invalid_argument If the name does not end in .mjrec
 * @throws std::runtime_error If no model is loaded, the simulation is already recorded, a recording is being replayed, or the
 *         file cannot be created
 */
void Simulator::start_state_recording(const std::string& file)
{
    _check_model();
    impl_->_start_state_recording(file, error_msg_layout_ + "start_state_recording");
}

/**
 * @brief Complete the recording started with start_state_recording(). Without one, it does nothing.
 * @throws std::runtime_error If it could not be written (e.g., the disk is full)
 */
void Simulator::stop_state_recording()
{
    impl_->_stop_state_recording();
    std::string error;
    {
        std::lock_guard<std::mutex> lock(impl_->state_recorder_mutex_);
        error.swap(impl_->state_recording_error_);
    }
    if (!error.empty())
        throw std::runtime_error(error_msg_layout_ + "stop_state_recording. " + error);
}

/**
 * @brief Whether the simulation is being recorded (see start_state_recording())
 */
bool Simulator::is_state_recording() const
{
    return impl_->_state_recorder() != nullptr;
}

/**
 * @brief Load a recording of start_state_recording(), to replay it as if it was being simulated
 * @param file The .mjrec file.
 *
 * It loads the model of the recording, as load_model() (call it while no other thread uses this object), and shows its
 * first instant. start_simulation() then replays it in real time, and trigger_next_simulation_step() replays a step. All
 * the getters, the sensors, the cameras, the plots and the trails give what happened in the simulation at each instant:
 * @code
 * sim.load_state_recording("experiment.mjrec");
 * sim.start_simulation();
 * while (!sim.should_close_window())
 *     show(sim.get_joint_positions(joints), sim.get_simulation_time());
 * @endcode
 *
 * The commands, the teleports and the forces of the program have no effect, so the program that made the recording can also be
 * used to replay it. What it plots or draws with the names of the recording is ignored, and the rest is added. The scene cannot be
 * edited. reset_simulation() goes back to the beginning. The replay stops at the end of the recording.
 *
 * end_replay() continues with the simulation from the instant shown.
 *
 * @throws std::runtime_error If the file cannot be read, or it is not a recording
 */
void Simulator::load_state_recording(const std::string& file)
{
    impl_->plugins_.check_model_can_change("load_state_recording");
    impl_->_load_state_recording(file);
    impl_->file_history_.add_recent(file);
}

/**
 * @brief Whether a recording is being replayed: from load_state_recording() until end_replay() or load_model()
 */
bool Simulator::is_replaying() const
{
    return impl_->replaying_;
}

/**
 * @brief Leave the recording, and simulate from the instant that it shows, with the commands that it had
 *
 * The program can then send commands again, and the scene can be edited. If the simulation was running, it goes on. The wrenches of
 * set_external_wrench() are not kept. Without a recording, it does nothing.
 */
void Simulator::end_replay()
{
    impl_->_end_replay();
}

/**
 * @brief Go to an instant of the recording
 * @param seconds From the beginning of the recording. It is limited to its duration.
 *
 * It works also while it is replayed. The plots and the trails show the 10 s before that instant.
 *
 * @throws std::runtime_error If no recording is being replayed
 */
void Simulator::set_replay_time(const double& seconds)
{
    const std::string function_name = error_msg_layout_ + "set_replay_time";
    if (!impl_->replaying_)
        throw std::runtime_error(function_name + ". No recording is being replayed (see load_state_recording()).");
    if (std::isnan(seconds))
        throw std::invalid_argument(function_name + ". The time is not a number.");
    impl_->_set_replay_step(std::lround(std::clamp(seconds, 0.0, get_replay_duration()) / impl_->replay_timestep_));
}

/**
 * @brief The instant of the recording that is shown, in seconds from its beginning
 *
 * get_simulation_time() gives the time that the simulation had then, which is different if it was not recorded from zero, or if it
 * was reset.
 * @return 0 if no recording is being replayed
 */
double Simulator::get_replay_time() const
{
    return static_cast<double>(impl_->replay_step_) * impl_->replay_timestep_;
}

/**
 * @brief The duration of the recording, in seconds of the simulation (0 if no recording is being replayed)
 */
double Simulator::get_replay_duration() const
{
    return static_cast<double>(impl_->replay_steps_) * impl_->replay_timestep_;
}

/**
 * @brief Set how fast start_simulation() replays the recording
 * @param speed 1: as it was (the default); 0.5: at half the speed; -1: backwards.
 * @throws std::invalid_argument If it is zero (see stop_simulation()) or not finite
 */
void Simulator::set_replay_speed(const double& speed)
{
    if (!std::isfinite(speed) || speed == 0)
        throw std::invalid_argument(error_msg_layout_ + "set_replay_speed. The speed must be finite, and not zero.");
    std::lock_guard<std::mutex> lock(impl_->physics_mutex_);
    impl_->_set_replay_speed(speed);
}

double Simulator::get_replay_speed() const
{
    return impl_->replay_speed_;
}

/**
 * @brief Write signals of a recording in a .csv file, e.g., to analyze them in Python or MATLAB
 * @param recording The file of start_state_recording().
 * @param file The .csv file. It is replaced, if it exists.
 * @param signals What to write. By default, all the joints, the sensors and the signals of plot().
 *
 * Each row has the values of the same instant, with all their digits:
 * - time: that of the simulation.
 * - Joints: NAME.position, NAME.velocity and, with an actuator, NAME.command (its control) and NAME.force. Free joints:
 *   the pose (x, y, z, qw, qx, qy, qz) and the velocities of MuJoCo (vx, vy, vz in the world, wx, wy, wz in the body), with the name
 *   of the body if the joint has none.
 * - Sensors: NAME, or NAME[0], NAME[1], ...
 * - Bodies and sites: the pose in the world (x, y, z, qw, qx, qy, qz).
 * - Signals of the program: their last value, as the sensors. Empty before the first one.
 *
 * It needs neither a window nor a loaded model, and it can be called from any thread.
 *
 * @throws std::invalid_argument If there is no such joint, sensor, etc.
 * @throws std::runtime_error If the recording cannot be read, or the file cannot be written
 */
void Simulator::export_state_recording(const std::string& recording, const std::string& file,
                                       const RecordedSignals& signals)
{
    export_recording(recording, file, signals);
}


/**
 * @brief Get the names of the floating bases in the model
 * @return Names of the bodies that have a free joint (e.g., {"pelvis"} for a humanoid). Unnamed
 *         bodies are skipped.
 *
 * Use these names with get_base_pose(), set_base_pose(), get_base_twist() and set_base_twist().
 */
std::vector<std::string> Simulator::get_floating_base_names() const
{
    const auto model = impl_->use_model();
    return impl_->_get_floating_base_names();
}

/**
 * @brief Get the pose of a floating base
 * @param bodyname Name of the body that owns the free joint (see get_floating_base_names()).
 * @return Unit dual quaternion with the pose of the body frame in the world.
 *
 * Together with get_joint_positions() for the limbs, this is the full configuration of a
 * floating-base robot. For instance, use it as the reference frame of the DQ_SerialManipulator
 * of each leg.
 *
 * @note It is read from the state (qpos), so it reflects the latest simulation step.
 * @throws std::runtime_error If the body does not exist or has no free joint
 */
DQ Simulator::get_base_pose(const std::string& bodyname) const
{
    const auto model = impl_->use_model();
    return impl_->read_state([&](const mjData* d) { return impl_->_get_base_pose(d, bodyname); });
}

/**
 * @brief Teleport a floating base (no dynamics)
 * @param bodyname Name of the body that owns the free joint.
 * @param pose Unit dual quaternion with the desired pose of the body frame in the world.
 *
 * Like set_joint_positions(), this writes the state directly. The velocity of the base is kept;
 * set it with set_base_twist() (e.g., to zero) if needed.
 *
 * @throws std::runtime_error If the body does not exist or has no free joint, or the pose is
 *         not a unit dual quaternion
 */
void Simulator::set_base_pose(const std::string& bodyname, const DQ& pose)
{
    if (!is_unit_pose(pose))
        throw std::runtime_error(error_msg_layout_ + "set_base_pose. The pose must be a unit dual quaternion!");
    const auto model = impl_->use_model();
    impl_->modify_state([&]() {
        impl_->_set_base_pose(bodyname, pose);
        // update body/site poses, etc. to match the new base pose
        mj_forward(impl_->m_, impl_->d_);
    });
}

/**
 * @brief Get the twist of a floating base
 * @param bodyname Name of the body that owns the free joint.
 * @param reference_frame Frame in which the twist is expressed: WORLD_FRAME (default) or BODY_FRAME.
 * @return Pure dual quaternion with the twist of the body.
 *
 * Let x = r + 0.5*E_*p*r be the pose returned by get_base_pose(), w the angular velocity of the
 * body and p_dot the linear velocity of the body origin p.
 *
 * WORLD_FRAME: the twist is expressed in the world (inertial) frame, and its reference point is
 * the world origin:
 *
 *     xi = w + E_*(p_dot + cross(p, w)),    x_dot = 0.5*xi*x,
 *
 *   - primary part, w: angular velocity of the body, in the world frame.
 *   - dual part, p_dot + cross(p, w): linear velocity of the point of the body (extended as a
 *     rigid body) that is at the world origin, in the world frame. It is NOT the velocity of the
 *     body origin, p_dot, unless w = 0 or p = 0. Recover p_dot with
 *         p_dot = xi.D() - cross(x.translation(), xi.P())
 *
 * BODY_FRAME: the twist is expressed in the body frame, and its reference point is the body
 * origin:
 *
 *     xi_body = w_body + E_*p_dot_body = Ad(conj(x), xi),    x_dot = 0.5*x*xi_body,
 *
 *   - primary part, w_body = conj(r)*w*r: angular velocity of the body, in the body frame.
 *   - dual part, p_dot_body = conj(r)*p_dot*r: linear velocity of the body origin, in the body frame.
 *
 * @note MuJoCo stores the velocity of a free joint (qvel) in a third, mixed form: the linear
 *       velocity of the body origin in the world frame, followed by the angular velocity in the
 *       body frame. This method converts it, so qvel never needs to be handled directly.
 *
 * @see set_base_twist()
 * @throws std::runtime_error If the body does not exist or has no free joint
 */
DQ Simulator::get_base_twist(const std::string& bodyname, const REFERENCE_FRAME& reference_frame) const
{
    const auto model = impl_->use_model();
    return impl_->read_state([&](const mjData* d) { return impl_->_get_base_twist(d, bodyname, reference_frame); });
}

/**
 * @brief Set the twist of a floating base (no dynamics)
 * @param bodyname Name of the body that owns the free joint.
 * @param twist Pure dual quaternion with the desired twist, expressed in reference_frame with the
 *        same convention as get_base_twist().
 * @param reference_frame Frame in which the twist is expressed: WORLD_FRAME (default) or BODY_FRAME.
 *
 * Build the twist from the velocities you want with
 *
 *     // WORLD_FRAME: w and p_dot (velocity of the body origin p) in the world frame
 *     const DQ p = get_base_pose(bodyname).translation();
 *     set_base_twist(bodyname, w + E_*(p_dot + cross(p, w)));
 *
 *     // BODY_FRAME: w_body and p_dot_body (velocity of the body origin) in the body frame
 *     set_base_twist(bodyname, w_body + E_*p_dot_body, REFERENCE_FRAME::BODY_FRAME);
 *
 * In the world frame, the cross(p, w) term matters: xi = w alone (no dual part) rotates the body
 * about the world origin, so its origin moves on a circle. To spin the body in place, use
 * xi = w + E_*cross(p, w), or w_body alone in the body frame.
 *
 * Like set_base_pose(), it writes the state directly and bypasses the dynamics. The twist then
 * evolves with the physics (gravity, contacts, ...) during the next steps.
 *
 * @see get_base_twist() and the twist_open_loop example
 * @throws std::runtime_error If the body does not exist or has no free joint, or the twist is
 *         not a pure dual quaternion
 */
void Simulator::set_base_twist(const std::string& bodyname, const DQ& twist,
                               const REFERENCE_FRAME& reference_frame)
{
    if (!is_pure(twist))
        throw std::runtime_error(error_msg_layout_ + "set_base_twist. The twist must be a pure dual quaternion!");
    const auto model = impl_->use_model();
    impl_->modify_state([&]() {
        impl_->_set_base_twist(bodyname, twist, reference_frame);
        // update velocity-dependent quantities
        mj_forward(impl_->m_, impl_->d_);
    });
}

/**
 * @brief Get the pose of a body frame
 * @param bodyname Name of the body (e.g., a foot, the trunk or a hand).
 * @return Unit dual quaternion with the pose of the body frame in the world.
 *
 * @note Like get_site_pose(), it is computed at the beginning of each simulation step, so after
 *       trigger_next_simulation_step() it corresponds to the state before that step.
 * @throws std::runtime_error If the body does not exist
 */
DQ Simulator::get_body_pose(const std::string& bodyname) const
{
    const auto model = impl_->use_model();
    return impl_->read_state([&](const mjData* d) { return impl_->_get_body_pose(d, bodyname); });
}

/**
 * @brief Move a kinematic body
 * @param bodyname Name of a KINEMATIC body (SceneBuilder::BODY::KINEMATIC, or a body with
 *        mocap="true" in the XML).
 * @param pose Unit dual quaternion with the desired pose of the body frame in the world.
 *
 * Kinematic bodies are moved by the program, not by the physics: gravity and contacts do not move
 * them, but they collide with and push FREE objects and robots. Call it as often as needed, e.g.,
 * in every iteration of the control loop to follow a trajectory; it is cheap (it only updates the
 * kinematics). Like the other teleports, it takes effect at once, also while the simulation runs
 * in real time. reset_simulation() puts the body back at its initial pose.
 *
 * @note MuJoCo treats the moved body as having zero velocity in the contacts, so an object resting
 *       on a moving kinematic platform slides instead of being carried by friction.
 * @throws std::runtime_error If the body does not exist, or the pose is not a unit dual quaternion
 * @throws std::invalid_argument If the body is not kinematic (FIXED bodies never move; FREE bodies
 *         are moved with set_base_pose())
 */
void Simulator::set_body_pose(const std::string& bodyname, const DQ& pose)
{
    if (!is_unit_pose(pose))
        throw std::runtime_error(error_msg_layout_ + "set_body_pose. The pose must be a unit dual quaternion!");
    const auto model = impl_->use_model();
    impl_->modify_state([&]() { impl_->_set_body_pose(bodyname, pose); });
}

/**
 * @brief Set where a body starts: its pose in the model, which it has after reset_simulation() and in save_model()
 * @param bodyname An object, a robot fixed to the world, a floating base, or a link of a robot.
 * @param pose The pose in the world.
 *
 * - A FIXED body, e.g., the base of an arm, with all its links, has the new pose at once, also while the simulation runs.
 * - A FREE or a KINEMATIC body is only moved now if the simulation has not started (its time is 0). In the keyframes, where it
 *   can start somewhere else, it is moved in the same way. To move it now, see set_base_pose() and set_body_pose().
 *
 * - A link (a body on another one, or with joints), with what it carries, has the new pose at once, with its joints where they are now: its place in
 *   the body that carries it changes, and the axes of its joints move with it.
 *
 * It is what the gizmo of the GUI does before the simulation starts. Call it from the main thread. As edit_scene(), it makes the
 * GUI forget the changes that it could undo.
 *
 * @throws std::invalid_argument If there is no such body, or it is the world
 * @throws std::runtime_error If the pose is not a unit dual quaternion
 */
void Simulator::set_initial_pose(const std::string& bodyname, const DQ& pose)
{
    _check_model();
    const std::string function_name = error_msg_layout_ + "set_initial_pose";
    if (!is_unit_pose(pose))
        throw std::runtime_error(function_name + ". The pose must be a unit dual quaternion!");
    impl_->_change_model([&]() { impl_->_set_initial_pose(bodyname, pose, function_name); });
    impl_->_update_moved_links();
}

/**
 * @brief Apply a wrench, expressed in the body frame, to a body from now on, e.g., to push a robot, as dragging it with the mouse in the GUI (Ctrl + drag)
 * @param bodyname The body: a FREE object, a floating base or a link of a robot.
 * @param wrench f + E_*tau, as in get_wrench(): the force (N) and the torque (N m) about the origin of the body, both
 *        expressed in the body frame. DQ(0) stops it.
 *
 * It turns with the body, as the force of a propeller. To push in a direction of the world, give it in each iteration of the
 * control loop, with the rotation r of the body:
 *
 * @code
 * const DQ r = sim.get_body_pose("box").P();
 * sim.set_external_wrench("box", conj(r)*f*r + E_*(conj(r)*tau*r));  // f and tau in the world
 * @endcode
 *
 * It replaces the previous one of the same body, and it acts together with the harness of the body, if it has one. It is
 * removed by reset_simulation().
 *
 * @see get_external_wrench(), get_contact_wrench()
 * @throws std::invalid_argument If the wrench is not a pure dual quaternion, or nothing can push the body: the world, or a
 *         FIXED or KINEMATIC one
 * @throws std::runtime_error If there is no such body
 */
void Simulator::set_external_wrench(const std::string& bodyname, const DQ& wrench)
{
    const auto model = impl_->use_model();
    const std::string function_name = error_msg_layout_ + "set_external_wrench";
    if (!is_pure(wrench) || !wrench.q.allFinite())
        throw std::invalid_argument(function_name + ". The wrench must be a pure dual quaternion.");
    const int body = impl_->_get_body_handle(bodyname);
    // One that does not move any more, after a change in the scene, can still be left without its wrench
    const mjModel* m = impl_->m_;
    const bool moves = m->body_dofnum[m->body_weldid[body]] > 0;  // it, or the body that carries it, has joints
    if (body == 0 || (!moves && !wrench.q.isZero(0)))
        throw std::invalid_argument(function_name + ". The body \"" + bodyname + "\" cannot be pushed: it is not moved by the "
                                    "physics.");
    if (impl_->_ignore_in_replay())
        return;
    Impl::ExternalWrench external{body, {wrench.q(1), wrench.q(2), wrench.q(3)}, {wrench.q(5), wrench.q(6), wrench.q(7)}};
    std::lock_guard<std::mutex> lock(impl_->command_mutex_);
    if (wrench.q.isZero(0))
        impl_->external_wrenches_.erase(bodyname);
    else
        impl_->external_wrenches_[bodyname] = external;
}

/**
 * @brief Get the wrench that set_external_wrench() applies to a body, expressed in the body frame
 * @param bodyname The body.
 * @return f + E_*tau, in N and N m, expressed in the body frame, with the torque about its origin, or DQ(0) if there is none.
 *         It does not include other forces, e.g., those of the mouse in the GUI, the harness or the contacts (see
 *         get_contact_wrench()).
 * @throws std::runtime_error If there is no such body
 */
DQ Simulator::get_external_wrench(const std::string& bodyname) const
{
    const auto model = impl_->use_model();
    impl_->_get_body_handle(bodyname);
    std::lock_guard<std::mutex> lock(impl_->command_mutex_);
    const auto it = impl_->external_wrenches_.find(bodyname);
    if (it == impl_->external_wrenches_.end())
        return DQ(0);
    const Impl::ExternalWrench& w = it->second;
    return DQ(0, w.force[0], w.force[1], w.force[2], 0, w.torque[0], w.torque[1], w.torque[2]);
}

/**
 * @brief Get the wrench of all the contacts of a body, expressed in the body frame, e.g., that of the ground on a foot, or of
 *        an object on a gripper
 * @param bodyname The body, with everything attached below it: the last link of an arm for its hand, or the base for the whole
 *        robot. The contacts between them are not included.
 * @return f + E_*tau, in N and N m, expressed in the body frame, with the torque about its origin: what the rest of the scene
 *         does to the body. It is DQ(0) if nothing touches it.
 *
 * It is the sum of those of get_contacts(), which gives each one, in the world. As them, it is that of the last step.
 *
 * @throws std::invalid_argument If the body is the world, which includes everything
 * @throws std::runtime_error If there is no such body
 */
DQ Simulator::get_contact_wrench(const std::string& bodyname) const
{
    const auto model = impl_->use_model();
    const int body = impl_->_get_body_handle(bodyname);
    if (body == 0)
        throw std::invalid_argument(error_msg_layout_ + "get_contact_wrench. The world includes all the bodies: there are no "
                                    "contacts with others.");
    return impl_->read_state([&](const mjData* d) {
        const mjModel* m = impl_->m_;
        mjtNum force[3] = {0, 0, 0}, torque[3] = {0, 0, 0};  // in the world
        for (const BodyContact& c : impl_->_get_contacts(d))
        {
            const bool includes[2] = {is_attached_to(m, c.bodies[0], body), is_attached_to(m, c.bodies[1], body)};
            if (includes[0] == includes[1])
                continue;
            const double sign = includes[1] ? 1 : -1;  // the force is that on bodies[1]
            mjtNum arm[3], torque_of_force[3];
            mju_sub3(arm, c.point.data(), d->xpos + 3 * body);
            mju_cross(torque_of_force, arm, c.force.data());
            mju_addToScl3(force, c.force.data(), sign);
            mju_addToScl3(torque, c.torque.data(), sign);
            mju_addToScl3(torque, torque_of_force, sign);
        }
        mjtNum f[3], tau[3];
        mju_mulMatTVec3(f, d->xmat + 9 * body, force);
        mju_mulMatTVec3(tau, d->xmat + 9 * body, torque);
        return DQ(0, f[0], f[1], f[2], 0, tau[0], tau[1], tau[2]);
    });
}

/**
 * @brief The values of a site, including the changes made in the GUI and with set_site_pose()
 * @throws std::invalid_argument If there is no such site
 */
Simulator::SiteProperties Simulator::get_site_properties(const std::string& sitename) const
{
    const auto model = impl_->use_model();
    const ElementValues v = impl_->_element_values(mjOBJ_SITE, sitename, error_msg_layout_ + "get_site_properties");
    return {pose_from_mujoco(v.pos, v.quat), impl_->_site_shape(v.shape), Vector3d(v.size[0], v.size[1], v.size[2]),
            Vector4d(v.rgba[0], v.rgba[1], v.rgba[2], v.rgba[3])};
}

/**
 * @brief Change the pose, the shape, the size and the color of a site, as the Properties panel of the GUI
 * @code
 * auto target = sim.get_site_properties("target");
 * target.rgba = {0, 1, 0, 0.5};
 * sim.set_site_properties("target", target);
 * @endcode
 *
 * The scene is not recompiled, so it is fast, and it can be called while the simulation runs, from the main thread. The site is
 * like that from then on: also after reset_simulation() and edit_scene(), and in save_model(). (The pose of set_site_pose() is
 * lost in a reset.) As edit_scene(), it makes the GUI forget the changes that it could undo.
 *
 * @throws std::invalid_argument If there is no such site, or a value is not valid
 */
void Simulator::set_site_properties(const std::string& sitename, const SiteProperties& properties)
{
    _check_model();
    const std::string function_name = error_msg_layout_ + "set_site_properties";
    ElementValues values = impl_->_element_values(mjOBJ_SITE, sitename, function_name);
    if (!is_unit_pose(properties.pose))
        throw std::invalid_argument(function_name + ". The pose must be a unit dual quaternion!");
    if (!(properties.rgba.array() >= 0 && properties.rgba.array() <= 1).all())
        throw std::invalid_argument(function_name + ". The color must be between 0 and 1.");
    values.shape = SceneBuilder::Impl::to_mujoco(properties.shape);
    const int sizes = values.shape == mjGEOM_SPHERE ? 1
                      : values.shape == mjGEOM_CAPSULE || values.shape == mjGEOM_CYLINDER ? 2 : 3;
    for (int k = 0; k < sizes; k++)
        if (!std::isfinite(properties.size(k)) || !(properties.size(k) > 0))
            throw std::invalid_argument(function_name + ". The size must be positive.");
    pose_to_mujoco(properties.pose, values.pos, values.quat);
    std::copy(properties.size.data(), properties.size.data() + 3, values.size);
    for (int k = 0; k < 4; k++)
        values.rgba[k] = static_cast<float>(properties.rgba(k));
    values.moved = values.new_shape = true;
    impl_->_change_model([&]() { impl_->_set_element_values(values); });
}

/**
 * @brief The values of a camera of the model, including the changes made in the GUI
 * @throws std::invalid_argument If there is no such camera
 */
Simulator::CameraProperties Simulator::get_camera_properties(const std::string& cameraname) const
{
    const auto model = impl_->use_model();
    const ElementValues v = impl_->_element_values(mjOBJ_CAMERA, cameraname, error_msg_layout_ + "get_camera_properties");
    return {pose_from_mujoco(v.pos, v.quat), v.fovy};
}

/**
 * @brief Change the pose and the field of view of a camera of the model, as the Properties panel of the GUI. See
 *        set_site_properties().
 *
 * If the model gives the focal length of the camera and the size of its sensor, its field of view cannot be changed.
 * @throws std::invalid_argument If there is no such camera, or a value is not valid
 */
void Simulator::set_camera_properties(const std::string& cameraname, const CameraProperties& properties)
{
    _check_model();
    const std::string function_name = error_msg_layout_ + "set_camera_properties";
    ElementValues values = impl_->_element_values(mjOBJ_CAMERA, cameraname, function_name);
    if (!is_unit_pose(properties.pose))
        throw std::invalid_argument(function_name + ". The pose must be a unit dual quaternion!");
    if (!(properties.fovy > 0 && properties.fovy < 180))
        throw std::invalid_argument(function_name + ". The field of view must be between 0 and 180 degrees.");
    pose_to_mujoco(properties.pose, values.pos, values.quat);
    values.moved = true;
    values.new_shape = values.fovy != properties.fovy;
    values.fovy = properties.fovy;
    impl_->_change_model([&]() { impl_->_set_element_values(values); });
}

/**
 * @brief The values of a light of the model, including the changes made in the GUI
 * @throws std::invalid_argument If there is no such light
 */
Simulator::LightProperties Simulator::get_light_properties(const std::string& lightname) const
{
    const auto model = impl_->use_model();
    const ElementValues v = impl_->_element_values(mjOBJ_LIGHT, lightname, error_msg_layout_ + "get_light_properties");
    mjtNum direction[3];
    light_direction(v.quat, direction);
    return {DQ(0, v.pos[0], v.pos[1], v.pos[2]), DQ(0, direction[0], direction[1], direction[2]),
            v.light_type == mjLIGHT_DIRECTIONAL, v.active, v.shadows, v.cutoff, Vector3d(v.rgba[0], v.rgba[1], v.rgba[2])};
}

/**
 * @brief Change a light of the model, as the Properties panel of the GUI: its position, direction, color, etc. See
 *        set_site_properties().
 * @code
 * auto lamp = sim.get_light_properties("lamp");
 * lamp.enabled = false;
 * sim.set_light_properties("lamp", lamp);
 * @endcode
 * @throws std::invalid_argument If there is no such light, or a value is not valid
 */
void Simulator::set_light_properties(const std::string& lightname, const LightProperties& properties)
{
    _check_model();
    const std::string function_name = error_msg_layout_ + "set_light_properties";
    ElementValues values = impl_->_element_values(mjOBJ_LIGHT, lightname, function_name);
    if (!is_pure_quaternion(properties.position) || !is_pure_quaternion(properties.direction)
        || !properties.position.q.allFinite() || !properties.direction.q.allFinite() || !(properties.direction.q.norm() > mjMINVAL))
        throw std::invalid_argument(function_name + ". The position and the direction must be pure quaternions, and the "
                                    "direction not zero.");
    if (!(properties.color.array() >= 0 && properties.color.array() <= 1).all())
        throw std::invalid_argument(function_name + ". The color must be between 0 and 1.");
    if (!(properties.cutoff > 0 && properties.cutoff <= 180))
        throw std::invalid_argument(function_name + ". The cutoff must be between 0 and 180 degrees.");
    const VectorXd position = properties.position.vec3(), direction = properties.direction.vec3();
    mju_copy3(values.pos, position.data());
    light_quat(direction.data(), values.quat);
    if (properties.directional)
        values.light_type = mjLIGHT_DIRECTIONAL;
    else if (values.light_type == mjLIGHT_DIRECTIONAL)
        values.light_type = mjLIGHT_SPOT;
    values.active = properties.enabled;
    values.shadows = properties.shadows;
    values.cutoff = static_cast<float>(properties.cutoff);
    for (int k = 0; k < 3; k++)
        values.rgba[k] = static_cast<float>(properties.color(k));
    values.moved = values.new_shape = true;
    impl_->_change_model([&]() { impl_->_set_element_values(values); });
}

/**
 * @brief How bright a light of the model is: the largest component of its color (see LightProperties)
 * @throws std::invalid_argument If there is no such light
 */
double Simulator::get_light_intensity(const std::string& lightname) const
{
    const auto model = impl_->use_model();
    return impl_->_element_values(mjOBJ_LIGHT, lightname, error_msg_layout_ + "get_light_intensity").intensity();
}

/**
 * @brief Make a light of the model brighter or darker, as the Intensity slider of the Properties panel of the GUI. See
 *        set_site_properties().
 * @param lightname The light.
 * @param intensity The new value of the largest component of its color, up to 1. The default of MuJoCo is 0.7. To turn the
 *        light off, set LightProperties::enabled to false.
 *
 * The color of the light keeps its hue. Its ambient and specular colors, which only the XML file can set one by one, change
 * in the same proportion.
 * @code
 * sim.set_light_intensity("lamp", 0.3);
 * @endcode
 * @throws std::invalid_argument If there is no such light, or the intensity is not larger than 0 and up to 1
 */
void Simulator::set_light_intensity(const std::string& lightname, const double& intensity)
{
    _check_model();
    const std::string function_name = error_msg_layout_ + "set_light_intensity";
    ElementValues values = impl_->_element_values(mjOBJ_LIGHT, lightname, function_name);
    if (!(intensity > 0 && intensity <= 1))
        throw std::invalid_argument(function_name + ". The intensity must be larger than 0, and up to 1.");
    values.set_intensity(static_cast<float>(intensity));
    values.moved = false;
    values.new_shape = true;
    impl_->_change_model([&]() { impl_->_set_element_values(values); });
}

/**
 * @brief How bright the headlight is, the light that moves with the camera (0: it is turned off)
 */
double Simulator::get_headlight_intensity() const
{
    const auto model = impl_->use_model();
    std::lock_guard<std::mutex> lock(impl_->physics_mutex_);
    return headlight_intensity(read_headlight(impl_->m_->vis));
}

/**
 * @brief Make the headlight brighter or darker, as the Headlight slider of the Visualization panel of the GUI. It is the
 *        light that moves with the camera, without shadows.
 * @param intensity The largest component of its diffuse color, up to 1, as in set_light_intensity(). 0 turns it off, and
 *        it keeps its colors. The default of MuJoCo is 0.4.
 *
 * It is part of the model: it is kept by edit_scene() and written by save_model(), and the images of the cameras of the model
 * have it too. Another model has its own.
 * @throws std::invalid_argument If the intensity is not between 0 and 1
 */
void Simulator::set_headlight_intensity(const double& intensity)
{
    _check_model();
    if (!(intensity >= 0 && intensity <= 1))
        throw std::invalid_argument(error_msg_layout_ + "set_headlight_intensity. The intensity must be between 0 and 1.");
    impl_->_change_model([&]() {
        ElementValues values = read_headlight(impl_->m_->vis);
        mujoco_stage::set_headlight_intensity(values, static_cast<float>(intensity));
        impl_->_set_element_values(values);
    });
}

/**
 * @brief Make the viewer camera follow a body
 * @param bodyname Name of the body to follow (e.g., the floating base). An empty name releases
 *        the camera, which then stays where it is.
 *
 * The camera looks at the center of mass of the body and its children, so a walking robot stays
 * in view. The mouse still rotates and zooms the camera. It does nothing in HEADLESS mode, and it
 * is cleared by load_model().
 *
 * @throws std::runtime_error If the body does not exist
 */
void Simulator::set_camera_tracking(const std::string& bodyname)
{
    _check_model();
    const int body_id = bodyname.empty() ? -1 : impl_->_get_body_handle(bodyname);
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    impl_->view_transition_.reset();
    impl_->camera_tracking_body_ = bodyname;
    mjvCamera& cam = impl_->cam_;
    if (body_id == -1)
    {
        cam.type = mjCAMERA_FREE;
        cam.trackbodyid = -1;
        return;
    }
    cam.trackbodyid = body_id;
    cam.type = mjCAMERA_TRACKING;
    cam.fixedcamid = -1;
}

/**
 * @brief Plot a value of the program in the Plots panel of the GUI, against the simulation time
 * @param name Name of the signal, e.g., "error". Each signal has its own plot, which appears with its first value.
 * @param value The value now. Call it as often as needed, e.g., in every iteration of the control loop: it only copies
 *        the value, and the window draws it later. If the simulation time does not advance (e.g., it is paused), only
 *        the last value is kept.
 *
 * It can be called from any thread. Without the GUI (see set_gui_enabled()) it does nothing, so the same program
 * works in HEADLESS mode. The panel keeps the last 60 s. reset_simulation() empties the plots, and load_model()
 * removes them.
 *
 * @throws std::invalid_argument If the name is empty
 */
void Simulator::plot(const std::string& name, const double& value)
{
    _check_model();
    if (name.empty())
        throw std::invalid_argument(error_msg_layout_ + "plot. The name of the signal cannot be empty.");
    impl_->_plot(name, get_simulation_time(), &value, 1);
}

/**
 * @brief Plot a vector of the program in the Plots panel of the GUI, with a line per element (see the other plot())
 * @param name Name of the signal, e.g., "q_dot"
 * @param values The values now, e.g., of the joints, or vec4() or vec8() of a DQ
 * @throws std::invalid_argument If the name or the vector is empty
 */
void Simulator::plot(const std::string& name, const VectorXd& values)
{
    _check_model();
    if (name.empty())
        throw std::invalid_argument(error_msg_layout_ + "plot. The name of the signal cannot be empty.");
    if (values.size() == 0)
        throw std::invalid_argument(error_msg_layout_ + "plot. The signal \"" + name + "\" has no values.");
    impl_->_plot(name, get_simulation_time(), values.data(), static_cast<std::size_t>(values.size()));
}

/**
 * @brief Plot a joint in the Plots panel of the GUI, sampled at each step, as its Add button
 * @param jointname A joint with a degree of freedom (hinge or slide).
 * @param signal See JOINT_SIGNAL.
 *
 * Call it from the main thread, after load_model(), which removes the plots. Without the GUI it does nothing.
 * @throws std::runtime_error If there is no such joint
 * @throws std::invalid_argument If it is a ball or a free joint
 */
void Simulator::plot_joint(const std::string& jointname, const JOINT_SIGNAL& signal)
{
    _check_model();
    const int joint = mj_name2id(impl_->m_, mjOBJ_JOINT, jointname.c_str());
    if (joint < 0)
        throw std::runtime_error(error_msg_layout_ + "plot_joint. There is no joint \"" + jointname + "\" in the model.");
    if (impl_->m_->jnt_type[joint] != mjJNT_HINGE && impl_->m_->jnt_type[joint] != mjJNT_SLIDE)
        throw std::invalid_argument(error_msg_layout_ + "plot_joint. The joint \"" + jointname + "\" has more than one "
                                    "degree of freedom.");
    using Kind = MujocoGui::PlotSource::Kind;
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (impl_->gui_)
        impl_->gui_->add_plot(impl_->m_, signal == JOINT_SIGNAL::POSITION   ? Kind::JOINT_POSITION
                                         : signal == JOINT_SIGNAL::VELOCITY ? Kind::JOINT_VELOCITY
                                                                            : Kind::JOINT_FORCE, joint);
}

/**
 * @brief Plot a sensor in the Plots panel of the GUI, sampled at each step (see plot_joint())
 * @param sensorname The sensor (see get_sensor_names()).
 * @throws std::runtime_error If there is no such sensor
 */
void Simulator::plot_sensor(const std::string& sensorname)
{
    _check_model();
    const int sensor = mj_name2id(impl_->m_, mjOBJ_SENSOR, sensorname.c_str());
    if (sensor < 0)
        throw std::runtime_error(error_msg_layout_ + "plot_sensor. There is no sensor \"" + sensorname + "\" in the model.");
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (impl_->gui_)
        impl_->gui_->add_plot(impl_->m_, MujocoGui::PlotSource::Kind::SENSOR, sensor);
}

/**
 * @brief Remove the plots of a joint, a sensor, or a signal of plot(), as their close button. It does nothing if there are none.
 *
 * A signal of the program is only hidden: the user can show it again.
 */
void Simulator::remove_plot( const std::string& name)
{
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (impl_->gui_)
        impl_->gui_->remove_plot(name);
}

/**
 * @brief Remove all the plots, as the button of the Plots panel (see remove_plot())
 */
void Simulator::remove_plots()
{
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (impl_->gui_)
        impl_->gui_->remove_plots();
}

/**
 * @brief Set how many seconds of simulation the plots show (10, by default)
 * @param seconds From 1 to 60.
 * @throws std::invalid_argument If it is not in that range
 */
void Simulator::set_plot_time(const int& seconds)
{
    if (seconds < 1 || seconds > 60)
        throw std::invalid_argument(error_msg_layout_ + "set_plot_time. The time must be between 1 and 60 seconds.");
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (impl_->gui_)
        impl_->gui_->set_plot_time(seconds);
}

/**
 * @brief Freeze the plots, to look at them while the simulation goes on, or show the last values again
 */
void Simulator::set_plots_frozen( const bool& flag)
{
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (impl_->gui_)
        impl_->gui_->set_plots_frozen(flag);
}

/**
 * @brief Save the values of the plots, in the times that they show, in a CSV file: a column for the time, and one for each line
 * @param file The file, which must end in .csv and is overwritten if it exists. Its folder must exist.
 *
 * The plots receive the samples with each frame of the window, so those of the last hundredths of a second can be missing.
 * @throws std::invalid_argument If the file does not end in .csv, or its folder does not exist
 * @throws std::runtime_error If there are no plots with values (e.g., without the GUI), or the file cannot be written
 */
void Simulator::save_plots(const std::string& file)
{
    const std::string function_name = error_msg_layout_ + "save_plots";
    check_capture_file(file, {".csv"});
    std::function<void(const std::string&)> save;
    {
        std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
        if (impl_->gui_)
            save = impl_->gui_->plots_to_save();
    }
    if (!save)
        throw std::runtime_error(function_name + ". There are no plots with values to save.");
    save(file);
}

/**
 * @brief Save an image of the window in a PNG file
 * @param file The file, which must end in .png and is overwritten if it exists. Its folder must exist.
 * @param area CAPTURE_AREA::WINDOW (default), as it is shown, or CAPTURE_AREA::VIEW_3D: without the panels of the
 *        GUI, the gizmos and the text of the profiler.
 *
 * It waits for the next frame of the window, so the image has the changes made before the call. The image is read as
 * it is drawn, not from the screen: other windows over it are not seen, and it needs no permission of the system.
 *
 * @throws std::invalid_argument If the file does not end in .png, or its folder does not exist
 * @throws std::runtime_error If there is no window (HEADLESS mode), it is minimized, or the file cannot be written
 */
void Simulator::save_screenshot(const std::string& file, const CAPTURE_AREA& area)
{
    _check_model();
    impl_->_save_screenshot(file, area);
}

/**
 * @brief Choose the renderer of the images: the screenshots, the videos and all the cameras (see also set_camera_renderer()). The window is not changed: see
 *        VIEW_MODE::REALISTIC in set_view_mode().
 * @param renderer See RENDERER. It is CLASSIC by default.
 *
 * Example usage:
 * @code
 * if (Simulator::is_renderer_available(Simulator::RENDERER::FILAMENT))
 *     sim.set_image_renderer(Simulator::RENDERER::FILAMENT);
 * sim.save_screenshot("robot.png");
 * @endcode
 *
 * With FILAMENT, the screenshots and the videos always have only the 3D view, as with CAPTURE_AREA::VIEW_3D, in the view mode
 * NORMAL (or WIREFRAME). They have the reference frames, the trajectories and the harnesses, but not the labels, the centers
 * of mass, the support polygons nor the preview light and floor. The images are rendered in another thread: neither the
 * simulation nor the window wait for them.
 *
 * The look depends on the materials: see SceneBuilder::set_material(). An XML file can also have the materials and
 * lights of MuJoCo for this renderer (the attributes metallic and roughness of `<material>`, and intensity of `<light>`).
 *
 * Call it from the main thread. It can be called before load_model(), and it is kept when another model is loaded. While
 * Filament is used, editing the scene takes some tenths of a second more, since the scene is loaded in it again.
 *
 * @throws std::runtime_error If the renderer is not available (see is_renderer_available()), with the reason
 */
void Simulator::set_image_renderer(const RENDERER& renderer)
{
    impl_->_set_image_renderer(renderer);
}

/**
 * @brief Choose the renderer of the images of one camera, e.g., to render only that one with Filament
 * @param cameraname Name of a camera of the model (see get_camera_names()).
 * @param renderer See RENDERER. It is that of set_image_renderer() by default.
 *
 * set_image_renderer() changes it again, with those of all the other cameras. It is forgotten when another model is loaded. Call it from
 * the main thread, after load_model().
 *
 * @throws std::invalid_argument If there is no such camera
 * @throws std::runtime_error If the renderer is not available (see is_renderer_available()), with the reason
 */
void Simulator::set_camera_renderer(const std::string& cameraname, const RENDERER& renderer)
{
    _check_model();
    if (mj_name2id(impl_->m_, mjOBJ_CAMERA, cameraname.c_str()) < 0)
        throw std::invalid_argument(error_msg_layout_ + "set_camera_renderer. There is no camera \"" + cameraname + "\" in the model.");
    impl_->_set_camera_renderer(cameraname, renderer);
}

/**
 * @brief The renderer of the images of a camera, including a change made in the GUI. Call it from the main thread.
 * @throws std::invalid_argument If there is no such camera
 */
Simulator::RENDERER Simulator::get_camera_renderer(const std::string& cameraname) const
{
    _check_model();
    if (mj_name2id(impl_->m_, mjOBJ_CAMERA, cameraname.c_str()) < 0)
        throw std::invalid_argument(error_msg_layout_ + "get_camera_renderer. There is no camera \"" + cameraname + "\" in the model.");
    return impl_->_get_camera_renderer(cameraname);
}

/**
 * @brief The renderer of the images, including a change made in the GUI.
 */
Simulator::RENDERER Simulator::get_image_renderer() const
{
    return impl_->image_renderer_;
}

/**
 * @brief Whether set_image_renderer() can use a renderer in this computer.
 *
 * CLASSIC is always available. FILAMENT needs a library built with the option MUJOCO_STAGE_BUILD_FILAMENT of CMake (Linux, and macOS
 * with Apple silicon). On Linux it needs Vulkan: a GPU with its drivers, or Mesa's software renderer, which is much slower.
 */
bool Simulator::is_renderer_available(const RENDERER& renderer)
{
    return renderer == RENDERER::CLASSIC || FilamentRenderer::unavailable_reason().empty();
}

/**
 * @brief Record the window in a video, until stop_recording() or the end of the simulator
 * @param file The file, which is overwritten if it exists: .mp4 (H.264), or .gif (at most 960 pixels wide). Its folder
 *        must exist.
 * @param fps Frames per second of the video, at most 60 (the rate of the window).
 * @param area CAPTURE_AREA::WINDOW (default), as it is shown, or CAPTURE_AREA::VIEW_3D: without the panels of the
 *        GUI, the gizmos and the text of the profiler.
 *
 * It needs the program ffmpeg, which compresses the video in another process: the simulation does not wait for it.
 * The video lasts what the recording lasts, in real time, also while the simulation is paused. If the computer cannot
 * keep up, frames are left out, but the speed of the video is right. If the size of the window changes, the video keeps
 * its size and the window is fitted in it.
 *
 * A GIF has 256 colors, chosen from its first frame: record an MP4 if other colors appear later.
 *
 * @throws std::invalid_argument If the file does not end in .mp4 or .gif, its folder does not exist, or fps is not valid
 * @throws std::runtime_error If there is no window (HEADLESS mode), it is already being recorded, or ffmpeg is not
 *         installed
 */
void Simulator::start_recording(const std::string& file, const double& fps, const CAPTURE_AREA& area)
{
    _check_model();
    impl_->_start_recording(file, fps, area);
}

/**
 * @brief Stop the recording of the window and complete the video. It does nothing if the window is not being recorded.
 *
 * It waits until the file is complete, usually less than a second.
 *
 * @throws std::runtime_error If the video could not be written, e.g., the disk is full
 */
void Simulator::stop_recording()
{
    impl_->_stop_recording();
}

/**
 * @brief Whether the window is being recorded, by start_recording() or from the GUI
 */
bool Simulator::is_recording() const
{
    return impl_->_is_recording();
}

/**
 * @brief The version of this library
 * @return The version defined in CMakeLists.txt, as major.minor.patch. It is that of the library the program
 *         runs with, which can be other than the one it was compiled with.
 */
std::string Simulator::get_version()
{
    return MUJOCO_STAGE_VERSION;
}

/**
 * @brief Whether the library has the GUI of the viewer (see set_gui_enabled())
 * @return true. It is kept for the programs that call it: until 2.16.0, the library could be built without the GUI.
 */
bool Simulator::is_gui_available()
{
    return true;
}

/**
 * @brief Show or hide the GUI of the viewer: panels around the 3D view to inspect and move the bodies
 *        and joints, read the sensors, and control the simulation (see docs/gui.md)
 * @param flag true to show the GUI, false to show only the 3D view.
 *
 * The GUI is shown by default: this method is only needed to hide it.
 * Call it from the main thread, before or after load_model(). In HEADLESS mode it has no effect.
 * The simulation controls of the GUI run in the main thread, in should_close_window(). Play and step
 * are disabled in a program that steps the simulation with trigger_next_simulation_step().
 *
 * For the Profiler panel, the first simulator in WINDOW mode gives MuJoCo a clock (mjcb_time), unless the
 * program has set its own.
 */
void Simulator::set_gui_enabled(const bool& flag)
{
    impl_->gui_enabled_ = flag;
    if (flag)
        impl_->_create_gui();
    impl_->signals_.set_enabled(flag && impl_->gui_);
    // The windows of the cameras are hidden and shown with the GUI
    if (flag && impl_->gui_)
        impl_->gui_->request_camera_windows();
    else if (!flag && impl_->cameras_)
        impl_->cameras_->show_in_windows({}, CAMERA_QUALITY::FULL);
}

/**
 * @brief Whether the GUI of the viewer is enabled (see set_gui_enabled())
 */
bool Simulator::is_gui_enabled() const
{
    return impl_->gui_enabled_;
}

/**
 * @brief Make the GUI an editor of models, as in the program mujoco_stage_editor (off by default)
 * @param flag true to enable it. It also shows the GUI.
 *
 * The window can then also open other models (with the File menu, or by dropping their XML file on it, which can also add
 * them to the scene) and make new ones, and everything that can be added in the window can be renamed, deleted or moved
 * to another body, also what the model had. The title of the window shows the file, and the window asks before it loses
 * changes that are not saved.
 * A model without a light or a floor is shown with some that are only drawn (see VIEW_OPTION::PREVIEW_ENVIRONMENT), and the axes of
 * the world, the cameras, the lights and the sensors of the model are drawn too (see VIEW_OPTION::WORLD_AXES, CAMERAS, LIGHTS and SENSORS).
 * While something is moved, a line shows what is below it (see VIEW_OPTION::MOVE_GUIDE).
 *
 * Enable it only in programs that do not depend on what the model has: the user can change it, or open another one, in
 * should_close_window(). A program that controls a robot can save its scene with File > Save, or with save_model(),
 * without it.
 *
 * An editor also shows the Library panel at first, and has the Physics panel (see PANEL).
 */
void Simulator::set_editor_enabled(const bool& flag)
{
    if (flag)
        set_gui_enabled(true);
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    impl_->editor_enabled_ = flag;
    for (Impl::EditorOption* option : {&impl_->preview_view_, &impl_->world_axes_, &impl_->cameras_view_, &impl_->lights_view_,
                                       &impl_->sensors_view_, &impl_->move_guide_view_})
        if (!option->chosen)
            option->shown = flag;
    if (!impl_->frames_chosen_)
        impl_->opt_.frame = flag ? mjFRAME_NONE : mjFRAME_SITE;  // the selected site has them anyway
    if (impl_->gui_)
        impl_->gui_->set_editor(flag);
}

/**
 * @brief Make the buttons of the three bars of the 3D view large, e.g., for a large screen, or small (the default)
 * @param flag true for the large ones. It can be called before load_model().
 *
 * The bars are those of the tools, the view modes and the navigation. If they do not fit in the 3D view, they are smaller anyway.
 * set_panel_visible() hides them.
 */
void Simulator::set_large_tools_enabled(const bool& flag)
{
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    impl_->large_tools_ = flag;
}

/**
 * @brief Whether the buttons of the bars of the 3D view are large (see set_large_tools_enabled())
 */
bool Simulator::is_large_tools_enabled() const
{
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    return impl_->large_tools_;
}

/**
 * @brief Whether the GUI is an editor of models (see set_editor_enabled())
 */
bool Simulator::is_editor_enabled() const
{
    return impl_->editor_enabled_;
}

/**
 * @brief The models and the recordings that were opened or saved, as File > Open recent, from the last one
 * @return Their absolute paths, at most 12. Some may not exist any more.
 */
std::vector<std::string> Simulator::get_recent_files() const
{
    return impl_->file_history_.recent();
}

/**
 * @brief Forget the recent files (see get_recent_files())
 */
void Simulator::clear_recent_files()
{
    impl_->file_history_.clear_recent();
}

/**
 * @brief Add a folder to the favorites of the dialog that opens and saves files, or remove it, as its star
 * @param folder The folder. It does not need to exist.
 * @param flag true to add it.
 */
void Simulator::set_favorite_folder(const std::string& folder, const bool& flag)
{
    if (folder.empty())
        throw std::invalid_argument("Bad call in Simulator::set_favorite_folder. The folder is empty.");
    impl_->file_history_.set_favorite(folder, flag);
}

/**
 * @brief The favorite folders of the dialog that opens and saves files (see set_favorite_folder())
 */
std::vector<std::string> Simulator::get_favorite_folders() const
{
    return impl_->file_history_.favorites();
}

/**
 * @brief Add a folder with models to the Library panel (see PANEL::LIBRARY), as its button "Add folder..."
 * @param folder The folder, e.g., that of MuJoCo Menagerie. If it is already there, its models are read again.
 *
 * The panel shows the models (MJCF, .xml) that are in it and inside its folders, to add them to the scene. The variants of a
 * model (e.g., go2.xml and go2_mjx.xml) are together, and the files named scene* are left out if there are others. The image of a
 * model is the .png file with its name, if there is one next to it. Otherwise, it is rendered.
 *
 * The files are only read. It can be called before load_model().
 * @throws std::invalid_argument If there is no such folder
 */
void Simulator::add_library_folder(const std::string& folder)
{
    std::error_code error;
    if (folder.empty() || !std::filesystem::is_directory(folder, error))
        throw std::invalid_argument("Bad call in Simulator::add_library_folder. There is no folder \"" + folder + "\".");
    impl_->file_history_.set_library_folder(folder, true);
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (impl_->gui_)
        impl_->gui_->read_library_folder(FileHistory::absolute_path(folder));
}

/**
 * @brief Remove a folder of the Library panel (see add_library_folder()). Its files are not changed.
 * @param folder The folder. It has no effect if it is not in the panel.
 */
void Simulator::remove_library_folder(const std::string& folder)
{
    if (folder.empty())
        throw std::invalid_argument("Bad call in Simulator::remove_library_folder. The folder is empty.");
    impl_->file_history_.set_library_folder(folder, false);
}

/**
 * @brief The folders of the Library panel (see add_library_folder())
 * @return Their absolute paths, in the order in which they were added. Some may not exist any more.
 */
std::vector<std::string> Simulator::get_library_folders() const
{
    return impl_->file_history_.library_folders();
}

/**
 * @brief Add a robot to the Library panel (see PANEL::LIBRARY), with an image of it, so that the user can add it to the scene
 * @param name What the panel shows, e.g., "Generic manipulator". If there is already one with this name, it is replaced. The
 *        names of what is added to the scene start with it: generic_manipulator_, generic_manipulator_2_, etc.
 * @param robot The robot, e.g., one of the robots library. As in SceneBuilder::add_robot(), it must have only one body in the
 *        world. It is shown and added at its home keyframe.
 * @param description What it is, in a few words, which the panel also shows (optional).
 *
 * The program mujoco_stage_editor adds the generic robots. It can be called before load_model().
 *
 * Example:
 * @code
 * sim.add_library_robot("Generic manipulator", GenericManipulatorRobot::description());
 * @endcode
 * @throws std::invalid_argument If the name or the model of the robot is empty
 */
void Simulator::add_library_robot(const std::string& name, const RobotDescription& robot, const std::string& description)
{
    if (name.empty())
        throw std::invalid_argument("Bad call in Simulator::add_library_robot. The name is empty.");
    if (robot.model.xml.empty())
        throw std::invalid_argument("Bad call in Simulator::add_library_robot. The model of the robot is empty.");
    impl_->library_robots_.add(name, robot, description);
}

/**
 * @brief Remove a robot from the Library panel (see add_library_robot()). Those in the scene stay there.
 * @param name Its name. It has no effect if it is not in the panel.
 */
void Simulator::remove_library_robot(const std::string& name)
{
    impl_->library_robots_.remove(name);
}

/**
 * @brief The names of the robots of the Library panel (see add_library_robot()), in the order in which they were added
 */
std::vector<std::string> Simulator::get_library_robots() const
{
    std::vector<std::string> names;
    for (const RobotLibrary::Robot& robot : impl_->library_robots_.robots())
        names.push_back(robot.name);
    return names;
}

/**
 * @brief Keep the recent files, the favorite folders and those of the library in a file, to have them again the next time
 * @param file A text file, which only this function uses. It is created, with its folder, when there is something to keep.
 *        Empty: from now on, they are not written.
 *
 * By default they are forgotten when the program ends, since the library writes no files on its own. The program
 * mujoco_stage_editor calls it. What the file has replaces the lists of this object, and the floor of the window if one was chosen
 * in the GUI of an editor (see set_floor_mode()). If it cannot be written, they are only kept while the program runs.
 */
void Simulator::set_file_history(const std::string& file)
{
    impl_->file_history_.set_file(file);
    if (const std::optional<FLOOR_MODE> floor = impl_->file_history_.floor())
        set_floor_mode(*floor);
}

/**
 * @brief Show or hide a panel or a bar of the GUI, or its navigation gizmo, as its View menu
 * @param panel See PANEL.
 * @param flag true to show it.
 *
 * Call it after load_model(), which opens the window. Without the GUI (see is_gui_enabled()) it has no effect, and PANEL::PHYSICS is
 * only shown in an editor (see set_editor_enabled()). An editor remembers whether PANEL::ASSISTANT is shown, also in the next programs
 * with the same file of set_file_history().
 *
 * Without PANEL::MENU_BAR, only the program can show it again, with this function or reset_panels(). The keys still work, e.g., Space.
 * To hide everything at once, see set_gui_enabled().
 * @throws std::runtime_error If no model is loaded
 */
void Simulator::set_panel_visible(const PANEL& panel, const bool& flag)
{
    _check_model();
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (impl_->gui_ && (panel != PANEL::PHYSICS || impl_->editor_enabled_))
        impl_->gui_->panel(panel) = flag;
    if (impl_->gui_ && panel == PANEL::ASSISTANT && impl_->editor_enabled_)
        impl_->file_history_.set_assistant(flag);
}

/**
 * @brief Make Cappy, the assistant of the GUI, say something, e.g., when an event happens in the program
 * @param text The message.
 * @param type INFO, with which it has a notebook, or WARNING and FAILURE, with which it has a warning sign.
 *
 * The message is also in the Messages panel, as those of log_message(), so it is not lost if Cappy is not shown, or in HEADLESS mode.
 * Cappy is not shown unless the program asks for it (see set_panel_visible() and PANEL::ASSISTANT): this function does not do it.
 *
 * It replaces what Cappy was saying. After some seconds, it shrinks to a small cloud, which stays until the user opens it. The next
 * message replaces it too.
 *
 * It can be called from any thread, and in each iteration of a controller: as with log_message(), a message that is repeated is
 * counted, and Cappy does not say it again until it stops for some seconds. For that, do not write numbers that change in the text.
 *
 * Example usage:
 * @code
 * sim.load_model("scene.xml");
 * sim.set_panel_visible(Simulator::PANEL::ASSISTANT, true);
 * ...
 * if (distance < 0.05)
 *     sim.show_assistant_message("The robot is very close to the wall", Simulator::MESSAGE::WARNING);
 * @endcode
 *
 * @throws std::invalid_argument If the text is empty
 */
void Simulator::show_assistant_message(const std::string& text, const MESSAGE& type)
{
    show_assistant_message(text, type, type == MESSAGE::INFO ? CAPPY::NOTES : CAPPY::WARNING);
}

/**
 * @brief Make Cappy, the assistant of the GUI, say something, with the capybara that the program chooses
 * @param text The message.
 * @param type INFO, WARNING or FAILURE: its color in the Messages panel, and the small cloud has a "!" if it is not INFO.
 * @param cappy The capybara, e.g., NEWTON for a message about physics, GAUSS for one about mathematics, or CELEBRATING for good news.
 *
 * Example usage:
 * @code
 * sim.show_assistant_message("The energy is conserved", Simulator::MESSAGE::INFO, Simulator::CAPPY::NEWTON);
 * @endcode
 *
 * @throws std::invalid_argument If the text is empty
 */
void Simulator::show_assistant_message(const std::string& text, const MESSAGE& type, const CAPPY& cappy)
{
    if (text.empty())
        throw std::invalid_argument("Bad call in Simulator::show_assistant_message. The text is empty.");
    impl_->_log_message(text, type, cappy);
}

/**
 * @brief Open a model or a recording in the window of an editor, as File > Open does: it asks first, if there are changes that are
 *        not saved
 * @param file An XML file (MJCF), or a recording of start_state_recording(). If it cannot be opened, the window says why.
 *
 * The file is opened later, in should_close_window(). To open a model without asking, see load_model().
 *
 * @throws std::runtime_error If the window is not an editor (see set_editor_enabled()), or no model was loaded yet
 */
void Simulator::open_file(const std::string& file)
{
    if (impl_->editor_enabled_ && impl_->gui_)
        impl_->_update_document();  // the window must know the last changes, to ask about them
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (impl_->editor_enabled_ && impl_->gui_)
        return impl_->gui_->open_file(FileHistory::absolute_path(file));
    throw std::runtime_error("Bad call in Simulator::open_file. The window of an editor is needed: see set_editor_enabled() and load_model().");
}

/**
 * @brief Ask Cappy, the assistant of the GUI, for another tip, as a click on it. The first ones are about what the user is doing.
 *        If what it says is shrunk to a small cloud, it opens it instead.
 *
 * It has no effect if it is not shown (see set_panel_visible() and PANEL::ASSISTANT). On its own, Cappy gives each tip only once, and
 * explains some errors of MuJoCo. Those shrink to a cloud after some seconds. What
 * the user asks for, or opens, is closed instead.
 *
 * Example usage:
 * @code
 * sim.set_panel_visible(Simulator::PANEL::ASSISTANT, true);  // an editor shows it at first
 * sim.show_assistant_tip();
 * @endcode
 */
void Simulator::show_assistant_tip()
{
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (impl_->gui_)
        impl_->gui_->next_tip();
}

/**
 * @brief Close the tip of the assistant of the GUI, if there is one. Cappy stays there: to hide it, see set_panel_visible().
 */
void Simulator::close_assistant_tip()
{
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (impl_->gui_)
        impl_->gui_->close_tip();
}

/**
 * @brief What the assistant of the GUI is saying now, also while it is shrunk to a cloud. Empty if it says nothing, or if it is not shown.
 */
std::string Simulator::get_assistant_tip() const
{
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (impl_->gui_)
        return impl_->gui_->tip();
    return "";
}

/**
 * @brief Whether a panel of the GUI is shown. Always false without the GUI.
 */
bool Simulator::is_panel_visible(const PANEL& panel) const
{
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (impl_->gui_)
        return impl_->gui_->panel(panel);
    return false;
}

/**
 * @brief Write a message in the Messages panel of the GUI, with the simulation time
 * @param text The message.
 * @param type INFO, WARNING or FAILURE. The status bar counts the warnings and the failures that were not seen yet, and a
 *        click there opens the panel.
 *
 * The panel is below the 3D view. A program that does not need it can close it: set_panel_visible(PANEL::MESSAGES, false).
 * It also has the results of the actions of the window (e.g., why a model was
 * not opened) and the warnings of MuJoCo (e.g., that the simulation is unstable), which MuJoCo also writes in the terminal and
 * in the file MUJOCO_LOG.TXT, as always.
 *
 * It can be called in each iteration of a controller: a message that is the same as another one of the last seconds is
 * counted in it. For that, do not write numbers that change in the text: use plot() for them.
 *
 * It can be called from any thread, before load_model() and in HEADLESS mode. The last 500 messages are kept, also when another
 * model is loaded.
 *
 * Example usage:
 * @code
 * sim.log_message("The target was reached");
 * sim.log_message("Close to a singularity", Simulator::MESSAGE::WARNING);
 * @endcode
 */
void Simulator::log_message(const std::string& text, const MESSAGE& type)
{
    impl_->_log_message(text, type);
}

/**
 * @brief The messages of the Messages panel, from the oldest one (see log_message()), e.g., to know whether MuJoCo gave a
 *        warning. In HEADLESS mode, or without the GUI, it has those of the program and of MuJoCo.
 */
std::vector<Simulator::LogMessage> Simulator::get_messages() const
{
    std::vector<LogMessage> messages;
    for (const MessageLog::Entry& entry : impl_->messages_.entries())
        messages.push_back(entry);
    return messages;
}

/**
 * @brief Forget the messages, as the Clear button of the Messages panel
 */
void Simulator::clear_messages()
{
    impl_->messages_.clear();
}

/**
 * @brief Put the panels and the windows of the cameras in their places, as View > Reset layout. The 3D view is not divided anymore (see
 *        set_view_layout())
 */
void Simulator::reset_panels()
{
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (impl_->gui_)
        impl_->gui_->reset_panels();
}

/**
 * @brief Open the help window of the GUI, as Help in the submenus of its Add menu
 * @param topic What it explains (see HELP): what it is, each item of its submenu, and when they can be used. It also says whether they can be
 *        used now, with what is selected. HELP::NONE closes the window.
 *
 * Example usage:
 * @code
 * sim.show_help(Simulator::HELP::GEOMETRY);
 * @endcode
 *
 * Call it from the main thread, after load_model(), and with the GUI enabled. It has no effect in HEADLESS mode, or without the GUI.
 */
void Simulator::show_help(const HELP& topic)
{
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (impl_->gui_)
        impl_->gui_->show_help(topic);
}

/**
 * @brief What the help window of the GUI explains (see show_help()), or HELP::NONE if it is closed, including what the user did in the GUI
 */
Simulator::HELP Simulator::get_help() const
{
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    return impl_->gui_ ? impl_->gui_->help() : HELP::NONE;
}

/**
 * @brief Select a body, a site, a camera, a light or a joint in the GUI, as a click on it: the Properties panel shows it
 * @param name Its name. If it is empty, nothing is selected.
 * @param type Its type, only needed if something else has the same name.
 * @throws std::invalid_argument If there is nothing with that name
 * @throws std::runtime_error If no model is loaded
 */
void Simulator::select(const std::string& name, const SceneBuilder::ELEMENT& type)
{
    _check_model();
    using ELEMENT = SceneBuilder::ELEMENT;
    mjtObj found = mjOBJ_UNKNOWN;
    for (const ELEMENT& t : {ELEMENT::BODY, ELEMENT::SITE, ELEMENT::CAMERA, ELEMENT::LIGHT, ELEMENT::JOINT})
        if ((type == ELEMENT::ANY || type == t) && found == mjOBJ_UNKNOWN && !name.empty()
            && mj_name2id(impl_->m_, SceneBuilder::Impl::to_mujoco(t), name.c_str()) >= 0)
            found = SceneBuilder::Impl::to_mujoco(t);
    if (found == mjOBJ_UNKNOWN && !name.empty())
        throw std::invalid_argument(error_msg_layout_ + "select. There is no \"" + name + "\" in the scene.");
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (!impl_->gui_)
        return;
    if (name.empty())
        impl_->gui_->deselect();
    else
        impl_->gui_->select_object(impl_->m_, found, mj_name2id(impl_->m_, found, name.c_str()));
}

/**
 * @brief The body that is selected in the GUI, e.g., with a click in the 3D view, or an empty name
 */
std::string Simulator::get_selected_body() const
{
    _check_model();
    const char* name = nullptr;
    std::lock_guard<std::mutex> lock(impl_->viewer_mutex_);
    if (impl_->gui_ && impl_->gui_->selected_body() > 0)
        name = mj_id2name(impl_->m_, mjOBJ_BODY, impl_->gui_->selected_body());
    return name ? name : "";
}

/**
 * @brief Edit the loaded scene, also while the simulation runs: add or remove objects, sites,
 *        lights and robots
 * @param edit A function that edits the scene with the methods of SceneBuilder, e.g.,
 * @code
 * sim.edit_scene([&](SceneBuilder& scene) {
 *     scene.add_sphere("ball2", x, 0.03, SceneBuilder::BODY::FREE);
 *     scene.remove("ball1");
 * });
 * @endcode
 *
 * Robots with files (meshes, textures) can be added too, also to a model loaded from a file.
 *
 * The state of the simulation is kept (time, positions, velocities, commands): the scene changes
 * without a reset, and new objects and robots start at their home configuration. The "home"
 * keyframe of the scene is updated to include them. Other keyframes of the model are not.
 * Site poses set with set_site_pose() and the camera are kept too.
 *
 * The edits are checked before they are applied: if they make the scene invalid (e.g., a name
 * that is already used), or edit throws, the scene is left as it was and the exception is
 * rethrown. A real-time simulation keeps running: it waits while the model is recompiled and then
 * catches up (or continues from the same time, if a plugin has Plugin::before_step()). Call it from the main
 * thread (the one that loaded the model). Other threads can read and command the robots meanwhile: their calls
 * wait for the new model.
 *
 * @note Recommendation: build the scene before starting the control loop, and do not edit it while
 *       the loop runs. Each edit recompiles the whole scene, which stalls the simulation: about 10 ms
 *       with primitive shapes, but hundreds of milliseconds with robots that have large meshes (e.g.,
 *       about 260 ms to add a Unitree Z1 of mujoco_stage_robots). To move objects during the
 *       loop, use KINEMATIC bodies and set_body_pose().
 *
 * @note Handles and names cached by the simulator are refreshed, since the ids of the elements can
 *       change. Names given by the user stay valid.
 * @throws std::runtime_error If no model is loaded, or the edits make the scene invalid
 */
void Simulator::edit_scene(const std::function<void(SceneBuilder&)>& edit)
{
    _check_model();
    impl_->plugins_.check_model_can_change("edit_scene");
    impl_->_edit_scene(edit);
    impl_->_forget_history();  // undoing what was changed in the window before would undo this too
}

/**
 * @brief Cut an object in two with a plane, as a knife or a saw, also while the simulation runs
 * @param objectname Name of the object: one that has no joints, of any type of body, made of boxes, spheres, capsules, cylinders,
 *        ellipsoids and meshes.
 * @param plane The plane, in the world: n + E_*d, where n is its unit normal, and d the dot product of n and any point of the plane.
 *        It is a dual quaternion, e.g., for the plane that a blade has as the x and y axes of its pose x:
 * @code
 * const DQ n = rotation(x)*k_*conj(rotation(x));
 * const std::string slice = sim.cut_object("bread", n + E_*dot(translation(x), n));
 * @endcode
 * @return The name of the new object, or an empty string if the plane does not cross the object (or only a crumb of it, too small to be
 *         simulated), which then stays as it is.
 *
 * The part where the normal points becomes a new object, FREE also if the object is FIXED, with the next free number after the name
 * (bread_2, bread_3, ...), and the rest keeps the name and the type of body. Both can be cut again. They share the mass by their volumes,
 * have the velocity that they had in the object, and what the pens drew on them. The cut takes no material nor makes any force:
 * to see what a robot feels when it cuts, use set_external_wrench().
 *
 * The pieces are meshes, which save_model() writes in the XML file. As with any mesh, what they collide with is their convex
 * hull. reset_simulation() makes the object whole again, and removes its pieces.
 *
 * A recording of start_state_recording() goes on after the cut. When it is replayed, the main thread changes the scene at the instant of the
 * cut, in should_close_window() or trigger_next_simulation_step().
 *
 * As edit_scene(), it compiles the scene again, which takes some milliseconds (more with large meshes), and it is for the main thread.
 *
 * @throws std::invalid_argument If there is no such object, it cannot be cut (e.g., a robot, a plane or a terrain), or plane is not one
 * @throws std::runtime_error If no model is loaded, or a recording is replayed
 */
std::string Simulator::cut_object(const std::string& objectname, const DQ_robotics::DQ& plane)
{
    _check_model();
    impl_->plugins_.check_model_can_change("cut_object");
    return impl_->_cut_object(objectname, plane, std::nullopt);
}

/**
 * @brief Cut an object in two with a plane, and give the section another color, e.g., that of the inside of a fruit
 * @param objectname Name of the object.
 * @param plane The plane, in the world.
 * @param inside_rgba Color of the section. Otherwise, it is the color of the object.
 * @return The name of the new object, or an empty string.
 *
 * @throws std::invalid_argument If the object cannot be cut, or a value of the color is not between 0 and 1
 * @throws std::runtime_error If no model is loaded, or a recording is replayed
 */
std::string Simulator::cut_object(const std::string& objectname, const DQ_robotics::DQ& plane, const Eigen::Vector4d& inside_rgba)
{
    _check_model();
    impl_->plugins_.check_model_can_change("cut_object");
    if (!(inside_rgba.minCoeff() >= 0 && inside_rgba.maxCoeff() <= 1))
        throw std::invalid_argument(error_msg_layout_ + "cut_object. The values of the color must be between 0 and 1!");
    return impl_->_cut_object(objectname, plane, inside_rgba);
}

/**
 * @brief Undo the last change of the scene that the user made in the GUI, as Edit > Undo
 * @return true if a change was undone, and false if there was none. The changes made by the program (e.g., with edit_scene())
 *         cannot be undone, nor those that the user made before them.
 *
 * Call it from the main thread, also while the simulation runs.
 * @throws std::runtime_error If the change cannot be undone
 */
bool Simulator::undo()
{
    _check_model();
    impl_->plugins_.check_model_can_change("undo");
    return impl_->_step_history(true);
}

/**
 * @brief Make again the last change that was undone, as Edit > Redo (see undo())
 * @return true if there was one.
 * @throws std::runtime_error If the change cannot be made again
 */
bool Simulator::redo()
{
    _check_model();
    impl_->plugins_.check_model_can_change("redo");
    return impl_->_step_history(false);
}

/**
 * @brief Save the scene in an XML file (MJCF), with the changes made with edit_scene() and in the GUI
 * @param file The file, which is overwritten if it exists. It must end in .xml (added if it has no extension), and
 *        its folder must exist.
 *
 * The saved file can be loaded with load_model(). The meshes and textures of the scene that are not already in the
 * folder of the file (or in one inside it) are copied next to it, in assets/ or robot_assets/. A file of the folder with
 * the same name and another content is not overwritten: the copy gets another name.
 *
 * The scene is saved as it starts, not as it is now: the positions of the joints and of the free objects, and the poses
 * and welds set by the program (e.g., with set_site_pose()), are not saved. In the GUI, free objects that are placed with
 * the gizmo before the simulation starts (at the time 0) do keep their pose.
 *
 * It also has what the window shows and MuJoCo does not have, which load_model() reads: the layers, the callouts, the texts on the screen, the
 * measurements and the view (its mode, its options and its camera), as custom texts that any other program ignores. What the program does after
 * load_model() goes first: it can change the view, and a callout, a text or a measurement with the same name replaces that of the file.
 *
 * MuJoCo writes the file: the comments, the includes and the format of the original one are lost, so save it with another
 * name if they matter.
 *
 * Call it from the main thread. The simulation goes on while it is saved.
 *
 * @throws std::invalid_argument If the file does not end in .xml, or its folder does not exist
 * @throws std::runtime_error If a file cannot be read or written
 */
void Simulator::save_model(const std::string& file)
{
    _check_model();
    impl_->_save_model(file);
}

/**
 * @brief Save a robot of the scene, or an object, in an XML file (MJCF) of its own, to add it to other scenes
 * @param body The name of its root body, which must be in the world.
 * @param file The file, as in save_model().
 *
 * It has the body with everything on it, and what is only of them: their joints, actuators, sensors, tendons, connections, meshes, etc.,
 * and their positions in the "home" keyframe. The rest of the scene is left out: the floor, the lights, the other objects, and what
 * joins the robot to them, e.g., a weld.
 *
 * SceneBuilder::add_robot_from_file() adds it to a scene, and the library of the editor shows it if its folder is one of
 * add_library_folder(). The robot is at the vertical axis of the world, with the height and the orientation that it has in the scene. The
 * names are the same, also the prefix of a robot that was added with one.
 *
 * @code
 * sim.save_robot("base", "robots/my_arm.xml");
 * ...
 * const RobotDescription arm = scene.add_robot_from_file("robots/my_arm.xml", "left_", 1 + 0.5*E_*(0.5*j_));
 * @endcode
 *
 * Call it from the main thread. The simulation goes on while it is saved.
 *
 * @throws std::invalid_argument If there is no such body in the world, the file does not end in .xml, or its folder does not exist
 * @throws std::runtime_error If a file cannot be read or written
 */
void Simulator::save_robot(const std::string& body, const std::string& file)
{
    _check_model();
    impl_->_save_robot(body, file);
}

/**
 * @brief Add a plugin, an object of a class derived from Plugin (in Plugin.h), and start it
 * @param name To tell it from the others, e.g., in remove_plugin().
 * @param plugin The simulator keeps it until it is removed. Do not add it to another simulator meanwhile.
 *
 * The plugin is told when the model changes (load_model(), edit_scene(), the changes made in the window, undo(), redo() and
 * load_state_recording()), and it is updated in each should_close_window(). It can also command the robots before each step,
 * with Plugin::before_step(). Call it from the main thread, after load_model(). The plugins stay when another model is loaded, and they are stopped before the simulator is destroyed, the
 * last one first.
 *
 * @code
 * sim.load_model("my_robot.xml");
 * sim.add_plugin("driver", std::make_shared<MyDriver>());
 * sim.start_simulation();
 * while (!sim.should_close_window())
 *     std::this_thread::sleep_for(std::chrono::milliseconds(5));
 * @endcode
 *
 * @throws std::invalid_argument If the name is empty or already used, or there is no plugin
 * @throws std::runtime_error If no model is loaded, or the plugin is told of a change of the model. What Plugin::start()
 *         throws is rethrown, and the plugin is not added.
 */
void Simulator::add_plugin(const std::string& name, const std::shared_ptr<Plugin>& plugin)
{
    const std::string function_name = "Bad call in Simulator::add_plugin";
    _check_model();
    impl_->plugins_.check_model_can_change("add_plugin");
    const MessageScope scope(impl_->messages_);
    impl_->plugins_.remove_failed(*this);
    if (name.empty())
        throw std::invalid_argument(function_name + ". The name cannot be empty.");
    if (!plugin)
        throw std::invalid_argument(function_name + ". There is no plugin.");
    if (impl_->plugins_.has(name))
        throw std::invalid_argument(function_name + ". The plugin \"" + name + "\" already exists.");
    impl_->plugins_.add(name, plugin, *this);
    impl_->plugin_files_.erase(name);
}

/**
 * @brief Load a plugin from its library, and add it as add_plugin() does. The menu Plugins of the editor does it too
 * @param name To tell it from the others, e.g., in remove_plugin().
 * @param file The library of the plugin (.so on Linux; .so or .dylib on macOS; .dll on Windows), with MUJOCO_STAGE_PLUGIN()
 *        in its code.
 *
 * This program does not need to know the class of the plugin, nor to link the libraries that it uses.
 *
 * @code
 * sim.load_model("my_robot.xml");
 * sim.load_plugin("driver", "plugins/libmy_driver.so");
 * @endcode
 *
 * The library must be built with this same version of mujoco_stage: only the last number can be different, e.g., 2.32.1 and 2.32.4. It stays loaded after remove_plugin(): to use a plugin
 * that was built again, start the program again. It is not available if mujoco_stage is a static library.
 *
 * @warning The plugin runs its code in this program, with all its permissions: load only those that you trust.
 * @throws std::invalid_argument If the name is empty or already used
 * @throws std::runtime_error If no model is loaded, or the file cannot be loaded, is not a plugin or was built with another
 *         version. What Plugin::start() throws is rethrown, and the plugin is not added.
 */
void Simulator::load_plugin(const std::string& name, const std::string& file)
{
    const std::string function_name = "Bad call in Simulator::load_plugin";
    _check_model();
    impl_->plugins_.check_model_can_change("load_plugin");
    // Before the code of the plugin runs
    if (name.empty())
        throw std::invalid_argument(function_name + ". The name cannot be empty.");
    const std::vector<std::string> names = get_plugin_names();
    if (std::find(names.begin(), names.end(), name) != names.end())
        throw std::invalid_argument(function_name + ". The plugin \"" + name + "\" already exists.");
    std::shared_ptr<Plugin> plugin;
    try
    {
        plugin = load_plugin_file(file);
    }
    catch (const std::exception& e)
    {
        throw std::runtime_error(function_name + ". " + e.what());
    }
    add_plugin(name, plugin);
    impl_->plugin_files_[name] = FileHistory::absolute_path(file);
    impl_->file_history_.add_recent_plugin(file);
}

/**
 * @brief Load plugins of MuJoCo from a library, or from all those of a folder, for the models that need them
 * @param path The library (.so on Linux; .so or .dylib on macOS; .dll on Windows), or the folder.
 * @return The names of the plugins, as in the attribute plugin of the XML files.
 *
 * They are not those of add_plugin(): MuJoCo defines them (see its documentation of engine plugins), and they are part of its
 * physics, e.g., an actuator or a sensor. Those that come with MuJoCo (mujoco.pid, mujoco.sensor.touch_grid and mujoco.sdf.*)
 * do not need this function: the models can always use them.
 *
 * Call it from the main thread, before loading the model. All the simulators of the program can use them, and they stay until it ends.
 * A library is not loaded if it has a plugin with a name that is already used.
 *
 * @code
 * sim.load_mujoco_plugins("plugins/libmy_actuator.so");
 * sim.load_model("robot_with_my_actuator.xml");
 * @endcode
 * @warning It runs the code of the library, with all the permissions of this program: load only those that you trust.
 * @throws std::runtime_error If there are no plugins of MuJoCo there, or the library cannot be loaded. If it is one of a folder, there
 *         is a warning instead.
 */
std::vector<std::string> Simulator::load_mujoco_plugins(const std::string& path)
{
    impl_->plugins_.check_not_in_before_step("load_mujoco_plugins");
    const MessageScope scope(impl_->messages_);
    std::vector<std::string> names;
    try
    {
        names = load_mujoco_plugin_files(path);
    }
    catch (const std::runtime_error& e)
    {
        throw std::runtime_error(std::string("Bad call in Simulator::load_mujoco_plugins. ") + e.what());
    }
    std::error_code error;
    if (std::filesystem::is_directory(path, error))
        return names;
    impl_->file_history_.add_recent_plugin(path);
    impl_->mujoco_plugin_files_[FileHistory::absolute_path(path)] = names;
    return names;
}

/**
 * @brief The plugins loaded last with load_plugin(), or in the menu Plugins of the editor, from the last one
 * @return The absolute paths of their files, at most 12. Some may not exist any more. See set_file_history().
 */
std::vector<std::string> Simulator::get_recent_plugins() const
{
    return impl_->file_history_.recent_plugins();
}

/**
 * @brief Forget the recent plugins (see get_recent_plugins()). Those that are loaded stay
 */
void Simulator::clear_recent_plugins()
{
    impl_->file_history_.clear_recent_plugins();
}

/**
 * @brief Stop a plugin and remove it. Call it from the main thread
 * @param name The one given to add_plugin().
 * @throws std::runtime_error If it does not exist, or a plugin calls it when it is told of a change of the model
 */
void Simulator::remove_plugin(const std::string& name)
{
    impl_->plugins_.check_model_can_change("remove_plugin");
    const MessageScope scope(impl_->messages_);
    impl_->plugins_.remove_failed(*this);
    if (!impl_->plugins_.has(name))
        throw std::runtime_error("Bad call in Simulator::remove_plugin. The plugin \"" + name + "\" does not exist.");
    impl_->plugins_.remove(name, *this);
}

/**
 * @brief The names of the plugins, in the order in which they were added. Those that failed are not there. Call it from the
 *        main thread
 */
std::vector<std::string> Simulator::get_plugin_names() const
{
    return impl_->plugins_.names();
}

/**
 * @brief Change a setting of a plugin, as the Plugins panel does
 * @param plugin The name of the plugin.
 * @param setting The name of the setting, which the plugin gave to Plugin::add_setting().
 * @param value It must be of the type of the setting. An integer is also a number.
 *
 * The plugin is told of it (see Plugin::setting_changed()). save_model() writes the settings in the file of the scene, and
 * load_model() gives them to the plugins with the same names, also if they are added later. Call it from the main thread.
 *
 * @code
 * sim.add_plugin("controller", std::make_shared<MyController>());
 * sim.set_plugin_setting("controller", "gain", 80.0);
 * @endcode
 * @throws std::invalid_argument If there is no such plugin or setting, or it cannot have that value
 * @throws std::runtime_error If the plugin does not accept it. The setting keeps the previous one
 */
void Simulator::set_plugin_setting(const std::string& plugin, const std::string& setting, const PluginValue& value)
{
    const std::string function_name = "Bad call in Simulator::set_plugin_setting. ";
    impl_->plugins_.check_not_in_before_step("set_plugin_setting");
    const MessageScope scope(impl_->messages_);
    try
    {
        impl_->plugins_.set_setting(plugin, setting, value, *this);
    }
    catch (const std::invalid_argument& e)
    {
        throw std::invalid_argument(function_name + e.what() + ".");
    }
    catch (const std::runtime_error& e)
    {
        throw std::runtime_error(function_name + "The plugin \"" + plugin + "\" did not accept \"" + setting + "\": " + e.what());
    }
}

/**
 * @brief The value of a setting of a plugin (see set_plugin_setting())
 * @throws std::invalid_argument If there is no such plugin or setting
 */
PluginValue Simulator::get_plugin_setting(const std::string& plugin, const std::string& setting) const
{
    for (const PluginSetting& other : get_plugin_settings(plugin))
        if (other.name == setting)
            return other.value;
    throw std::invalid_argument("Bad call in Simulator::get_plugin_setting. The plugin \"" + plugin + "\" has no setting \"" + setting + "\".");
}

/**
 * @brief The settings of a plugin, in the order in which it added them, with their values. Call it from the main thread
 * @throws std::invalid_argument If there is no such plugin
 */
std::vector<PluginSetting> Simulator::get_plugin_settings(const std::string& plugin) const
{
    impl_->plugins_.check_not_in_before_step("get_plugin_settings");
    if (!impl_->plugins_.has(plugin))
        throw std::invalid_argument("Bad call in Simulator::get_plugin_settings. The plugin \"" + plugin + "\" does not exist.");
    return impl_->plugins_.settings(plugin);
}

/**
 * @brief Press a button of a plugin, as the Plugins panel does (see Plugin::add_button()). Call it from the main thread
 * @param plugin The name of the plugin.
 * @param button The name of the button.
 * @throws std::invalid_argument If there is no such plugin or button
 * @throws std::runtime_error If the plugin fails. It stays
 */
void Simulator::press_plugin_button(const std::string& plugin, const std::string& button)
{
    impl_->plugins_.check_model_can_change("press_plugin_button");
    const std::string function_name = "Bad call in Simulator::press_plugin_button. ";
    const MessageScope scope(impl_->messages_);
    impl_->plugins_.remove_failed(*this);
    try
    {
        impl_->plugins_.press_button(plugin, button, *this);
    }
    catch (const std::invalid_argument& e)
    {
        throw std::invalid_argument(function_name + e.what() + ".");
    }
    catch (const std::runtime_error& e)
    {
        throw std::runtime_error(function_name + "The button \"" + button + "\" of the plugin \"" + plugin + "\" failed: " + e.what());
    }
}

/**
 * @brief What a plugin shows in the Plugins panel besides its settings: its buttons, values and drawings, in the order in which it added
 *        them. Call it from the main thread
 * @throws std::invalid_argument If there is no such plugin
 */
std::vector<PluginItem> Simulator::get_plugin_items(const std::string& plugin) const
{
    impl_->plugins_.check_not_in_before_step("get_plugin_items");
    if (!impl_->plugins_.has(plugin))
        throw std::invalid_argument("Bad call in Simulator::get_plugin_items. The plugin \"" + plugin + "\" does not exist.");
    return impl_->plugins_.items(plugin);
}

} // namespace mujoco_stage
