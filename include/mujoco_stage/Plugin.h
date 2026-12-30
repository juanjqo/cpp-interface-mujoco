/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#pragma once
#include <mujoco_stage/Simulator.h>

namespace mujoco_stage
{

/**
 * @brief The base class of the plugins, which add something to a Simulator, e.g., a connection to a robot driver or to
 *        a network. All the methods are optional. They are called from the main thread, except before_step() (see
 *        Simulator::add_plugin()).
 *
 * A plugin can have its own threads, which call the methods of Simulator that can be called from any thread. When the
 * model changes (an edit of the scene, an undo or a redo, another model or a recording), its joints and other
 * elements can disappear, so the threads are paused from before_model_change() to model_changed().
 *
 * Example:
 * @code
 * class Watcher : public Plugin
 * {
 * public:
 *     void start(Simulator& sim) override { joints_ = sim.get_joint_names(true); }
 *     void model_changed(Simulator& sim) override { joints_ = sim.get_joint_names(true); }
 *     void update(Simulator& sim) override { sim.plot("speed", sim.get_joint_velocities(joints_).norm()); }
 * private:
 *     std::vector<std::string> joints_;
 * };
 *
 * sim.load_model("my_robot.xml");
 * sim.add_plugin("watcher", std::make_shared<Watcher>());
 * @endcode
 *
 * If one of the methods throws an exception, except start(), a warning tells it, the plugin is stopped and removed, and
 * the program continues.
 */
class Plugin
{
public:
    Plugin() = default;
    virtual ~Plugin() = default;
    Plugin(const Plugin&) = delete;
    Plugin& operator=(const Plugin&) = delete;

    /// It was added. There is a model. If it throws, the plugin is not added, and stop() is not called.
    virtual void start(Simulator&) {}

    /// It was removed, or the simulator ends. There is still a model. The threads of the plugin must end here.
    virtual void stop(Simulator&) {}

    /// The model is going to change: pause here the threads of the plugin. The model cannot be changed here.
    virtual void before_model_change(Simulator&) {}

    /// The model changed, or it could not: it is always called after before_model_change(). Look again for the
    /// elements that the plugin uses, and let its threads continue. The model cannot be changed here.
    virtual void model_changed(Simulator&) {}

    /// In each call to Simulator::should_close_window(), also in HEADLESS mode. The scene can be edited here.
    virtual void update(Simulator&) {}

    /// Whether before_step() is called. It is asked once, after start().
    virtual bool has_before_step() const { return false; }

    /**
     * @brief Before each step of the simulation, e.g., to compute the torques of a controller with the current state: the
     *        commands given here are used in that step. It needs has_before_step(). It is not called in a replay.
     *
     * It is called from the thread that steps the simulation: that of start_simulation(), or the one that calls
     * trigger_next_simulation_step(). Call here only the methods of Simulator that can be called from any thread. The
     * simulation waits for it, so it must be faster than the timestep to keep real time.
     *
     * It is never called between before_model_change() and model_changed(): the simulated time stops meanwhile.
     */
    virtual void before_step(Simulator&) {}
};

}

/// @cond INTERNAL
#ifdef _WIN32
#define MUJOCO_STAGE_PLUGIN_EXPORT extern "C" __declspec(dllexport)
#else
#define MUJOCO_STAGE_PLUGIN_EXPORT extern "C" __attribute__((visibility("default")))
#endif
// What must be the same in a plugin and in the library that loads it. MUJOCO_STAGE_VERSION comes with the target of CMake
#if defined(_MSC_VER) && defined(_DEBUG)
#define MUJOCO_STAGE_PLUGIN_BUILD MUJOCO_STAGE_VERSION " (Debug)"
#else
#define MUJOCO_STAGE_PLUGIN_BUILD MUJOCO_STAGE_VERSION
#endif
/// @endcond

/**
 * @brief Write it once in the code of a plugin that is a library, outside of any namespace, so that Simulator::load_plugin()
 *        and the menu Plugins of the editor can load it
 * @param Class The plugin, with a constructor without arguments.
 *
 * The library is a MODULE of CMake that links mujoco_stage::mujoco_stage. Build it again for each version of mujoco_stage.
 *
 * @code
 * MUJOCO_STAGE_PLUGIN(my_project::MyDriver)
 * @endcode
 */
#define MUJOCO_STAGE_PLUGIN(Class)                                                                              \
    MUJOCO_STAGE_PLUGIN_EXPORT const char* mujoco_stage_plugin_build();                                          \
    MUJOCO_STAGE_PLUGIN_EXPORT mujoco_stage::Plugin* mujoco_stage_create_plugin();                               \
    MUJOCO_STAGE_PLUGIN_EXPORT const char* mujoco_stage_plugin_build() { return MUJOCO_STAGE_PLUGIN_BUILD; }     \
    MUJOCO_STAGE_PLUGIN_EXPORT mujoco_stage::Plugin* mujoco_stage_create_plugin() { return new Class(); }
