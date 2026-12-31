/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#pragma once
#include <mujoco_stage/PluginItem.h>
#include <mujoco_stage/PluginSetting.h>
#include <mujoco_stage/Simulator.h>
#include <cstddef>
#include <map>
#include <mutex>
#include <string>
#include <vector>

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

    /**
     * @brief A setting changed (see add_setting()): in the window, with Simulator::set_plugin_setting(), or because the file of
     *        another model has it. get_setting() already gives the new value.
     *
     * It is never called at the same time as before_step(), nor before start(). The model cannot be changed here. If it throws, the
     * setting goes back to its previous value.
     */
    virtual void setting_changed(Simulator&, const std::string& /*name*/) {}

    /**
     * @brief A button was pressed (see add_button()): in the window, or with Simulator::press_plugin_button(). The scene can be edited
     *        here, as in update(). If it throws, the window shows the message, and the plugin stays.
     */
    virtual void button_pressed(Simulator&, const std::string& /*name*/) {}

protected:
    /**
     * @brief Add a setting, which the user can change in the Plugins panel and with Simulator::set_plugin_setting(). It is
     *        saved with the scene.
     * @param name To tell it from the others of this plugin. The user sees it.
     * @param value The value at first. Its type (true or false, an integer, a number or a text) is that of the setting.
     * @param description What it does, for the user.
     *
     * Call it in the constructor of the plugin or in start(). If the scene has a value for it, it is used from then on. Call it
     * from the main thread.
     *
     * @code
     * MyController()
     * {
     *     add_setting("enabled", true);
     *     add_number_setting("gain", 50.0, 0, 500, "Of the position error (Nm/rad)");
     *     add_choice_setting("mode", "position", {"position", "torque"});
     *     add_file_setting("trajectory", "", {".csv"});
     * }
     * @endcode
     * @throws std::invalid_argument If the name is empty or already used, or the value is not valid
     */
    void add_setting(const std::string& name, const PluginValue& value, const std::string& description = "");

    /// As add_setting(), for an integer or a number from min to max
    void add_number_setting(const std::string& name, const PluginValue& value, const double& min, const double& max,
                            const std::string& description = "");

    /// As add_setting(), for a text that must be one of the choices
    void add_choice_setting(const std::string& name, const std::string& value, const std::vector<std::string>& choices,
                            const std::string& description = "");

    /**
     * @brief As add_setting(), for the path of a file. The Plugins panel has a button to choose it
     * @param name To tell it from the others of this plugin. The user sees it.
     * @param value The path at first, or an empty text
     * @param extensions Of the files that the user can choose, e.g., {".csv", ".txt"}. Empty: all of them
     * @param description What it is for, for the user
     *
     * The user can also write the path, and a program or a scene can give any other: open it as one that may be wrong.
     */
    void add_file_setting(const std::string& name, const std::string& value, const std::vector<std::string>& extensions = {},
                          const std::string& description = "");

    /**
     * @brief Add a button to the Plugins panel, e.g., to connect to a robot. button_pressed() is called when it is pressed
     * @param name Its text. It also tells it from the other buttons, values and drawings of this plugin.
     * @param description What it does, for the user.
     *
     * Call it in the constructor of the plugin or in start(), from the main thread.
     * @throws std::invalid_argument If the name is empty or already used
     */
    void add_button(const std::string& name, const std::string& description = "");

    /**
     * @brief Show a value in the Plugins panel, which the user cannot change, e.g., the battery of a robot. Call it again with the same
     *        name to show another one
     * @param name What it is. The user sees it.
     * @param value True or false, a number or a text.
     * @param description For the user. It is enough to give it once.
     *
     * It can be called from any thread, also in before_step(). It is not saved with the scene.
     *
     * @code
     * show_value("battery", 87, "Of the robot (%)");
     * @endcode
     * @throws std::invalid_argument If the name is empty, or it is that of a button or a drawing
     */
    void show_value(const std::string& name, const PluginValue& value, const std::string& description = "");

    /// As show_value(), for a drawing, e.g., a gamepad with its buttons. The window draws it, with its own colors
    void show_drawing(const std::string& name, const PluginDrawing& drawing, const std::string& description = "");

    /// The value of a setting now. It can be called from any thread. @throws std::runtime_error if it does not exist
    PluginValue get_setting(const std::string& name) const;

private:
    friend class PluginList;
    mutable std::mutex settings_mutex_;  // no other lock is taken while holding it
    std::vector<PluginSetting> settings_;
    std::vector<PluginItem> items_;      // with settings_mutex_ too
    std::map<std::string, std::string> saved_settings_;  // those of the scene that the plugin does not have, at least yet
    std::size_t own_settings_ = 0, own_items_ = 0;  // those that it had before start()

    void _add_setting(PluginSetting setting);
    void _show_item(PluginItem item, const char* function_name);
    std::string _use_saved(PluginSetting& setting);
};

}

/// @cond INTERNAL
#ifdef _WIN32
#define MUJOCO_STAGE_PLUGIN_EXPORT extern "C" __declspec(dllexport)
#else
#define MUJOCO_STAGE_PLUGIN_EXPORT extern "C" __attribute__((visibility("default")))
#endif
// What a plugin and the library that loads it compare, without the last number of the version. MUJOCO_STAGE_VERSION comes with the target of CMake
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
 * The library is a MODULE of CMake that links mujoco_stage::mujoco_stage. Build it again for each version of mujoco_stage, unless only the
 * last number changes.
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
