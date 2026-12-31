/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#pragma once
#include <atomic>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>
#include "PluginSettings.h"
#include "mujoco_stage/Plugin.h"

namespace mujoco_stage
{

/**
 * @brief The plugins of a simulator, in the order in which they were added. Main thread only, except what is for the
 *        steps.
 *
 * It calls their methods. A plugin that throws an exception is stopped and removed, with a warning, except when it starts.
 *
 * The lock of the steps (step_mutex_) is held during each before_step() and the step that follows, and by the main thread
 * while the model changes or a plugin is added or removed. It is taken before any lock of the simulator. The physics thread
 * only tries it, since the main thread waits for that thread while it holds it.
 */
class PluginList
{
public:
    void add(const std::string& name, const std::shared_ptr<Plugin>& plugin, Simulator& simulator);
    void remove(const std::string& name, Simulator& simulator);
    void remove_all(Simulator& simulator);  // the last one first
    bool has(const std::string& name) const;
    std::vector<std::string> names() const;

    void update(Simulator& simulator);

    //---- The settings
    std::vector<PluginSetting> settings(const std::string& name) const;
    /**
     * @brief Changes a setting, and tells the plugin
     * @return its previous value
     * @throws std::invalid_argument if the plugin does not have it, or it cannot have the value
     * @throws std::runtime_error if the plugin does not take it. It keeps the previous one
     */
    PluginValue set_setting(const std::string& name, const std::string& setting, const PluginValue& value, Simulator& simulator);
    /// As set_setting(), to undo and redo: if the plugin was removed, it is for when it is added again
    void restore_setting(const std::string& name, const std::string& setting, const PluginValue& value, Simulator& simulator);
    /// The buttons, the values and the drawings of a plugin
    std::vector<PluginItem> items(const std::string& name) const;
    /// @throws std::invalid_argument if there is no such plugin or button. Otherwise, what the plugin throws, as std::runtime_error
    void press_button(const std::string& name, const std::string& button, Simulator& simulator);
    /// Those of the plugins, and those of the scene for others that were not added
    PluginSettings all_settings() const;

    // Removes those whose before_step() failed, which stop in the main thread
    void remove_failed(Simulator& simulator);

    //---- For the thread that steps the simulation
    bool has_before_step() const { return has_before_step_; }
    /// @param wait False to return an empty lock if the main thread has it, or waits for it
    std::unique_lock<std::mutex> lock_step(const bool& wait);
    void before_step(Simulator& simulator);  // the caller must hold the lock

    //---- For any thread: what a plugin is doing in this one
    bool is_in_a_call() const;  // update(), before_step(), before_model_change() or model_changed()
    /// @throws std::runtime_error in before_step(), or if a plugin is being told of a change of the model
    void check_model_can_change(const std::string& function) const;
    /// @throws std::runtime_error in before_step(), whose thread cannot wait for itself
    void check_not_in_before_step(const std::string& function) const;

    /**
     * @brief While it exists, the model changes: the plugins are told before and after it, also if the change fails.
     *        No lock can be held when it is made nor when it ends, since the plugins call the methods of the simulator.
     */
    class Change
    {
    public:
        Change(PluginList& plugins, Simulator& simulator);
        ~Change();
        Change(const Change&) = delete;
        Change& operator=(const Change&) = delete;
        /// The new model has these settings. The plugins get them at the end, after model_changed(): those that the model does not
        /// have stay as they are.
        void set_settings(const PluginSettings& settings) { settings_ = settings; }
    private:
        PluginList& plugins_;
        Simulator& simulator_;
        std::unique_lock<std::mutex> lock_;  // no before_step() meanwhile
        std::optional<PluginSettings> settings_;
    };

private:
    using Method = void (Plugin::*)(Simulator&);
    void _call_all(const Method& method, const char* method_name, Simulator& simulator);
    // Changes stepped_ with the lock of the steps, unless a Change has it already
    template <typename Function> void _change_stepped(Function&& change);

    using Plugins = std::vector<std::pair<std::string, std::shared_ptr<Plugin>>>;
    Plugins plugins_;
    PluginSettings saved_settings_;  // of the plugins that are not in the list

    std::shared_ptr<Plugin> _find(const std::string& name) const;  // nullptr: there is none
    static SavedSettings _settings_to_save(const Plugin& plugin);
    static PluginValue _set_setting(Plugin& plugin, const std::string& setting, const PluginValue& value, Simulator& simulator);
    void _load_settings(PluginSettings settings, Simulator& simulator);

    std::mutex step_mutex_;
    std::mutex step_turn_;  // of who waits for step_mutex_, so that the steps do not take it always before the main thread
    Plugins stepped_;       // those with before_step(). With step_mutex_
    std::atomic<bool> has_before_step_{false};
    bool changing_{false};  // a Change has step_mutex_. Main thread only

    mutable std::mutex failed_mutex_;  // no other lock is taken while holding it
    Plugins failed_;                   // in before_step(): the main thread stops them
};

}  // namespace mujoco_stage
