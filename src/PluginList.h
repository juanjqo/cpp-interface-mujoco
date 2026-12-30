/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#pragma once
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include "mujoco_stage/Plugin.h"

namespace mujoco_stage
{

/**
 * @brief The plugins of a simulator, in the order in which they were added. Main thread only.
 *
 * It calls their methods. A plugin that throws an exception is stopped and removed, with a warning, except when it starts.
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

    // Whether a plugin is being told of a change of the model, or updated
    bool is_notifying() const { return notifying_; }
    bool is_updating() const { return updating_; }

    /// @throws std::runtime_error if a plugin is being told of a change of the model, which cannot change again meanwhile
    void check_model_can_change(const std::string& function) const;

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
    private:
        PluginList& plugins_;
        Simulator& simulator_;
    };

private:
    using Method = void (Plugin::*)(Simulator&);
    void _call_all(const Method& method, const char* method_name, Simulator& simulator);

    std::vector<std::pair<std::string, std::shared_ptr<Plugin>>> plugins_;
    bool notifying_{false};
    bool updating_{false};
};

}  // namespace mujoco_stage
