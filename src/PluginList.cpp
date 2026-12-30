/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "PluginList.h"
#include <algorithm>
#include <exception>
#include <stdexcept>
#include "Messages.h"

namespace mujoco_stage
{

namespace
{
/// Calls a function of a plugin. @return what it throws, or an empty text if it does not.
template <typename Function>
std::string error_of(Function&& function)
{
    try
    {
        function();
        return "";
    }
    catch (const std::exception& e)
    {
        return *e.what() ? e.what() : "unknown error";
    }
    catch (...)
    {
        return "unknown error";
    }
}

/// Sets a flag while it exists
class Flag
{
public:
    explicit Flag(bool& flag) : flag_(flag), previous_(std::exchange(flag, true)) {}
    ~Flag() { flag_ = previous_; }
    Flag(const Flag&) = delete;
    Flag& operator=(const Flag&) = delete;
private:
    bool& flag_;
    const bool previous_;
};
}  // namespace

bool PluginList::has(const std::string& name) const
{
    return std::any_of(plugins_.begin(), plugins_.end(), [&](const auto& plugin) { return plugin.first == name; });
}

std::vector<std::string> PluginList::names() const
{
    std::vector<std::string> names;
    for (const auto& [name, plugin] : plugins_)
        names.push_back(name);
    return names;
}

void PluginList::add(const std::string& name, const std::shared_ptr<Plugin>& plugin, Simulator& simulator)
{
    plugin->start(simulator);
    plugins_.emplace_back(name, plugin);
}

void PluginList::remove(const std::string& name, Simulator& simulator)
{
    const auto it = std::find_if(plugins_.begin(), plugins_.end(), [&](const auto& plugin) { return plugin.first == name; });
    if (it == plugins_.end())
        return;
    // Out of the list first, so that it is not told of what it does as it stops
    const auto [removed_name, plugin] = std::move(*it);
    plugins_.erase(it);
    if (const std::string error = error_of([&, &stopped = *plugin]() { stopped.stop(simulator); }); !error.empty())
        report_warning("The plugin \"" + removed_name + "\" failed when it was stopped: " + error);
}

void PluginList::remove_all(Simulator& simulator)
{
    while (!plugins_.empty())
        remove(std::string(plugins_.back().first), simulator);
}

void PluginList::_call_all(const Method& method, const char* method_name, Simulator& simulator)
{
    // A copy, since a plugin can add and remove plugins in its update()
    for (const auto& [name, plugin] : std::vector(plugins_))
    {
        const auto is_this = [&called = plugin](const auto& other) { return other.second == called; };
        if (std::none_of(plugins_.begin(), plugins_.end(), is_this))
            continue;
        const std::string error = error_of([&, &called = *plugin]() { (called.*method)(simulator); });
        if (error.empty())
            continue;
        report_warning("The plugin \"" + name + "\" was removed, since its " + method_name + "() failed: " + error);
        remove(name, simulator);
    }
}

void PluginList::update(Simulator& simulator)
{
    if (plugins_.empty())
        return;
    const Flag updating(updating_);
    _call_all(&Plugin::update, "update", simulator);
}

void PluginList::check_model_can_change(const std::string& function) const
{
    if (notifying_)
        throw std::runtime_error("Bad call in Simulator::" + function + ". A plugin cannot call it in before_model_change() nor in "
                                 "model_changed(). Call it in update().");
}

PluginList::Change::Change(PluginList& plugins, Simulator& simulator) : plugins_(plugins), simulator_(simulator)
{
    const Flag notifying(plugins_.notifying_);
    plugins_._call_all(&Plugin::before_model_change, "before_model_change", simulator_);
}

PluginList::Change::~Change()
{
    const Flag notifying(plugins_.notifying_);
    plugins_._call_all(&Plugin::model_changed, "model_changed", simulator_);
}

}  // namespace mujoco_stage
