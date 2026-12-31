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

enum class CALL { NONE, UPDATE, STEP, CHANGE };

/// What the plugins of a list are doing in this thread
struct Calling
{
    const PluginList* list = nullptr;
    CALL call = CALL::NONE;
};
thread_local Calling calling;

/// Sets it while it exists
class CallScope
{
public:
    CallScope(const PluginList* list, const CALL& call) : previous_(std::exchange(calling, Calling{list, call})) {}
    ~CallScope() { calling = previous_; }
    CallScope(const CallScope&) = delete;
    CallScope& operator=(const CallScope&) = delete;
private:
    const Calling previous_;
};
}  // namespace

bool PluginList::has(const std::string& name) const
{
    return std::any_of(plugins_.begin(), plugins_.end(), [&](const auto& plugin) { return plugin.first == name; });
}

std::vector<std::string> PluginList::names() const
{
    const std::lock_guard<std::mutex> lock(failed_mutex_);
    std::vector<std::string> names;
    for (const auto& plugin : plugins_)
        if (std::find(failed_.begin(), failed_.end(), plugin) == failed_.end())
            names.push_back(plugin.first);
    return names;
}

void PluginList::add(const std::string& name, const std::shared_ptr<Plugin>& plugin, Simulator& simulator)
{
    // Those of the scene, also for the settings that it adds in start()
    const auto saved = saved_settings_.find(name);
    std::vector<std::string> warnings;
    {
        const std::lock_guard<std::mutex> lock(plugin->settings_mutex_);
        plugin->saved_settings_ = saved != saved_settings_.end() ? saved->second : SavedSettings();
        plugin->own_settings_ = plugin->settings_.size();
        plugin->own_items_ = plugin->items_.size();
        for (PluginSetting& setting : plugin->settings_)
            if (std::string warning = plugin->_use_saved(setting); !warning.empty())
                warnings.push_back(std::move(warning));
    }
    for (const std::string& warning : warnings)
        report_warning(warning);
    try
    {
        plugin->start(simulator);
    }
    catch (...)
    {
        const std::lock_guard<std::mutex> lock(plugin->settings_mutex_);
        plugin->settings_.resize(plugin->own_settings_);
        plugin->items_.resize(plugin->own_items_);
        throw;
    }
    saved_settings_.erase(name);
    plugins_.emplace_back(name, plugin);
    if (plugin->has_before_step())
        _change_stepped([&]() { stepped_.emplace_back(name, plugin); });
}

template <typename Function>
void PluginList::_change_stepped(Function&& change)
{
    std::unique_lock<std::mutex> lock;
    if (!changing_)
        lock = lock_step(true);
    change();
    has_before_step_ = !stepped_.empty();
}

void PluginList::remove(const std::string& name, Simulator& simulator)
{
    const auto it = std::find_if(plugins_.begin(), plugins_.end(), [&](const auto& plugin) { return plugin.first == name; });
    if (it == plugins_.end())
        return;
    // Out of the list first, so that it is not told of what it does as it stops
    const auto [removed_name, plugin] = std::move(*it);
    plugins_.erase(it);
    const auto forget = [&removed = plugin](Plugins& plugins) {
        plugins.erase(std::remove_if(plugins.begin(), plugins.end(), [&](const auto& other) { return other.second == removed; }),
                      plugins.end());
    };
    if (has_before_step_)
        _change_stepped([&]() { forget(stepped_); });
    {
        const std::lock_guard<std::mutex> lock(failed_mutex_);
        forget(failed_);
    }
    if (const std::string error = error_of([&, &stopped = *plugin]() { stopped.stop(simulator); }); !error.empty())
        report_warning("The plugin \"" + removed_name + "\" failed when it was stopped: " + error);
    // They are still of the scene. If the same object is added again, its start() adds its settings again
    if (SavedSettings settings = _settings_to_save(*plugin); !settings.empty())
        saved_settings_[removed_name] = std::move(settings);
    const std::lock_guard<std::mutex> lock(plugin->settings_mutex_);
    plugin->settings_.resize(plugin->own_settings_);
    plugin->items_.resize(plugin->own_items_);
}

std::shared_ptr<Plugin> PluginList::_find(const std::string& name) const
{
    const auto it = std::find_if(plugins_.begin(), plugins_.end(), [&](const auto& plugin) { return plugin.first == name; });
    return it != plugins_.end() ? it->second : nullptr;
}

std::vector<PluginSetting> PluginList::settings(const std::string& name) const
{
    const std::shared_ptr<Plugin> plugin = _find(name);
    if (!plugin)
        return {};
    const std::lock_guard<std::mutex> lock(plugin->settings_mutex_);
    return plugin->settings_;
}

std::vector<PluginItem> PluginList::items(const std::string& name) const
{
    const std::shared_ptr<Plugin> plugin = _find(name);
    if (!plugin)
        return {};
    const std::lock_guard<std::mutex> lock(plugin->settings_mutex_);
    return plugin->items_;
}

void PluginList::press_button(const std::string& name, const std::string& button, Simulator& simulator)
{
    const std::shared_ptr<Plugin> plugin = _find(name);
    if (!plugin)
        throw std::invalid_argument("The plugin \"" + name + "\" does not exist");
    const std::vector<PluginItem> all = items(name);
    if (std::none_of(all.begin(), all.end(), [&](const PluginItem& item) { return item.type == PluginItem::TYPE::BUTTON && item.name == button; }))
        throw std::invalid_argument("There is no button \"" + button + "\"");
    const CallScope scope(this, CALL::UPDATE);
    if (const std::string error = error_of([&]() { plugin->button_pressed(simulator, button); }); !error.empty())
        throw std::runtime_error(error);
}

SavedSettings PluginList::_settings_to_save(const Plugin& plugin)
{
    const std::lock_guard<std::mutex> lock(plugin.settings_mutex_);
    SavedSettings settings = plugin.saved_settings_;
    for (const PluginSetting& setting : plugin.settings_)
        settings[setting.name] = text_of(setting.value);
    return settings;
}

PluginSettings PluginList::all_settings() const
{
    PluginSettings settings = saved_settings_;
    for (const auto& [name, plugin] : plugins_)
        if (SavedSettings saved = _settings_to_save(*plugin); !saved.empty())
            settings[name] = std::move(saved);
    return settings;
}

PluginValue PluginList::_set_setting(Plugin& plugin, const std::string& setting, const PluginValue& value, Simulator& simulator)
{
    // Changes the value and returns the previous one
    const auto change = [&](const PluginValue& new_value) {
        const std::lock_guard<std::mutex> lock(plugin.settings_mutex_);
        for (PluginSetting& other : plugin.settings_)
            if (other.name == setting)
                return std::exchange(other.value, checked_value(other, new_value));
        throw std::invalid_argument("There is no setting \"" + setting + "\"");
    };
    const PluginValue previous = change(value);
    if (previous == value)
        return previous;
    if (const std::string error = error_of([&]() { plugin.setting_changed(simulator, setting); }); !error.empty())
    {
        change(previous);
        throw std::runtime_error(error);
    }
    return previous;
}

PluginValue PluginList::set_setting(const std::string& name, const std::string& setting, const PluginValue& value,
                                    Simulator& simulator)
{
    const std::shared_ptr<Plugin> plugin = _find(name);
    if (!plugin)
        throw std::invalid_argument("The plugin \"" + name + "\" does not exist");
    // No before_step() meanwhile. A plugin can also change a setting while it is told of a change
    std::unique_lock<std::mutex> lock;
    if (!changing_)
        lock = lock_step(true);
    struct Changing
    {
        bool& flag;
        const bool previous;
        ~Changing() { flag = previous; }
    } const changing{changing_, std::exchange(changing_, true)};
    const CallScope scope(this, CALL::CHANGE);
    return _set_setting(*plugin, setting, value, simulator);
}

void PluginList::restore_setting(const std::string& name, const std::string& setting, const PluginValue& value, Simulator& simulator)
{
    const std::vector<PluginSetting> current = settings(name);
    if (std::any_of(current.begin(), current.end(), [&](const PluginSetting& other) { return other.name == setting; }))
        set_setting(name, setting, value, simulator);
    else if (const std::shared_ptr<Plugin> plugin = _find(name))
    {
        const std::lock_guard<std::mutex> lock(plugin->settings_mutex_);
        plugin->saved_settings_[setting] = text_of(value);
    }
    else
        saved_settings_[name][setting] = text_of(value);
}

/**
 * @brief _load_settings gives the plugins the settings of a new model. The caller must hold the lock of the steps.
 */
void PluginList::_load_settings(PluginSettings settings, Simulator& simulator)
{
    for (const auto& [name, plugin] : std::vector(plugins_))
    {
        SavedSettings saved;
        if (const auto it = settings.find(name); it != settings.end())
            saved = std::move(it->second);
        settings.erase(name);
        for (const PluginSetting& setting : this->settings(name))
        {
            const auto it = saved.find(setting.name);
            if (it == saved.end())
                continue;
            const std::string error = error_of([&, &changed = *plugin]() {
                _set_setting(changed, setting.name, value_of(it->second, setting.value.type()), simulator);
            });
            if (!error.empty())
                report_warning("The setting \"" + setting.name + "\" of the plugin \"" + name + "\" stays as it is, since the value of the "
                               "scene cannot be used: " + error + ".");
            saved.erase(it);
        }
        const std::lock_guard<std::mutex> lock(plugin->settings_mutex_);
        plugin->saved_settings_ = std::move(saved);
    }
    saved_settings_ = std::move(settings);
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
    remove_failed(simulator);
    const CallScope scope(this, CALL::UPDATE);
    _call_all(&Plugin::update, "update", simulator);
}

void PluginList::remove_failed(Simulator& simulator)
{
    Plugins failed;
    {
        const std::lock_guard<std::mutex> lock(failed_mutex_);
        failed = failed_;
    }
    for (const auto& [name, plugin] : failed)
        remove(name, simulator);
}

std::unique_lock<std::mutex> PluginList::lock_step(const bool& wait)
{
    if (wait)
    {
        const std::lock_guard<std::mutex> turn(step_turn_);
        return std::unique_lock<std::mutex>(step_mutex_);
    }
    const std::unique_lock<std::mutex> turn(step_turn_, std::try_to_lock);
    return turn ? std::unique_lock<std::mutex>(step_mutex_, std::try_to_lock) : std::unique_lock<std::mutex>();
}

void PluginList::before_step(Simulator& simulator)
{
    const CallScope scope(this, CALL::STEP);
    for (auto it = stepped_.begin(); it != stepped_.end();)
    {
        const std::string error = error_of([&]() { it->second->before_step(simulator); });
        if (error.empty())
        {
            ++it;
            continue;
        }
        report_warning("The plugin \"" + it->first + "\" was removed, since its before_step() failed: " + error);
        {
            const std::lock_guard<std::mutex> lock(failed_mutex_);
            failed_.push_back(*it);
        }
        it = stepped_.erase(it);
        has_before_step_ = !stepped_.empty();
    }
}

bool PluginList::is_in_a_call() const
{
    return calling.list == this;
}

void PluginList::check_not_in_before_step(const std::string& function) const
{
    if (calling.list == this && calling.call == CALL::STEP)
        throw std::runtime_error("Bad call in Simulator::" + function + ". A plugin cannot call it in before_step(). Call it in "
                                 "update().");
}

void PluginList::check_model_can_change(const std::string& function) const
{
    check_not_in_before_step(function);
    if (calling.list == this && calling.call == CALL::CHANGE)
        throw std::runtime_error("Bad call in Simulator::" + function + ". A plugin cannot call it in before_model_change(), "
                                 "model_changed() nor setting_changed(). Call it in update().");
}

PluginList::Change::Change(PluginList& plugins, Simulator& simulator) : plugins_(plugins), simulator_(simulator)
{
    plugins_.remove_failed(simulator_);
    lock_ = plugins_.lock_step(true);
    plugins_.changing_ = true;
    const CallScope scope(&plugins_, CALL::CHANGE);
    plugins_._call_all(&Plugin::before_model_change, "before_model_change", simulator_);
}

PluginList::Change::~Change()
{
    {
        const CallScope scope(&plugins_, CALL::CHANGE);
        plugins_._call_all(&Plugin::model_changed, "model_changed", simulator_);
        if (settings_)
            plugins_._load_settings(std::move(*settings_), simulator_);
    }
    plugins_.changing_ = false;
}

}  // namespace mujoco_stage
