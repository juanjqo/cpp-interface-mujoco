/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "mujoco_stage/Plugin.h"
#include <algorithm>
#include <stdexcept>
#include "Messages.h"
#include "PluginSettings.h"

namespace mujoco_stage
{

void Plugin::add_setting(const std::string& name, const PluginValue& value, const std::string& description)
{
    PluginSetting setting;
    setting.name = name;
    setting.value = value;
    setting.description = description;
    _add_setting(std::move(setting));
}

void Plugin::add_number_setting(const std::string& name, const PluginValue& value, const double& min, const double& max,
                                const std::string& description)
{
    PluginSetting setting;
    setting.name = name;
    setting.value = value;
    setting.description = description;
    setting.min = min;
    setting.max = max;
    if (value.type() != PluginValue::TYPE::INTEGER && value.type() != PluginValue::TYPE::NUMBER)
        throw std::invalid_argument("Bad call in Plugin::add_number_setting. \"" + name + "\" is not a number.");
    _add_setting(std::move(setting));
}

void Plugin::add_choice_setting(const std::string& name, const std::string& value, const std::vector<std::string>& choices,
                                const std::string& description)
{
    PluginSetting setting;
    setting.name = name;
    setting.value = value;
    setting.description = description;
    setting.choices = choices;
    if (choices.empty())
        throw std::invalid_argument("Bad call in Plugin::add_choice_setting. \"" + name + "\" has no choices.");
    _add_setting(std::move(setting));
}

void Plugin::add_file_setting(const std::string& name, const std::string& value, const std::vector<std::string>& extensions,
                              const std::string& description)
{
    PluginSetting setting;
    setting.name = name;
    setting.value = value;
    setting.description = description;
    setting.is_file = true;
    setting.extensions = extensions;
    for (const std::string& extension : extensions)
        if (extension.size() < 2 || extension[0] != '.')
            throw std::invalid_argument("Bad call in Plugin::add_file_setting. \"" + extension + "\" is not an extension, e.g., \".csv\".");
    _add_setting(std::move(setting));
}

PluginValue Plugin::get_setting(const std::string& name) const
{
    const std::lock_guard<std::mutex> lock(settings_mutex_);
    for (const PluginSetting& setting : settings_)
        if (setting.name == name)
            return setting.value;
    throw std::runtime_error("Bad call in Plugin::get_setting. The setting \"" + name + "\" does not exist.");
}

void Plugin::_add_setting(PluginSetting setting)
{
    const std::string function_name = "Bad call in Plugin::add_setting";
    if (setting.name.empty())
        throw std::invalid_argument(function_name + ". The name cannot be empty.");
    try
    {
        setting.value = checked_value(setting, setting.value);
    }
    catch (const std::invalid_argument& e)
    {
        throw std::invalid_argument(function_name + ". " + e.what() + ".");
    }
    std::string warning;
    {
        const std::lock_guard<std::mutex> lock(settings_mutex_);
        for (const PluginSetting& other : settings_)
            if (other.name == setting.name)
                throw std::invalid_argument(function_name + ". The setting \"" + setting.name + "\" already exists.");
        settings_.push_back(std::move(setting));
        warning = _use_saved(settings_.back());
    }
    if (!warning.empty())
        report_warning(warning);
}

// The caller must hold settings_mutex_. Returns a warning if the saved value cannot be used
std::string Plugin::_use_saved(PluginSetting& setting)
{
    const auto saved = saved_settings_.find(setting.name);
    if (saved == saved_settings_.end())
        return "";
    const std::string text = saved->second;
    saved_settings_.erase(saved);
    try
    {
        setting.value = checked_value(setting, value_of(text, setting.value.type()));
        return "";
    }
    catch (const std::invalid_argument& e)
    {
        return "The setting \"" + setting.name + "\" of a plugin stays as it is, since the value of the scene cannot be used: " + e.what()
               + ".";
    }
}

}  // namespace mujoco_stage
