/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the settings of the plugins (see Plugin::add_setting()) in the XML file of the scene

#pragma once
#include <map>
#include <string>
#include "SceneTexts.h"
#include "mujoco_stage/PluginSetting.h"

namespace mujoco_stage
{

using SavedSettings = std::map<std::string, std::string>;         // the value of each one, by its name
using PluginSettings = std::map<std::string, SavedSettings>;      // of each plugin

SceneTexts write_plugin_settings(const PluginSettings& settings);
PluginSettings read_plugin_settings(const SceneTexts& texts);

std::string text_of(const PluginValue& value);
/// @throws std::invalid_argument if the text is not a value of that type
PluginValue value_of(const std::string& text, const PluginValue::TYPE& type);

/// The value that the setting would have, with its type. @throws std::invalid_argument if it cannot have it
PluginValue checked_value(const PluginSetting& setting, const PluginValue& value);

}  // namespace mujoco_stage
