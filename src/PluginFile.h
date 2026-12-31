/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#pragma once
#include <filesystem>
#include <memory>
#include <string>
#include <vector>
#include "mujoco_stage/Plugin.h"

namespace mujoco_stage
{

/**
 * @brief Loads the library of a plugin (MUJOCO_STAGE_PLUGIN()) and makes one of its objects. The library stays loaded until
 *        the program ends, since a plugin can leave threads and objects of other libraries (e.g., those of ROS 2) that still use
 *        its code.
 * @throws std::runtime_error if it cannot be loaded, it is not a plugin, or it was built for another version of this library (the last
 *         number can be different)
 */
std::shared_ptr<Plugin> load_plugin_file(const std::string& file);

/**
 * @brief Loads the plugins of MuJoCo (mjPLUGIN_LIB_INIT) of a library, or of all those of a folder. Those of a name that is already
 *        registered are not loaded: the previous ones stay.
 * @return The names of the plugins, which the models can now use
 * @throws std::runtime_error if there are none, or the library cannot be loaded (in a folder, it is a warning)
 */
std::vector<std::string> load_mujoco_plugin_files(const std::string& path);

/// Whether a library has MUJOCO_STAGE_PLUGIN(), without running its code
bool is_stage_plugin(const std::string& file);

/// Whether a file can be a plugin in this system, by its extension
bool is_plugin_file(const std::filesystem::path& file);

/// The extensions of the plugins in this system, for the user
std::string plugin_extensions();

/// The name of a plugin from that of its file, e.g., robot_driver for librobot_driver.so
std::string plugin_name(const std::string& file);

}  // namespace mujoco_stage
