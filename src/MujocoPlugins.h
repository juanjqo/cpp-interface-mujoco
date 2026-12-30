/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the plugins of MuJoCo (actuators, sensors and shapes), which are part of its physics. They are
// not those of this library (see Plugin.h).

#pragma once
#include <string>
#include <vector>
#include "mujoco/mujoco.h"

namespace mujoco_stage
{

/**
 * @brief Registers the plugins that come with MuJoCo (mujoco.pid, mujoco.sensor.touch_grid and mujoco.sdf.*), which are built
 *        into this library, except those that the program already loaded.
 */
void register_mujoco_plugins();

std::vector<std::string> mujoco_plugin_names();  // those that are registered

/// As mj_parseXML(), but the models can use the plugins that come with MuJoCo. They are only registered if a model needs one
mjSpec* parse_xml(const char* file, const mjVFS* vfs, char* error, const int& error_size);

}  // namespace mujoco_stage
