/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// A library without MUJOCO_STAGE_PLUGIN()
#include <mujoco_stage/Plugin.h>

MUJOCO_STAGE_PLUGIN_EXPORT int not_a_plugin();
int not_a_plugin() { return 0; }
