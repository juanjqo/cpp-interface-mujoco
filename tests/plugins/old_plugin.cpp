/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// A plugin built with another version of the library, OTHER_VERSION
#include <mujoco_stage/Plugin.h>
#undef MUJOCO_STAGE_PLUGIN_BUILD
#define MUJOCO_STAGE_PLUGIN_BUILD OTHER_VERSION

MUJOCO_STAGE_PLUGIN(mujoco_stage::Plugin)
