/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the axes of the sites of the model.

#pragma once
#include <vector>
#include "mujoco/mujoco.h"

namespace mujoco_stage
{

/**
 * @brief site_frames returns the axes of the sites that are drawn with some options, if they are asked for (mjFRAME_SITE). Those of each
 *        one have the size of its shape: MuJoCo gives all of them the same size, that of the whole model, so its own ones must be off.
 */
std::vector<mjvGeom> site_frames(const mjModel* m, const mjData* d, const mjvOption& options);

}  // namespace mujoco_stage
