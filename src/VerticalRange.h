/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the height of the geometries.

#pragma once
#include "mujoco/mujoco.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace mujoco_stage
{

/**
 * @brief vertical_range returns the lowest and the highest points of a geometry, for its orientation mat.
 */
inline std::pair<mjtNum, mjtNum> vertical_range(const mjModel* m, const int& g, const mjtNum* pos, const mjtNum* mat)
{
    const mjtNum* size = m->geom_size + 3 * g;
    const mjtNum* up = mat + 6;  // the vertical, in the frame of the geometry
    mjtNum half;
    switch (m->geom_type[g])
    {
    case mjGEOM_SPHERE:    half = size[0]; break;
    case mjGEOM_CAPSULE:   half = size[0] + size[1] * std::abs(up[2]); break;
    case mjGEOM_CYLINDER:  half = size[0] * std::hypot(up[0], up[1]) + size[1] * std::abs(up[2]); break;
    case mjGEOM_ELLIPSOID: half = std::hypot(size[0] * up[0], size[1] * up[1], size[2] * up[2]); break;
    case mjGEOM_MESH:
    {
        const int mesh = m->geom_dataid[g];
        const float* vertex = m->mesh_vert + 3 * m->mesh_vertadr[mesh];
        mjtNum lowest = std::numeric_limits<mjtNum>::max(), highest = std::numeric_limits<mjtNum>::lowest();
        for (int i = 0; i < m->mesh_vertnum[mesh]; i++, vertex += 3)
        {
            const mjtNum z = up[0] * vertex[0] + up[1] * vertex[1] + up[2] * vertex[2];
            lowest = std::min(lowest, z);
            highest = std::max(highest, z);
        }
        return {pos[2] + lowest, pos[2] + highest};
    }
    default:  // a box, or the box around it
    {
        const mjtNum* box = m->geom_aabb + 6 * g;  // center and half sizes
        half = std::abs(up[0]) * box[3] + std::abs(up[1]) * box[4] + std::abs(up[2]) * box[5];
        const mjtNum center = pos[2] + mju_dot3(up, box);
        return {center - half, center + half};
    }
    }
    return {pos[2] - half, pos[2] + half};
}

}  // namespace mujoco_stage
