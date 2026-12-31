/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "SiteFrames.h"
#include <algorithm>

namespace mujoco_stage
{

std::vector<mjvGeom> site_frames(const mjModel* m, const mjData* d, const mjvOption& options)
{
    constexpr double LENGTH = 2.5;  // of half of the largest side of the shape: they come out of it
    constexpr double WIDTH = 0.05;  // of the length
    std::vector<mjvGeom> geoms;
    if (options.frame != mjFRAME_SITE)
        return geoms;
    for (int i = 0; i < m->nsite; i++)
    {
        // The same that MuJoCo draws
        const float* rgba = m->site_matid[i] >= 0 ? m->mat_rgba + 4 * m->site_matid[i] : m->site_rgba + 4 * i;
        if (!options.sitegroup[std::clamp(m->site_group[i], 0, mjNGROUP - 1)] || rgba[3] == 0)
            continue;
        const mjtNum *size = m->site_size + 3 * i, *x = d->site_xpos + 3 * i, *r = d->site_xmat + 9 * i;
        const int type = m->site_type[i];
        const mjtNum half = type == mjGEOM_SPHERE ? size[0]
                            : type == mjGEOM_CAPSULE ? size[0] + size[1]
                            : type == mjGEOM_CYLINDER ? std::max(size[0], size[1])
                                                      : std::max({size[0], size[1], size[2]});
        const mjtNum length = LENGTH * half;
        for (int axis = 0; axis < 3; axis++)
        {
            const mjtNum end[3] = {x[0] + length * r[axis], x[1] + length * r[3 + axis], x[2] + length * r[6 + axis]};
            float color[4] = {0, 0, 0, 1};
            color[axis] = 0.9f;
            mjvGeom geom;
            mjv_initGeom(&geom, mjGEOM_CYLINDER, nullptr, nullptr, nullptr, color);
            mjv_connector(&geom, mjGEOM_CYLINDER, WIDTH * length, x, end);
            geom.category = mjCAT_DECOR;
            geom.objid = i;
            geoms.push_back(geom);
        }
    }
    return geoms;
}

}  // namespace mujoco_stage
