/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "Placement.h"
#include <algorithm>
#include <cmath>

namespace mujoco_stage
{

namespace
{
constexpr double MAX_DISTANCE = 100;  // m. Near the horizon, the ground is much farther
constexpr double GAP = 0.01;          // m, to a wall

/// The distance to the first geometry, or to the ground. Negative if there is none.
double cast(const mjModel* m, const mjData* d, const mjtByte* geomgroup, const mjtNum start[3], const mjtNum ray[3], mjtNum normal[3])
{
    int geom = -1;
    const double distance = mj_ray(m, d, start, ray, geomgroup, 1, -1, &geom, normal);
    if (geom >= 0)
    {
        if (mju_dot3(normal, ray) > 0)  // seen from the inside
            mju_scl3(normal, normal, -1);
        return distance;
    }
    const double ground = ray[2] < 0 && start[2] >= 0 ? -start[2] / ray[2] : -1;
    normal[0] = normal[1] = 0;
    normal[2] = 1;
    return ground;
}
}  // namespace

void ray_of_view(const mjvScene& scene, const double& relx, const double& rely, const double& aspect_ratio, mjtNum start[3],
                 mjtNum ray[3])
{
    const mjvGLCamera cam = mjv_averageCamera(scene.camera, scene.camera + 1);
    mjtNum forward[3], up[3], right[3];
    for (int k = 0; k < 3; k++)
    {
        forward[k] = cam.forward[k];
        up[k] = cam.up[k];
        start[k] = cam.pos[k];
    }
    mju_cross(right, forward, up);
    mju_normalize3(right);
    const double half_width = cam.frustum_width > 0 ? cam.frustum_width
                                                    : 0.5 * aspect_ratio * (cam.frustum_top - cam.frustum_bottom);
    const double x = cam.frustum_center + (2 * relx - 1) * half_width;
    const double y = cam.frustum_bottom + rely * (cam.frustum_top - cam.frustum_bottom);
    for (int k = 0; k < 3; k++)
    {
        const double offset = x * right[k] + y * up[k];
        ray[k] = cam.orthographic ? forward[k] : cam.frustum_near * forward[k] + offset;
        if (cam.orthographic)
            start[k] += offset;
    }
    mju_normalize3(ray);
}

double depth_of_view(const mjModel* m, const mjData* d, const mjtByte* geomgroup, const mjvScene& scene, const double& relx,
                     const double& rely, const double& aspect_ratio, const double& target)
{
    const double farthest = std::max(target, m->stat.extent);
    const mjvGLCamera cam = mjv_averageCamera(scene.camera, scene.camera + 1);
    const auto depth = [&](const double& x, const double& y) {
        mjtNum start[3], ray[3], normal[3];
        ray_of_view(scene, x, y, aspect_ratio, start, ray);
        const double along = ray[0] * cam.forward[0] + ray[1] * cam.forward[1] + ray[2] * cam.forward[2];
        double travelled = 0;
        // The faces that are seen from the inside of an object are not drawn
        for (int i = 0; i < 4; i++)
        {
            int geom = -1;
            const double distance = mj_ray(m, d, start, ray, geomgroup, 1, -1, &geom, normal);
            if (geom < 0)
                break;
            travelled += distance;
            if (mju_dot3(normal, ray) <= 0)
                return std::min(travelled * along, farthest);
            mju_addToScl3(start, ray, distance + 1e-6);
        }
        return farthest;
    };
    double nearest = depth(relx, rely);
    if (nearest < farthest)
        return nearest;
    constexpr int SIDE = 5;
    for (int i = 0; i < SIDE; i++)
        for (int j = 0; j < SIDE; j++)
            nearest = std::min(nearest, depth((i + 0.5) / SIDE, (j + 0.5) / SIDE));
    return nearest;
}

bool place_on_scene(const mjModel* m, const mjData* d, const mjtByte* geomgroup, const mjtNum start[3], const mjtNum ray[3],
                    const mjtNum low[3], const mjtNum high[3], mjtNum pos[3])
{
    mjtNum normal[3];
    const double distance = cast(m, d, geomgroup, start, ray, normal);
    if (distance < 0 || distance > MAX_DISTANCE)
        return false;
    mju_addScl3(pos, start, ray, distance);
    if (normal[2] < 0.5)
    {
        // Not on it, but in front of it: as far as the box reaches towards it
        if (const double horizontal = std::hypot(normal[0], normal[1]); horizontal > 0.1)
        {
            double reach = 0;
            for (int k = 0; k < 2; k++)
                reach -= normal[k] / horizontal * (normal[k] > 0 ? low[k] : high[k]);
            for (int k = 0; k < 2; k++)
                pos[k] += normal[k] / horizontal * (std::max(0.0, reach) + GAP);
        }
        const mjtNum from[3] = {pos[0], pos[1], pos[2] - (normal[2] < -0.5 ? GAP : 0)}, down[3] = {0, 0, -1};
        const double height = cast(m, d, geomgroup, from, down, normal);
        if (height < 0)
            return false;
        pos[2] = from[2] - height;
    }
    // Values that are easier to read in the file. Its origin is on the surface, unless something of it is lower
    for (int k = 0; k < 2; k++)
        pos[k] = std::round(1000 * pos[k]) / 1000;
    pos[2] = std::round(1e5 * (pos[2] - std::min(0.0, static_cast<double>(low[2])))) / 1e5;
    for (int k = 0; k < 3; k++)
        pos[k] += 0.0;  // not -0
    return true;
}

}  // namespace mujoco_stage
