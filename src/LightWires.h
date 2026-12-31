/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): how the lights of the model are drawn (Simulator::VIEW_OPTION::LIGHTS).

#pragma once
#include "CameraWires.h"

namespace mujoco_stage
{

/**
 * @brief light_wires returns the lines of a light. A spotlight is a cone with its angle; a directional one, a sun with a line towards where
 *        it shines; and a point light, a small circle with rays. The circles of the last two always face the view.
 * @param pos, dir Where it is in the world, and the direction in which it shines, as in mjData.
 * @param eye That of the view (see mjv_averageCamera()).
 * @return Nothing if the light is behind the view, or if it is an image around the scene, which is nowhere.
 */
inline std::vector<WireStrip> light_wires(const mjModel* m, const int& id, const mjtNum pos[3], const mjtNum dir[3], const mjvGLCamera& eye)
{
    const double length = wire_length(pos, eye);
    if (length <= 0 || m->light_type[id] == mjLIGHT_IMAGE)
        return {};
    // A point at some distances along two axes and, optionally, along the direction of the light
    auto point = [&](const mjtNum x[3], const double& a, const mjtNum y[3], const double& b, const double& along = 0) {
        std::array<mjtNum, 3> p{};
        for (int k = 0; k < 3; k++)
            p[k] = pos[k] + length*(a*x[k] + b*y[k] + along*dir[k]);
        return p;
    };
    auto circle = [&](const mjtNum x[3], const mjtNum y[3], const double& radius, const double& along) {
        constexpr int SIDES = 24;
        WireStrip strip;
        for (int i = 0; i <= SIDES; i++)
            strip.push_back(point(x, radius*std::cos(2*mjPI*(i % SIDES)/SIDES), y, radius*std::sin(2*mjPI*(i % SIDES)/SIDES), along));
        return strip;
    };
    std::vector<WireStrip> strips;

    const double cutoff = m->light_cutoff[id];  // from its axis, in degrees
    if (m->light_type[id] == mjLIGHT_SPOT && cutoff < 90)
    {
        mjtNum quat[4], mat[9];
        mju_quatZ2Vec(quat, dir);
        mju_quat2Mat(mat, quat);
        const mjtNum x[3] = {mat[0], mat[3], mat[6]}, y[3] = {mat[1], mat[4], mat[7]};
        const double angle = std::max(1.0, cutoff)*mjPI/180, radius = std::sin(angle), height = std::cos(angle);
        strips.push_back(circle(x, y, radius, height));
        for (int i = 0; i < 4; i++)
            strips.push_back({point(x, 0, y, 0), point(x, radius*std::cos(0.5*mjPI*i), y, radius*std::sin(0.5*mjPI*i), height)});
        return strips;
    }

    const mjtNum forward[3] = {eye.forward[0], eye.forward[1], eye.forward[2]}, up[3] = {eye.up[0], eye.up[1], eye.up[2]};
    mjtNum right[3];
    mju_cross(right, forward, up);
    mju_normalize3(right);
    const bool is_sun = m->light_type[id] == mjLIGHT_DIRECTIONAL;
    const double radius = is_sun ? 0.22 : 0.1, start = is_sun ? 0.3 : 0.18, end = is_sun ? 0.45 : 0.4;
    strips.push_back(circle(right, up, radius, 0));
    for (int i = 0; i < 8; i++)
    {
        const double c = std::cos(0.25*mjPI*i), s = std::sin(0.25*mjPI*i);
        strips.push_back({point(right, start*c, up, start*s), point(right, end*c, up, end*s)});
    }
    if (is_sun)
        strips.push_back({point(right, 0, up, 0), point(right, 0, up, 0, 1.5)});
    return strips;
}

}  // namespace mujoco_stage
