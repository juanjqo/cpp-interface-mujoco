/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): how the joints of the model are drawn (Simulator::VIEW_OPTION::JOINT_AXES).

#pragma once
#include "CameraWires.h"

namespace mujoco_stage
{

/**
 * @brief joint_wires returns the lines of a joint. A hinge is its axis with an arrow around it, towards where its position grows. A slide is
 *        its axis with an arrow at its end, and a sleeve. A ball joint has three circles, that turn with its body.
 *
 * It is as large as the body that it moves, but not larger than the symbols of the cameras, the lights and the sensors.
 * @param anchor, axis Those of the joint in the world, as in mjData.
 * @param mat The orientation of its body, as in mjData: the arrow of a hinge turns with it.
 * @param eye That of the view (see mjv_averageCamera()).
 * @return Nothing for a free joint, or if the joint is behind the view, or in the same place.
 */
inline std::vector<WireStrip> joint_wires(const mjModel* m, const int& id, const mjtNum anchor[3], const mjtNum axis[3], const mjtNum mat[9],
                                          const mjvGLCamera& eye)
{
    const double largest = wire_length(anchor, eye);
    if (largest <= 0 || m->jnt_type[id] == mjJNT_FREE)
        return {};
    const int body = m->jnt_bodyid[id];
    double reach = 0;
    for (int g = m->body_geomadr[body]; g < m->body_geomadr[body] + m->body_geomnum[body]; g++)
        reach = std::max(reach, static_cast<double>(m->geom_rbound[g]));
    const double length = reach > 0 ? std::clamp(2*reach, 0.4*largest, largest) : largest;

    using Axis = std::array<mjtNum, 3>;
    // a, along the axis. u and v, of the body, are perpendicular to it
    const mjtNum* local = m->jnt_axis + 3*id;
    int least = 0;
    for (int k = 1; k < 3; k++)
        if (std::abs(local[k]) < std::abs(local[least]))
            least = k;
    const Axis a = {axis[0], axis[1], axis[2]};
    Axis u = {mat[least], mat[3 + least], mat[6 + least]}, v;
    mju_addToScl3(u.data(), a.data(), -mju_dot3(u.data(), a.data()));
    mju_normalize3(u.data());
    mju_cross(v.data(), a.data(), u.data());

    auto point = [&](const Axis& x, const double& along_x, const Axis& y, const double& along_y, const double& along_a = 0) {
        std::array<mjtNum, 3> p{};
        for (int k = 0; k < 3; k++)
            p[k] = anchor[k] + length*(along_x*x[k] + along_y*y[k] + along_a*a[k]);
        return p;
    };
    auto arc = [&](const Axis& x, const Axis& y, const double& radius, const double& angle) {
        constexpr int PARTS = 32;
        WireStrip strip;
        for (int i = 0; i <= PARTS; i++)
            strip.push_back(point(x, radius*std::cos(angle*i/PARTS), y, radius*std::sin(angle*i/PARTS)));
        return strip;
    };

    constexpr double END = 0.6, HEAD = 0.13;
    std::vector<WireStrip> strips;
    switch (m->jnt_type[id])
    {
    case mjJNT_HINGE:
    {
        constexpr double RADIUS = 0.36, ANGLE = 1.6*mjPI;
        strips.push_back({point(u, 0, v, 0, -END), point(u, 0, v, 0, END)});
        strips.push_back(arc(u, v, RADIUS, ANGLE));
        // The head of the arrow is on the plane of the arc
        const double c = std::cos(ANGLE), s = std::sin(ANGLE);
        auto head = [&](const double& radius) { return point(u, radius*c + HEAD*s, v, radius*s - HEAD*c); };
        strips.push_back({head(RADIUS - 0.75*HEAD), point(u, RADIUS*c, v, RADIUS*s), head(RADIUS + 0.75*HEAD)});
        break;
    }
    case mjJNT_SLIDE:
    {
        constexpr double SIDE = 0.13, HALF = 0.22;
        strips.push_back({point(u, 0, v, 0, -END), point(u, 0, v, 0, END)});
        for (const Axis& side : {u, v})
            strips.push_back({point(side, -0.6*HEAD, side, 0, END - HEAD), point(side, 0, side, 0, END), point(side, 0.6*HEAD, side, 0, END - HEAD)});
        const double corners[4][2] = {{-SIDE, -SIDE}, {SIDE, -SIDE}, {SIDE, SIDE}, {-SIDE, SIDE}};
        for (const double& height : {-HALF, HALF})
        {
            WireStrip& strip = strips.emplace_back();
            for (int i = 0; i <= 4; i++)
                strip.push_back(point(u, corners[i % 4][0], v, corners[i % 4][1], height));
        }
        for (const auto& corner : corners)
            strips.push_back({point(u, corner[0], v, corner[1], -HALF), point(u, corner[0], v, corner[1], HALF)});
        break;
    }
    default:  // a ball
    {
        const Axis x = {mat[0], mat[3], mat[6]}, y = {mat[1], mat[4], mat[7]}, z = {mat[2], mat[5], mat[8]};
        strips = {arc(x, y, 0.3, 2*mjPI), arc(y, z, 0.3, 2*mjPI), arc(z, x, 0.3, 2*mjPI)};
        break;
    }
    }
    return strips;
}

}  // namespace mujoco_stage
