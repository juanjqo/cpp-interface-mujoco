/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): how the cameras of the model are drawn (Simulator::VIEW_OPTION::CAMERAS).

#pragma once
#include "mujoco/mujoco.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace mujoco_stage
{

/// Points that are joined with lines
using WireStrip = std::vector<std::array<mjtNum, 3>>;

/**
 * @brief wire_length returns the size in meters with which a camera or a light is drawn in the view: 20 cm, unless it would be too small or
 *        too large there. It is 0 if it is behind the view, or in the same place.
 * @param eye That of the view (see mjv_averageCamera()).
 */
inline double wire_length(const mjtNum pos[3], const mjvGLCamera& eye)
{
    constexpr double LENGTH = 0.2;                      // m
    constexpr double SMALLEST = 0.05, LARGEST = 0.15;   // fractions of the height of the view
    double depth = 0;
    for (int k = 0; k < 3; k++)
        depth += eye.forward[k]*(pos[k] - eye.pos[k]);
    if (depth <= eye.frustum_near)
        return 0;
    const double height_of_view = (eye.frustum_top - eye.frustum_bottom)*(eye.orthographic ? 1.0 : depth/eye.frustum_near);
    return std::clamp(LENGTH, SMALLEST*height_of_view, LARGEST*height_of_view);
}

/**
 * @brief camera_wires returns the lines of a camera, as in Blender: a pyramid from the camera to its image, with a triangle on the
 *        upper side of the image. An orthographic camera is a box.
 *
 * Its shape is that of what the camera sees.
 * @param pos, mat The pose of the camera in the world, as in mjData (it looks along its -z axis).
 * @param eye That of the view (see mjv_averageCamera()).
 * @return Nothing if the camera is behind the view, or in the same place.
 */
inline std::vector<WireStrip> camera_wires(const mjModel* m, const int& id, const mjtNum pos[3], const mjtNum mat[9], const mjvGLCamera& eye)
{
    const double length = wire_length(pos, eye);
    if (length <= 0)
        return {};

    // Half of the image, at a distance of 1
    const int* resolution = m->cam_resolution + 2*id;
    const bool has_resolution = resolution[0] > 1 || resolution[1] > 1;  // otherwise, 640 x 480
    double up = std::tan(0.5*std::clamp(static_cast<double>(m->cam_fovy[id]), 1.0, 175.0)*mjPI/180);
    double right = up*(has_resolution ? static_cast<double>(resolution[0])/std::max(1, resolution[1]) : 4.0/3);
    const bool is_box = m->cam_projection[id] == mjPROJ_ORTHOGRAPHIC;  // cam_fovy is a length
    const float *sensor = m->cam_sensorsize + 2*id, *focal = m->cam_intrinsic + 4*id;
    if (!is_box && sensor[0] > 0 && sensor[1] > 0 && focal[0] > 0 && focal[1] > 0)
    {
        right = 0.5*sensor[0]/focal[0];
        up = 0.5*sensor[1]/focal[1];
    }
    // Its corners are always at the same distance, also with a very wide field of view
    const double aspect = right/up;
    if (is_box)
        up = 0.5/std::hypot(1, aspect), right = aspect*up;
    const double scale = is_box ? length : length/std::sqrt(1 + right*right + up*up);

    auto point = [&](const double& x, const double& y, const double& z) {
        std::array<mjtNum, 3> p{};
        for (int k = 0; k < 3; k++)
            p[k] = pos[k] + scale*(x*mat[3*k] + y*mat[3*k + 1] - z*mat[3*k + 2]);
        return p;
    };
    const double corners[4][2] = {{-right, -up}, {right, -up}, {right, up}, {-right, up}};
    auto rectangle = [&](const double& z) {
        WireStrip strip;
        for (int i = 0; i <= 4; i++)
            strip.push_back(point(corners[i % 4][0], corners[i % 4][1], z));
        return strip;
    };
    std::vector<WireStrip> strips = {rectangle(1)};
    if (is_box)
        strips.push_back(rectangle(0));
    for (const auto& corner : corners)
        strips.push_back({is_box ? point(corner[0], corner[1], 0) : point(0, 0, 0), point(corner[0], corner[1], 1)});
    const double side = 0.6*std::min(up, right);
    strips.push_back({point(-side, 1.15*up, 1), point(side, 1.15*up, 1), point(0, 1.15*up + 1.2*side, 1), point(-side, 1.15*up, 1)});
    return strips;
}

}  // namespace mujoco_stage
