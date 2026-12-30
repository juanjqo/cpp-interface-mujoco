/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the lines of Simulator::VIEW_OPTION::WORLD_AXES.

#pragma once
#include "mujoco/mujoco.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace mujoco_stage
{

/// A piece of an axis of the world
struct AxisSegment
{
    std::array<float, 6> points;  // x, y, z of both ends
    float opacity;
};

/**
 * @brief haze_distance returns the horizontal distance from the camera at which the sky and the haze of MuJoCo begin to hide what is
 *        behind them. They are a cylinder and a cone around the camera (mjr_render()).
 */
inline double haze_distance(const mjvGLCamera& camera, const double& haze) { return 0.7*camera.frustum_far*(1 - haze); }

/**
 * @brief world_axis returns the part of the X axis or of the Y axis of the world that is in front of a camera, to draw it as lines.
 *
 * They vanish from a distance to the horizon. They are nearer to the camera than the axis, along the ray of each point: they are seen
 * at the same place of the image, but a floor at z = 0 does not hide them, nor the haze what is beyond that distance.
 *
 * @param camera Of the scene (see mjv_averageCamera()).
 * @param axis 0 (X) or 1 (Y).
 * @param distance From where they vanish, horizontally from the camera, in meters. See haze_distance().
 * @return Nothing if the whole axis is behind the camera, or too far.
 */
inline std::vector<AxisSegment> world_axis(const mjvGLCamera& camera, const int& axis, const double& distance)
{
    constexpr int STEPS = 20;  // until it vanishes: of the same size in the image, since the floor is
    double depth_of_origin = 0;       // along the view
    for (int k = 0; k < 3; k++)
        depth_of_origin -= static_cast<double>(camera.forward[k])*camera.pos[k];
    // The point s of the axis has the depth depth_of_origin + slope*s, and it is at hypot(s - along, across) from the camera
    const double slope = camera.forward[axis], along = camera.pos[axis], across = camera.pos[1 - axis];
    std::vector<double> radii;
    for (int step = 0; step < STEPS; step++)
        radii.push_back(distance*STEPS/(STEPS - step));
    for (int step = 1; step < 8; step++)
        radii.push_back(distance/(1 << step));
    std::vector<double> ends;
    for (const double& radius : radii)
    {
        if (radius <= std::abs(across))
            continue;
        const double half = std::sqrt(radius*radius - across*across);
        ends.push_back(along - half);
        ends.push_back(along + half);
    }
    if (std::abs(slope) > 1e-9)  // what is behind the camera is cut
        for (double& s : ends)
        {
            const double limit = (camera.frustum_near - depth_of_origin)/slope;
            s = slope > 0 ? std::max(s, limit) : std::min(s, limit);
        }
    else if (depth_of_origin < camera.frustum_near)
        return {};
    std::sort(ends.begin(), ends.end());

    // How much nearer it is, as a fraction of the distance: a line is some pixels wide, and the floor below it is nearer in the lower
    // ones, the more so the lower the view is
    auto nearer = [&](const double& s) {
        const double height = std::max(1e-6, std::abs(static_cast<double>(camera.pos[2])));
        return std::clamp(0.002*std::hypot(s - along, across)/height, 0.001, 0.01);
    };
    auto opacity = [&](const double& s) { return std::min(1.0, distance/std::max(1e-9, std::hypot(s - along, across))); };
    std::vector<AxisSegment> segments;
    for (std::size_t i = 0; i + 1 < ends.size(); i++)
    {
        if (ends[i + 1] - ends[i] < 1e-6*distance)
            continue;
        AxisSegment segment{};
        segment.opacity = static_cast<float>((opacity(ends[i]) + opacity(ends[i + 1]))/2);
        const bool far_away = segment.opacity < 0.9999f;
        for (int end = 0; end < 2; end++)
        {
            const double s = ends[i + end];
            const double fraction = far_away ? 1 - 0.98*opacity(s) : nearer(s);
            for (int k = 0; k < 3; k++)
            {
                const double p = k == axis ? s : 0;
                segment.points[3*end + k] = static_cast<float>(camera.orthographic
                                                                   ? p - nearer(s)*(depth_of_origin + slope*s)*camera.forward[k]
                                                                   : p + fraction*(camera.pos[k] - p));
            }
        }
        segments.push_back(segment);
    }
    return segments;
}

}  // namespace mujoco_stage
