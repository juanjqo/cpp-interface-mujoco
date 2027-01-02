/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#pragma once
#include "mujoco_stage/Simulator.h"
#include "mujoco/mujoco.h"
#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <vector>

namespace mujoco_stage
{

struct RobotSize
{
    int root;
    double mean;
};

/// As for MuJoCo's meansize, but keep a mean for each robot too. Only called when the model changes.
/// The scene mean uses the robots, or the free objects if there are no robots.
inline double moving_body_sizes(const mjModel* m, const std::set<int>& environments, std::vector<RobotSize>& robots)
{
    std::vector<bool> is_robot(m->nbody, false), is_free(m->nbody, false);  // by the root of the tree
    for (int j = 0; j < m->njnt; j++)
        (m->jnt_type[j] != mjJNT_FREE ? is_robot : is_free)[m->body_rootid[m->jnt_bodyid[j]]] = true;

    // The distances from the center of mass of each body to its joints, to those of its children, and to the far side of
    // its geoms, in the frame of the body
    std::vector<double> sizes(m->nbody, 1e-5);
    auto reach = [&](const int& body, const mjtNum* point, const double& radius) {
        sizes[body] = std::max<double>(sizes[body], mju_dist3(m->body_ipos + 3 * body, point) + radius);
    };
    for (int j = 0; j < m->njnt; j++)
    {
        const int body = m->jnt_bodyid[j];
        if (m->jnt_type[j] == mjJNT_FREE)
            continue;
        reach(body, m->jnt_pos + 3 * j, 0);
        mjtNum in_parent[3];
        mju_rotVecQuat(in_parent, m->jnt_pos + 3 * j, m->body_quat + 4 * body);
        mju_addTo3(in_parent, m->body_pos + 3 * body);
        reach(m->body_parentid[body], in_parent, 0);
    }
    for (int g = 0; g < m->ngeom; g++)
        if (m->geom_rbound[g] > 0)
            reach(m->geom_bodyid[g], m->geom_pos + 3 * g, m->geom_rbound[g]);

    robots.clear();
    std::vector<double> sums(m->nbody, 0);
    std::vector<int> counts(m->nbody, 0);
    double total = 0, free_total = 0;
    int count = 0, free_count = 0;
    for (int b = 1; b < m->nbody; b++)
    {
        if (environments.count(b))
            continue;
        const int root = m->body_rootid[b];
        if (is_robot[root])
        {
            sums[root] += sizes[b];
            counts[root]++;
            total += sizes[b];
            count++;
        }
        else if (is_free[root])
        {
            free_total += sizes[b];
            free_count++;
        }
    }
    for (int root = 1; root < m->nbody; root++)
        if (is_robot[root])
            robots.push_back({root, counts[root] ? sums[root] / counts[root] : 0});
    return count ? total / count : free_count ? free_total / free_count : 0;
}

inline Simulator::MarkerSize marker_size(Simulator::MARKER_SIZE_MODE mode, double value, const std::string& method)
{
    using Mode = Simulator::MARKER_SIZE_MODE;
    if (mode != Mode::MODEL && mode != Mode::AUTO && mode != Mode::MANUAL)
        throw std::invalid_argument(method + ". Choose MODEL, AUTO or MANUAL.");
    if (!std::isfinite(value) || value <= 0)
        throw std::invalid_argument(method + ". The scale or radius must be finite and positive.");
    return {mode, value};
}

/// The disc uses its own reference even when the sphere has a fixed radius.
inline double marker_radius(const Simulator::MarkerSize& size, double mean, const mjModel* m, double fraction)
{
    using Mode = Simulator::MARKER_SIZE_MODE;
    if (size.mode == Mode::MANUAL)
        return size.value;
    const double length = size.mode == Mode::AUTO && mean > 0 ? mean : m->stat.meansize;
    return length * m->vis.scale.com * fraction * size.value;
}

}  // namespace mujoco_stage
