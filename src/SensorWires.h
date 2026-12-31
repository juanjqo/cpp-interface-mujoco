/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): how the sensors on the sites of the model are drawn (Simulator::VIEW_OPTION::SENSORS).

#pragma once
#include "CameraWires.h"

#include <set>

namespace mujoco_stage
{

/// What a site measures, as it is drawn. A site can have several sensors, e.g., those of an IMU
enum class SensorKind { IMU, FORCE_TORQUE, TOUCH, RANGEFINDER, OTHER };

/// The kinds of the sensors of each site, empty if it has none. OTHER is only for the sites that have nothing else
inline std::vector<std::set<SensorKind>> sensor_kinds(const mjModel* m)
{
    std::vector<std::set<SensorKind>> kinds(static_cast<std::size_t>(m->nsite));
    for (int s = 0; s < m->nsensor; s++)
    {
        const int site = m->sensor_objid[s];
        if (m->sensor_objtype[s] != mjOBJ_SITE || site < 0 || site >= m->nsite)
            continue;
        SensorKind kind = SensorKind::OTHER;
        switch (m->sensor_type[s])
        {
        case mjSENS_ACCELEROMETER:
        case mjSENS_GYRO:
        case mjSENS_VELOCIMETER:
        case mjSENS_MAGNETOMETER: kind = SensorKind::IMU; break;
        case mjSENS_FORCE:
        case mjSENS_TORQUE:       kind = SensorKind::FORCE_TORQUE; break;
        case mjSENS_TOUCH:        kind = SensorKind::TOUCH; break;
        case mjSENS_RANGEFINDER:  kind = SensorKind::RANGEFINDER; break;
        default:                  break;
        }
        kinds[static_cast<std::size_t>(site)].insert(kind);
    }
    for (std::set<SensorKind>& of_site : kinds)
        if (of_site.size() > 1)
            of_site.erase(SensorKind::OTHER);
    return kinds;
}

/**
 * @brief sensor_wires returns the lines of a sensor. An IMU is a chip with its pins, and a force-torque sensor, a flange with an arrow along
 *        the z axis of the site. A rangefinder has waves towards where it measures, a touch sensor is a target, and any other one, a
 *        crosshair: the last two always face the view.
 * @param pos, mat The pose of the site in the world, as in mjData.
 * @param eye That of the view (see mjv_averageCamera()).
 * @return Nothing if the sensor is behind the view, or in the same place.
 */
inline std::vector<WireStrip> sensor_wires(const SensorKind& kind, const mjtNum pos[3], const mjtNum mat[9], const mjvGLCamera& eye)
{
    constexpr double SCALE = 1.3;  // they are seen among the axes of the sites
    const double length = SCALE*wire_length(pos, eye);
    if (length <= 0)
        return {};
    using Axis = std::array<mjtNum, 3>;
    const Axis x = {mat[0], mat[3], mat[6]}, y = {mat[1], mat[4], mat[7]}, z = {mat[2], mat[5], mat[8]};
    const mjtNum forward[3] = {eye.forward[0], eye.forward[1], eye.forward[2]};
    const Axis up = {eye.up[0], eye.up[1], eye.up[2]};
    Axis right;
    mju_cross(right.data(), forward, up.data());
    mju_normalize3(right.data());

    auto point = [&](const Axis& u, const double& a, const Axis& v, const double& b, const double& along_z = 0) {
        std::array<mjtNum, 3> p{};
        for (int k = 0; k < 3; k++)
            p[k] = pos[k] + length*(a*u[k] + b*v[k] + along_z*z[k]);
        return p;
    };
    // Around a point of the plane of u and v
    auto circle = [&](const Axis& u, const Axis& v, const double& radius, const double& height = 0, const double& a = 0, const double& b = 0) {
        constexpr int SIDES = 24;
        WireStrip strip;
        for (int i = 0; i <= SIDES; i++)
            strip.push_back(point(u, a + radius*std::cos(2*mjPI*(i % SIDES)/SIDES), v, b + radius*std::sin(2*mjPI*(i % SIDES)/SIDES), height));
        return strip;
    };

    std::vector<WireStrip> strips;
    switch (kind)
    {
    case SensorKind::IMU:
    {
        constexpr double SIDE = 0.26, HEIGHT = 0.07, PIN = 0.38;
        const double corners[4][2] = {{-SIDE, -SIDE}, {SIDE, -SIDE}, {SIDE, SIDE}, {-SIDE, SIDE}};
        for (const double& height : {-HEIGHT, HEIGHT})
        {
            WireStrip& strip = strips.emplace_back();
            for (int i = 0; i <= 4; i++)
                strip.push_back(point(x, corners[i % 4][0], y, corners[i % 4][1], height));
        }
        for (const auto& corner : corners)
            strips.push_back({point(x, corner[0], y, corner[1], -HEIGHT), point(x, corner[0], y, corner[1], HEIGHT)});
        for (const double& side : {-1.0, 1.0})
            for (const double& along : {-0.16, 0.0, 0.16})
                strips.push_back({point(x, side*SIDE, y, along), point(x, side*PIN, y, along)});
        strips.push_back(circle(x, y, 0.05, HEIGHT, -0.15, 0.15));  // the mark of its first pin
        break;
    }
    case SensorKind::FORCE_TORQUE:
    {
        constexpr double RADIUS = 0.28, HEIGHT = 0.08, TIP = 0.6;
        for (const double& height : {-HEIGHT, HEIGHT})
            strips.push_back(circle(x, y, RADIUS, height));
        for (int i = 0; i < 4; i++)
        {
            const double a = RADIUS*std::cos(0.5*mjPI*i), b = RADIUS*std::sin(0.5*mjPI*i);
            strips.push_back({point(x, a, y, b, -HEIGHT), point(x, a, y, b, HEIGHT)});
        }
        strips.push_back({point(x, 0, y, 0), point(x, 0, y, 0, TIP)});
        for (const Axis& u : {x, y})
            strips.push_back({point(u, -0.08, u, 0, TIP - 0.14), point(u, 0, u, 0, TIP), point(u, 0.08, u, 0, TIP - 0.14)});
        break;
    }
    case SensorKind::TOUCH:
        for (const double& radius : {0.07, 0.18, 0.29})
            strips.push_back(circle(right, up, radius));
        break;
    case SensorKind::RANGEFINDER:
    {
        // The waves are in the plane of the ray that is seen best
        Axis side;
        mju_cross(side.data(), z.data(), forward);
        if (mju_normalize3(side.data()) < 1e-6)
            side = x;
        strips.push_back(circle(x, y, 0.09));
        for (const double& radius : {0.2, 0.36, 0.52})
        {
            constexpr int PARTS = 12;
            WireStrip& strip = strips.emplace_back();
            for (int i = 0; i <= PARTS; i++)
            {
                const double angle = (2.0*i/PARTS - 1)*0.2*mjPI;
                strip.push_back(point(side, radius*std::sin(angle), side, 0, radius*std::cos(angle)));
            }
        }
        break;
    }
    case SensorKind::OTHER:
        strips.push_back(circle(right, up, 0.15));
        for (int i = 0; i < 4; i++)
        {
            const double c = std::cos(0.5*mjPI*i), s = std::sin(0.5*mjPI*i);
            strips.push_back({point(right, 0.08*c, up, 0.08*s), point(right, 0.26*c, up, 0.26*s)});
        }
        break;
    }
    return strips;
}

}  // namespace mujoco_stage
