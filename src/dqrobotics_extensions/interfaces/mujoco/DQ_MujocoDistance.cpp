/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

#include "DQ_MujocoDistance.h"
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>

namespace DQ_robotics_extensions
{

namespace
{
constexpr mjtNum MAX_DISTANCE = 1e6;  // in meters; MuJoCo needs a finite one

/// A distance that is never longer than the real one, from the spheres (or the plane) that contain the geometries
mjtNum lower_bound(const mjModel* m, const mjData* d, const int& a, const int& b)
{
    mjtNum v[3];
    mju_sub3(v, d->geom_xpos + 3 * b, d->geom_xpos + 3 * a);
    auto above_plane = [&](const int& plane, const int& other, const mjtNum& sign) {
        const mjtNum* R = d->geom_xmat + 9 * plane;
        return sign * (v[0] * R[2] + v[1] * R[5] + v[2] * R[8]) - m->geom_rbound[other];
    };
    if (m->geom_type[a] == mjGEOM_PLANE)
        return above_plane(a, b, 1);
    if (m->geom_type[b] == mjGEOM_PLANE)
        return above_plane(b, a, -1);
    return mju_norm3(v) - m->geom_rbound[a] - m->geom_rbound[b];
}

/**
 * @brief The distance between a capsule and a box if the axis of the capsule goes into the box, or nothing.
 *        In that case, the depth of MuJoCo is too small, or even positive if the axis crosses the whole box.
 * @param points The points of the capsule and of the box.
 */
std::optional<mjtNum> capsule_inside_box(const mjModel* m, const mjData* d, const int& capsule, const int& box,
                                         mjtNum points[6])
{
    using Eigen::Vector3d;
    using RowMatrix3d = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;
    const Eigen::Map<const RowMatrix3d> R(d->geom_xmat + 9 * box), R_capsule(d->geom_xmat + 9 * capsule);
    const Eigen::Map<const Vector3d> x(d->geom_xpos + 3 * box), x_capsule(d->geom_xpos + 3 * capsule);
    const Eigen::Map<const Vector3d> half(m->geom_size + 3 * box);
    const double radius = m->geom_size[3 * capsule];
    // In the frame of the box, the axis is center + u*axis, with u between -1 and 1
    const Vector3d center = R.transpose() * (x_capsule - x);
    const Vector3d axis = R.transpose() * R_capsule.col(2) * m->geom_size[3 * capsule + 1];

    double u_min = -1, u_max = 1;  // the part of the axis inside the box
    for (int i = 0; i < 3; i++)
    {
        if (std::abs(axis[i]) < 1e-12)
        {
            if (std::abs(center[i]) > half[i])
                return std::nullopt;
            continue;
        }
        const double u1 = (-half[i] - center[i]) / axis[i], u2 = (half[i] - center[i]) / axis[i];
        u_min = std::max(u_min, std::min(u1, u2));
        u_max = std::min(u_max, std::max(u1, u2));
    }
    if (u_min > u_max)
        return std::nullopt;

    // The shortest way out is perpendicular to a face of the box, or to an edge and the axis
    double depth = std::numeric_limits<double>::infinity();
    Vector3d normal = Vector3d::Zero();
    int best = 0;
    for (int i = 0; i < 6; i++)
    {
        Vector3d n = Vector3d::Unit(i % 3);
        if (i >= 3)
        {
            n = axis.cross(n);
            if (n.norm() < 1e-9 * (axis.norm() + 1))
                continue;  // parallel
            n.normalize();
        }
        if (n.dot(center) < 0)
            n = -n;
        const double way_out = half.dot(n.cwiseAbs()) + std::abs(axis.dot(n)) - center.dot(n);
        if (way_out < depth - 1e-12)
        {
            depth = way_out;
            normal = n;
            best = i;
        }
    }

    double u;  // the deepest point of the axis
    if (best < 3)
        u = std::abs(axis.dot(normal)) < 1e-9 ? (u_min + u_max) / 2 : (axis.dot(normal) > 0 ? -1 : 1);
    else
    {
        // The closest one to the edge of the box in that direction
        const int k = best - 3;
        Vector3d edge = half.cwiseProduct(normal.unaryExpr([](double c) { return c < 0 ? -1.0 : 1.0; }));
        edge[k] = 0;
        Vector3d v = edge - center, a = axis;
        v[k] = 0;
        a[k] = 0;
        u = std::clamp(v.dot(a) / a.squaredNorm(), -1.0, 1.0);
    }
    const Vector3d deepest = center + u * axis;
    Eigen::Map<Vector3d>(points, 3) = x + R * (deepest - radius * normal);
    Eigen::Map<Vector3d>(points + 3, 3) = x + R * (deepest + depth * normal);
    return -(depth + radius);
}

/// mj_geomDistance() with the exact depth of a capsule inside a box
mjtNum geom_distance(const mjModel* m, mjData* d, const int& a, const int& b, const mjtNum& max_distance,
                     mjtNum points[6])
{
    const int type_a = m->geom_type[a], type_b = m->geom_type[b];
    if (type_a == mjGEOM_CAPSULE && type_b == mjGEOM_BOX)
        if (const auto distance = capsule_inside_box(m, d, a, b, points))
            return *distance;
    if (type_a == mjGEOM_BOX && type_b == mjGEOM_CAPSULE)
        if (const auto distance = capsule_inside_box(m, d, b, a, points))
        {
            std::swap_ranges(points, points + 3, points + 3);
            return *distance;
        }
    return mj_geomDistance(m, d, a, b, max_distance, points);
}
}  // namespace

std::vector<int> distance_geoms(const mjModel* m, const int& body, const bool& with_attached)
{
    std::vector<int> geoms;
    for (int i = 0; i < m->ngeom; i++)
    {
        const int b = m->geom_bodyid[i];
        if ((m->geom_contype[i] || m->geom_conaffinity[i])
            && (with_attached ? is_attached_to(m, b, body) : b == body))
            geoms.push_back(i);
    }
    return geoms;
}

void update_geom_poses(const mjModel* m, mjData* d, const std::vector<int>& geoms)
{
    for (const int& i : geoms)
    {
        const int body = m->geom_bodyid[i];
        mjtNum* position = d->geom_xpos + 3 * i;
        mju_rotVecQuat(position, m->geom_pos + 3 * i, d->xquat + 4 * body);
        mju_addTo3(position, d->xpos + 3 * body);
        mjtNum rotation[4];
        mju_mulQuat(rotation, d->xquat + 4 * body, m->geom_quat + 4 * i);
        mju_quat2Mat(d->geom_xmat + 9 * i, rotation);
    }
}

BodyDistance find_distance(const mjModel* m, mjData* d, const std::vector<int>& geoms,
                           const std::vector<int>& other_geoms)
{
    struct Pair
    {
        mjtNum lower_bound;
        int a, b;
    };
    std::vector<Pair> pairs;
    for (const int& a : geoms)
        for (const int& b : other_geoms)
        {
            // MuJoCo only looks for some of the contacts of these ones, which may not be the closest
            for (const int& geom : {a, b})
                if (m->geom_type[geom] == mjGEOM_HFIELD || m->geom_type[geom] == mjGEOM_SDF)
                    throw std::runtime_error("The distance to a height field or an SDF is not supported.");
            if (m->geom_type[a] != mjGEOM_PLANE || m->geom_type[b] != mjGEOM_PLANE)
                pairs.push_back({lower_bound(m, d, a, b), a, b});
        }
    if (pairs.empty())
        throw std::runtime_error("There is no distance between planes.");

    // The most promising ones first, to skip most of the others
    std::sort(pairs.begin(), pairs.end(), [](const Pair& p, const Pair& q) { return p.lower_bound < q.lower_bound; });
    BodyDistance closest{MAX_DISTANCE, {0, 0}, {}};
    for (const Pair& pair : pairs)
    {
        if (pair.lower_bound > closest.distance)
            break;
        mjtNum points[6];
        const mjtNum distance = geom_distance(m, d, pair.a, pair.b, closest.distance, points);
        if (distance >= closest.distance)
            continue;
        closest.distance = distance;
        closest.bodies = {m->geom_bodyid[pair.a], m->geom_bodyid[pair.b]};
        mju_copy3(closest.points[0].data(), points);
        mju_copy3(closest.points[1].data(), points + 3);
    }
    return closest;
}

}  // namespace DQ_robotics_extensions
