/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "Distance.h"
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <stdexcept>

namespace mujoco_stage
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

/// The size of the smallest of two geometries. A plane has none
mjtNum smallest_size(const mjModel* m, const std::array<int, 2>& geoms)
{
    mjtNum size = std::numeric_limits<mjtNum>::infinity();
    for (const int& g : geoms)
        if (m->geom_type[g] != mjGEOM_PLANE)
            size = std::min(size, m->geom_rbound[g]);
    return size;
}

constexpr mjtNum TOLERANCE = 0.02;   // of the distance, relative to the size of the smallest geometry: what is as close as the closest points

/**
 * @brief center_points moves the closest points of two geometries to the middle of all those that are almost as close.
 *
 * One of the geometries is tilted a little to several sides, which gives the corners of that region. Each one weighs less the farther it is
 * without the tilt, down to nothing, so the points move smoothly.
 */
void center_points(const mjModel* m, mjData* d, BodyDistance& closest)
{
    using Eigen::Vector3d;
    using RowMatrix3d = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;
    constexpr int TILTS = 8;
    constexpr double TILT = 0.06;  // in radians. The corners that it gives without being almost as close have no weight
    constexpr double GAP = 0.1;    // relative to the size

    for (const int& g : closest.geoms)
        if (m->geom_type[g] == mjGEOM_SPHERE || m->geom_type[g] == mjGEOM_ELLIPSOID)
            return;  // they have only one closest point
    const double size = smallest_size(m, closest.geoms), tolerance = TOLERANCE * size;
    if (closest.distance < -GAP * size)
        return;  // what is inside is not so clear
    // The one that is moved: the smallest one, never a plane
    const int moved = m->geom_type[closest.geoms[0]] != mjGEOM_PLANE && m->geom_rbound[closest.geoms[0]] == size ? 0 : 1;
    const double side = moved == 0 ? 1 : -1;
    const int g = closest.geoms[moved];
    Eigen::Map<Vector3d> position(d->geom_xpos + 3 * g);
    Eigen::Map<RowMatrix3d> rotation(d->geom_xmat + 9 * g);
    const Vector3d real_position = position;
    const RowMatrix3d real_rotation = rotation;
    const Eigen::Map<const Vector3d> first(closest.points[0].data()), second(closest.points[1].data());
    const Eigen::Map<const Vector3d> other_position(d->geom_xpos + 3 * closest.geoms[1 - moved]);

    // From the first one to the second one. If they touch each other, that of the points when they are apart
    Vector3d normal;
    mjtNum points[6];
    const Eigen::Map<const Vector3d> a(points), b(points + 3);
    if (std::abs(closest.distance) > 1e-3 * size)
        normal = (second - first) / closest.distance;
    else
    {
        // The more it goes along the normal, the farther they are: away from the center of the other one, or along the axes of any of them
        const Eigen::Map<const RowMatrix3d> other_rotation(d->geom_xmat + 9 * closest.geoms[1 - moved]);
        double farthest = 1e-3 * size;
        for (int i = 0; i < 13; i++)
        {
            Vector3d axis = (real_position - other_position).normalized();
            if (i < 12)
                axis = (i % 2 ? -1 : 1) * (i < 6 ? Vector3d(other_rotation.col(i / 2)) : Vector3d(real_rotation.col(i / 2 - 3)));
            position = real_position + GAP * size * axis;
            const double distance = mj_geomDistance(m, d, closest.geoms[0], closest.geoms[1], MAX_DISTANCE, points);
            if (distance <= farthest || distance >= MAX_DISTANCE)
                continue;
            farthest = distance;
            normal = (b - a) / distance;
        }
        position = real_position;
        if (farthest <= 1e-3 * size)
            return;
    }
    normal.normalize();

    // The closest points are the same if it goes nearer or farther along the normal
    const Vector3d pivot = moved == 0 ? first : second;
    const Vector3d shift = side * (closest.distance - GAP * size) * normal;
    const Vector3d u = normal.unitOrthogonal(), v = normal.cross(u);
    struct Corner { Vector3d points[2]; double weight; };
    std::array<Corner, TILTS> corners;
    int count = 0;
    for (int i = 0; i < TILTS; i++)
    {
        const double angle = 2 * std::numbers::pi * i / TILTS + 0.2;  // not along the edges, which would give any of their points
        const Eigen::AngleAxisd tilt(TILT, std::cos(angle) * u + std::sin(angle) * v);
        position = pivot + tilt * (real_position - pivot) + shift;
        rotation = tilt.toRotationMatrix() * real_rotation;
        const double distance = mj_geomDistance(m, d, closest.geoms[0], closest.geoms[1], MAX_DISTANCE, points);
        if (distance >= MAX_DISTANCE)
            continue;
        // Where they are without the tilt
        Vector3d real[2] = {a, b};
        real[moved] = pivot + tilt.inverse() * (real[moved] - pivot - shift);
        const double weight = 1 - ((real[1] - real[0]).dot(normal) - closest.distance) / tolerance;
        if (weight <= 0)
            continue;
        corners[count++] = {{real[0], real[1]}, weight};
    }
    position = real_position;
    rotation = real_rotation;

    // Their mean. Several tilts can give the same corner, which counts as one
    Vector3d sum[2] = {Vector3d::Zero(), Vector3d::Zero()};
    double weights = 0;
    for (int i = 0; i < count; i++)
    {
        double same = 0;
        for (int j = 0; j < count; j++)
            same += corners[j].weight * std::max(0.0, 1 - (corners[i].points[0] - corners[j].points[0]).norm() / (0.2 * size));
        const double weight = corners[i].weight * corners[i].weight / same;
        for (int k = 0; k < 2; k++)
            sum[k] += weight * corners[i].points[k];
        weights += weight;
    }
    if (weights < 1e-3)
        return;
    for (int k = 0; k < 2; k++)
        Eigen::Map<Vector3d>(closest.points[k].data()) = sum[k] / weights;
}
}  // namespace

std::vector<int> distance_geoms(const mjModel* m, const int& body, const bool& with_attached, const bool& only_seen)
{
    std::vector<int> geoms;
    // MuJoCo stores the geometries of a single body consecutively.
    const int first = with_attached ? 0 : m->body_geomadr[body];
    const int end = with_attached ? m->ngeom : first + m->body_geomnum[body];
    for (int i = first; i < end; i++)
        if ((only_seen || m->geom_contype[i] || m->geom_conaffinity[i])
            && (!with_attached || is_attached_to(m, m->geom_bodyid[i], body)))
            geoms.push_back(i);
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
    pairs.reserve(geoms.size() * other_geoms.size());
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
        closest.geoms = {pair.a, pair.b};
        mju_copy3(closest.points[0].data(), points);
        mju_copy3(closest.points[1].data(), points + 3);
    }
    return closest;
}

BodyDistance find_steady_distance(const mjModel* m, mjData* d, const std::vector<int>& geoms,
                                  const std::vector<int>& other_geoms, std::array<int, 2>& last)
{
    BodyDistance closest = find_distance(m, d, geoms, other_geoms);
    auto has = [](const std::vector<int>& list, const int& g) { return std::find(list.begin(), list.end(), g) != list.end(); };
    if (last != closest.geoms && has(geoms, last[0]) && has(other_geoms, last[1]))
    {
        mjtNum points[6];
        const mjtNum limit = closest.distance + TOLERANCE * smallest_size(m, last);
        if (geom_distance(m, d, last[0], last[1], limit, points) < limit)
        {
            const mjtNum distance = closest.distance;
            closest = {mju_dist3(points, points + 3) * (distance < 0 ? -1 : 1), {m->geom_bodyid[last[0]], m->geom_bodyid[last[1]]}, {}, last};
            mju_copy3(closest.points[0].data(), points);
            mju_copy3(closest.points[1].data(), points + 3);
            center_points(m, d, closest);
            closest.distance = distance;
            return closest;
        }
    }
    last = closest.geoms;
    center_points(m, d, closest);
    return closest;
}

}  // namespace mujoco_stage
