/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "FitView.h"
#include <algorithm>
#include <cmath>
#include <set>

namespace mujoco_stage
{

namespace
{
constexpr double MARGIN = 1.15;     // around what is seen
constexpr double CLEARANCE = 0.05;  // m, from the camera to the nearest point: a thin object can point to it
constexpr double WALL_GAP = 0.1;    // m, from the camera to a wall
constexpr double MARK_SIZE = 0.15;  // m, around a camera or a light, which have no size

bool hangs_from(const mjModel* m, int body, const int& ancestor)
{
    while (body > ancestor)  // the id of a body is greater than that of its parent
        body = m->body_parentid[body];
    return body == ancestor;
}

/// Adds the corners of a box: its center and its half sizes, in a frame
void add_box(const mjtNum* x, const mjtNum* r, const mjtNum center[3], const mjtNum half[3], FitTarget& target)
{
    for (int corner = 0; corner < 8; corner++)
    {
        std::array<mjtNum, 3> point;
        for (int k = 0; k < 3; k++)
        {
            point[k] = x[k];
            for (int l = 0; l < 3; l++)
                point[k] += r[3*k + l]*(center[l] + ((corner >> l) & 1 ? half[l] : -half[l]));
        }
        target.points.push_back(point);
    }
}

void add_geom(const mjModel* m, const ScenePoses& poses, const int& g, FitTarget& target)
{
    const mjtNum *x = poses.geom_xpos.data() + 3*g, *r = poses.geom_xmat.data() + 9*g;
    if (m->geom_type[g] != mjGEOM_MESH)
    {
        add_box(x, r, m->geom_aabb + 6*g, m->geom_aabb + 6*g + 3, target);
        return;
    }
    // Its vertices: MuJoCo turns the frame of a mesh to its principal axes, where the box around it can be much larger
    const int mesh = m->geom_dataid[g];
    const float* vertex = m->mesh_vert + 3*m->mesh_vertadr[mesh];
    for (int i = 0; i < m->mesh_vertnum[mesh]; i++, vertex += 3)
    {
        std::array<mjtNum, 3> point;
        for (int k = 0; k < 3; k++)
            point[k] = x[k] + r[3*k]*vertex[0] + r[3*k + 1]*vertex[1] + r[3*k + 2]*vertex[2];
        target.points.push_back(point);
    }
}

/// Adds the geometries, and the deformable objects, of the bodies that are wanted
template<typename Wanted>
void add_bodies(const mjModel* m, const ScenePoses& poses, const mjtByte* geomgroup, const Wanted& is_wanted, FitTarget& target)
{
    for (const bool only_seen : {true, false})
    {
        for (int g = 0; g < m->ngeom; g++)
            if (m->geom_type[g] != mjGEOM_PLANE && is_wanted(m->geom_bodyid[g])
                && (!only_seen || geomgroup[std::clamp(m->geom_group[g], 0, mjNGROUP - 1)]))
                add_geom(m, poses, g, target);
        for (int i = 0; i < m->nflexvert; i++)
            if (is_wanted(m->flex_vertbodyid[i]))
            {
                const mjtNum* x = poses.flexvert_xpos.data() + 3*i;
                target.points.push_back({x[0], x[1], x[2]});
            }
        if (!target.points.empty())
            return;
    }
}

/// An environment is seen from the inside, as when it is added in the GUI
void look_inside(const mjModel* m, const ScenePoses& poses, const int& environment, FitTarget& target)
{
    double size = 3;  // the shortest half side of its floor
    for (int g = 0; g < m->ngeom; g++)
        if (m->geom_bodyid[g] == environment && m->geom_type[g] == mjGEOM_PLANE && m->geom_size[3*g] > 0
            && m->geom_size[3*g + 1] > 0)
            size = std::min(m->geom_size[3*g], m->geom_size[3*g + 1]);
    target.interior = 0.87*size;
    mju_copy3(target.center, poses.xpos.data() + 3*environment);
    target.center[2] += 1;
}
}  // namespace

ScenePoses::ScenePoses(const mjModel* m, const mjData* d)
    : geom_xpos(d->geom_xpos, d->geom_xpos + 3*m->ngeom), geom_xmat(d->geom_xmat, d->geom_xmat + 9*m->ngeom),
      flexvert_xpos(d->flexvert_xpos, d->flexvert_xpos + 3*m->nflexvert), site_xpos(d->site_xpos, d->site_xpos + 3*m->nsite),
      site_xmat(d->site_xmat, d->site_xmat + 9*m->nsite), cam_xpos(d->cam_xpos, d->cam_xpos + 3*m->ncam),
      light_xpos(d->light_xpos, d->light_xpos + 3*m->nlight), xpos(d->xpos, d->xpos + 3*m->nbody)
{
}

std::set<int> find_environments(const mjModel* m)
{
    std::set<int> environments;
    for (int i = 0; i < m->nlight; i++)
        if (m->light_type[i] == mjLIGHT_IMAGE && m->light_bodyid[i] > 0)
            environments.insert(m->light_bodyid[i]);
    return environments;
}

bool has_environment(const mjModel* m) { return !find_environments(m).empty(); }

bool find_fit_target(const mjModel* m, const ScenePoses& poses, const mjtObj& type, const int& id, const mjtByte* geomgroup,
                     const HiddenBodies& hidden, FitTarget& target, bool visible_only)
{
    target = FitTarget();
    const std::set<int> environments = find_environments(m);
    const mjtNum zero[3] = {0, 0, 0}, identity[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    const mjtNum mark[3] = {MARK_SIZE, MARK_SIZE, MARK_SIZE};
    switch (type)
    {
    case mjOBJ_BODY:
        if (!visible_only && environments.count(id))
        {
            look_inside(m, poses, id, target);
            return true;
        }
        add_bodies(m, poses, geomgroup, [&](const int& body) {
            return (!visible_only || !is_hidden(hidden, body)) && hangs_from(m, body, id);
        }, target);
        if (visible_only && target.points.empty() && is_hidden(hidden, id))
            return false;
        if (target.points.empty())  // only a frame
            add_box(poses.xpos.data() + 3*id, identity, zero, mark, target);
        break;
    case mjOBJ_GEOM:
        if (m->geom_type[id] != mjGEOM_PLANE)
            add_geom(m, poses, id, target);
        break;
    case mjOBJ_SITE:
    {
        const mjtNum* size = m->site_size + 3*id;
        const double largest = std::max({size[0], size[1], size[2]});
        const bool is_round = m->site_type[id] == mjGEOM_SPHERE;
        const bool is_long = m->site_type[id] == mjGEOM_CAPSULE || m->site_type[id] == mjGEOM_CYLINDER;
        const mjtNum half[3] = {size[0], is_round || is_long ? size[0] : size[1],
                                is_round ? size[0] : is_long ? size[1] + size[0] : size[2]};
        add_box(poses.site_xpos.data() + 3*id, largest > 0 ? poses.site_xmat.data() + 9*id : identity, zero,
                largest > 0 ? half : mark, target);
        break;
    }
    case mjOBJ_CAMERA: add_box(poses.cam_xpos.data() + 3*id, identity, zero, mark, target); break;
    case mjOBJ_LIGHT:  add_box(poses.light_xpos.data() + 3*id, identity, zero, mark, target); break;
    default: break;
    }
    if (target.points.empty())  // the whole scene, also for a floor
    {
        for (const bool with_hidden : {false, true})
            if (target.points.empty())
                add_bodies(m, poses, geomgroup, [&](const int& body) {
                    return (with_hidden || !is_hidden(hidden, body))
                           && std::none_of(environments.begin(), environments.end(),
                                           [&](const int& environment) { return hangs_from(m, body, environment); });
                }, target);
        if (target.points.empty() && !environments.empty())
        {
            look_inside(m, poses, *environments.begin(), target);
            return true;
        }
    }
    if (target.points.empty())
        return false;
    mjtNum low[3], high[3];
    for (int k = 0; k < 3; k++)
    {
        low[k] = high[k] = target.points[0][k];
        for (const auto& point : target.points)
        {
            low[k] = std::min(low[k], point[k]);
            high[k] = std::max(high[k], point[k]);
        }
        target.center[k] = (low[k] + high[k])/2;
    }
    return true;
}

double fit_distance(const std::vector<std::array<mjtNum, 3>>& points, const mjvCamera& camera, const mjtNum lookat[3],
                    const double& fovy, const double& aspect_ratio)
{
    mjvCamera view = camera;  // its angles
    view.type = mjCAMERA_FREE;
    mjtNum position[3], forward[3], up[3], right[3];
    mjv_cameraFrame(position, forward, up, right, nullptr, &view);
    const double tan_y = std::tan(0.5*fovy*mjPI/180), tan_x = tan_y*aspect_ratio;
    double distance = CLEARANCE;
    for (const auto& point : points)
    {
        mjtNum from_center[3];
        mju_sub3(from_center, point.data(), lookat);
        const double needed = MARGIN*std::max(std::abs(mju_dot3(from_center, right))/tan_x,
                                              std::abs(mju_dot3(from_center, up))/tan_y);
        // In perspective, what is nearer to the camera needs it farther
        distance = std::max(distance, camera.orthographic ? needed
                                                          : std::max(needed, CLEARANCE) - mju_dot3(from_center, forward));
    }
    return distance;
}

double stay_inside(const mjModel* m, const ScenePoses& poses, const mjvCamera& camera, const mjtNum lookat[3],
                   const double& distance)
{
    const std::set<int> environments = find_environments(m);
    if (environments.empty())
        return distance;
    mjvCamera view = camera;  // its angles
    view.type = mjCAMERA_FREE;
    mjtNum position[3], backward[3], up[3], right[3];
    mjv_cameraFrame(position, backward, up, right, nullptr, &view);
    mju_scl3(backward, backward, -1);
    double wall = distance + WALL_GAP;
    for (int g = 0; g < m->ngeom; g++)
    {
        // What collides, which is made of simple shapes. A plane is the floor
        if (!environments.count(m->geom_bodyid[g]) || (!m->geom_contype[g] && !m->geom_conaffinity[g])
            || m->geom_type[g] == mjGEOM_PLANE || m->geom_type[g] == mjGEOM_MESH || m->geom_type[g] == mjGEOM_HFIELD
            || m->geom_type[g] == mjGEOM_SDF)
            continue;
        const double hit = mju_rayGeom(poses.geom_xpos.data() + 3*g, poses.geom_xmat.data() + 9*g, m->geom_size + 3*g, lookat,
                                       backward, m->geom_type[g], nullptr);
        if (hit >= 0)
            wall = std::min(wall, hit);
    }
    return wall - WALL_GAP >= 0.5*distance ? wall - WALL_GAP : distance;
}

ViewCamera camera_of_view(const mjvGLCamera& eye, const mjvCamera& view, const double& width, const double& height)
{
    ViewCamera camera{};
    const bool orthographic = view.orthographic && view.type != mjCAMERA_FIXED;
    mjtNum x[3], y[3], z[3], mat[9];
    for (int k = 0; k < 3; k++)
    {
        camera.pos[k] = orthographic ? view.lookat[k] - view.distance*eye.forward[k] : eye.pos[k];
        y[k] = eye.up[k];
        z[k] = -eye.forward[k];
    }
    mju_normalize3(z);
    mju_cross(x, y, z);
    mju_normalize3(x);
    mju_cross(y, z, x);
    for (int k = 0; k < 3; k++)
    {
        mat[3*k] = x[k];
        mat[3*k + 1] = y[k];
        mat[3*k + 2] = z[k];
    }
    mju_mat2Quat(camera.quat, mat);

    const double half_height = 0.5*(eye.frustum_top - eye.frustum_bottom), distance = orthographic ? view.distance : eye.frustum_near;
    camera.fovy = std::clamp(2*std::atan2(half_height, distance)*180/mjPI, 1.0, 170.0);

    constexpr int LONGEST_SIDE = 640;
    const double longest = std::max({width, height, 1.0});
    auto pixels = [&longest](const double& side) { return std::max(16, 2*static_cast<int>(std::lround(0.5*LONGEST_SIDE*side/longest))); };  // even
    camera.width = pixels(width);
    camera.height = pixels(height);
    return camera;
}

}  // namespace mujoco_stage
