/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "MoveGuide.h"
#include "VerticalRange.h"

namespace mujoco_stage
{

namespace
{
bool collides(const mjModel* m, const int& g) { return m->geom_contype[g] != 0 || m->geom_conaffinity[g] != 0; }

/// The bodies that move with a body: itself and those that it carries
std::vector<char> carried_bodies(const mjModel* m, const int& body)
{
    std::vector<char> carried(static_cast<std::size_t>(m->nbody), 0);
    carried[static_cast<std::size_t>(body)] = 1;
    for (int b = body + 1; b < m->nbody; b++)  // a body is always after its parent
        carried[static_cast<std::size_t>(b)] = carried[static_cast<std::size_t>(m->body_parentid[b])];
    return carried;
}

/// Adds the height of a geometry to a range, without reading the vertices of a mesh that cannot change it
void add_geometry(const mjModel* m, const mjData* d, const int& g, mjtNum& low, mjtNum& high)
{
    const mjtNum *pos = d->geom_xpos + 3*g, *mat = d->geom_xmat + 9*g;
    if (m->geom_type[g] == mjGEOM_MESH)
    {
        const mjtNum *box = m->geom_aabb + 6*g, *up = mat + 6;  // center and half sizes
        const mjtNum center = pos[2] + mju_dot3(up, box);
        const mjtNum half = std::abs(up[0])*box[3] + std::abs(up[1])*box[4] + std::abs(up[2])*box[5];
        if (center - half >= low && center + half <= high)
            return;
    }
    const auto [lowest, highest] = vertical_range(m, g, pos, mat);
    low = std::min(low, lowest);
    high = std::max(high, highest);
}

/// The distance to a geometry below a point, or -1. That of a surface that is seen from the inside of the geometry does not count
double distance_below(const mjModel* m, const mjData* d, const int& g, const mjtNum point[3], mjtNum normal[3])
{
    const mjtNum down[3] = {0, 0, -1};
    double distance = -1;
    switch (m->geom_type[g])
    {
    case mjGEOM_MESH:
        distance = mj_rayMesh(m, d, g, point, down, normal);
        break;
    case mjGEOM_HFIELD:
        distance = mj_rayHfield(m, d, g, point, down, normal);
        break;
    case mjGEOM_PLANE:
    case mjGEOM_SPHERE:
    case mjGEOM_CAPSULE:
    case mjGEOM_ELLIPSOID:
    case mjGEOM_CYLINDER:
    case mjGEOM_BOX:
        distance = mju_rayGeom(d->geom_xpos + 3*g, d->geom_xmat + 9*g, m->geom_size + 3*g, point, down, m->geom_type[g], normal);
        break;
    default:
        break;
    }
    return distance >= 0 && normal[2] > 0 ? distance : -1;
}
}  // namespace

bool find_move_guide(const mjModel* m, const mjData* d, const MovedElement& element, const double& floor_height,
                     const std::function<bool(const int& body)>& is_hidden, MoveGuide& guide)
{
    const int id = element.id;
    const int count = element.type == mjOBJ_BODY     ? m->nbody
                      : element.type == mjOBJ_SITE   ? m->nsite
                      : element.type == mjOBJ_CAMERA ? m->ncam
                      : element.type == mjOBJ_LIGHT  ? m->nlight
                      : element.type == mjOBJ_JOINT  ? m->njnt
                      : element.type == mjOBJ_GEOM   ? m->ngeom
                                                     : 0;
    if (id < 0 || id >= count)
        return false;
    mju_copy3(guide.point, element.type == mjOBJ_BODY     ? d->xpos + 3*id
                           : element.type == mjOBJ_SITE   ? d->site_xpos + 3*id
                           : element.type == mjOBJ_CAMERA ? d->cam_xpos + 3*id
                           : element.type == mjOBJ_LIGHT  ? d->light_xpos + 3*id
                                                          : element.pos);

    // How high it is. The geometries that move with it are not below it
    std::vector<char> own(static_cast<std::size_t>(m->ngeom), 0);
    mjtNum low = std::numeric_limits<mjtNum>::max(), high = std::numeric_limits<mjtNum>::lowest();
    if (element.type == mjOBJ_BODY)
    {
        const std::vector<char> carried = carried_bodies(m, id);
        bool any_collides = false;
        for (int g = 0; g < m->ngeom; g++)
            if (carried[static_cast<std::size_t>(m->geom_bodyid[g])])
            {
                own[static_cast<std::size_t>(g)] = 1;
                any_collides |= collides(m, g);
            }
        for (int g = 0; g < m->ngeom; g++)
            if (own[static_cast<std::size_t>(g)] && m->geom_type[g] != mjGEOM_PLANE && (collides(m, g) || !any_collides))
                add_geometry(m, d, g, low, high);
    }
    else if (element.type == mjOBJ_GEOM)
    {
        own[static_cast<std::size_t>(id)] = 1;
        if (m->geom_type[id] != mjGEOM_PLANE)
        {
            add_geometry(m, d, id, low, high);
            low += element.shift[2];
            high += element.shift[2];
        }
    }
    if (low > high)
        low = high = guide.point[2];

    // From its middle, if its origin is lower: an origin at the base of an object can be slightly below the surface where it rests
    constexpr double MARGIN = 1e-3;  // m, the same for what has no size
    const mjtNum start[3] = {guide.point[0], guide.point[1], std::max(guide.point[2], (low + high)/2) + MARGIN};
    double nearest = -1;
    mju_copy3(guide.ground, guide.point);
    guide.normal[0] = guide.normal[1] = 0;
    guide.normal[2] = 1;
    auto is_surface = [&](const int& g) {
        return !own[static_cast<std::size_t>(g)] && collides(m, g) && !is_hidden(m->geom_bodyid[g]);
    };
    for (int g = 0; g < m->ngeom; g++)
    {
        mjtNum normal[3] = {0, 0, 1};
        if (!is_surface(g))
            continue;
        const double distance = distance_below(m, d, g, start, normal);
        if (distance >= 0 && (nearest < 0 || distance < nearest))
        {
            nearest = distance;
            mju_copy3(guide.normal, normal);
        }
    }
    if (nearest >= 0)
        guide.ground[2] = start[2] - nearest;
    else
    {
        // Nothing is below: it is under the floor of the model, or beside it, or there is none. The contacts of a plane have no end
        guide.ground[2] = floor_height;
        bool has_plane = false;
        for (int g = 0; g < m->ngeom; g++)
        {
            const mjtNum *pos = d->geom_xpos + 3*g, *mat = d->geom_xmat + 9*g;
            if (m->geom_type[g] != mjGEOM_PLANE || !is_surface(g) || mat[8] < 0.1)  // not a wall
                continue;
            const mjtNum height = pos[2] - (mat[2]*(start[0] - pos[0]) + mat[5]*(start[1] - pos[1]))/mat[8];
            if (has_plane && std::abs(height - start[2]) >= std::abs(guide.ground[2] - start[2]))
                continue;
            has_plane = true;
            guide.ground[2] = height;
            for (int k = 0; k < 3; k++)
                guide.normal[k] = mat[3*k + 2];
        }
    }
    mju_normalize3(guide.normal);
    guide.height = low - guide.ground[2];
    return true;
}

std::vector<WireStrip> move_guide_wires(const MoveGuide& guide, const mjvGLCamera& eye)
{
    constexpr double DASH = 0.011, RADIUS = 0.016;  // fractions of the height of the view
    constexpr int MAX_DASHES = 200, PARTS = 32;
    auto depth_of = [&eye](const mjtNum p[3]) {
        double depth = 0;
        for (int k = 0; k < 3; k++)
            depth += eye.forward[k]*(p[k] - eye.pos[k]);
        return depth;
    };
    // Where the surface is not in front of the view, what is moved can be
    double depth = depth_of(guide.ground);
    if (depth <= eye.frustum_near)
        depth = depth_of(guide.point);
    if (depth <= eye.frustum_near)
        return {};
    const double height_of_view = (eye.frustum_top - eye.frustum_bottom)*(eye.orthographic ? 1.0 : depth/eye.frustum_near);

    // From the surface, so that the dashes stay in their place when the height changes
    std::vector<WireStrip> strips;
    const double length = guide.point[2] - guide.ground[2];
    const double dash = std::max(DASH*height_of_view, std::abs(length)/(2*MAX_DASHES));
    auto at = [&](const double& distance) -> std::array<mjtNum, 3> {
        return {guide.ground[0], guide.ground[1], guide.ground[2] + std::copysign(std::min(distance, std::abs(length)), length)};
    };
    for (int i = 0; i < MAX_DASHES && 2*i*dash < std::abs(length); i++)
        strips.push_back({at(2*i*dash), at((2*i + 1)*dash)});

    // On the surface, slightly over it
    mjtNum u[3], v[3];
    const mjtNum x[3] = {1, 0, 0}, y[3] = {0, 1, 0};
    mju_cross(v, guide.normal, std::abs(guide.normal[0]) < 0.9 ? x : y);
    mju_normalize3(v);
    mju_cross(u, v, guide.normal);
    const double radius = RADIUS*height_of_view, over = 0.05*radius;
    WireStrip& circle = strips.emplace_back();
    for (int i = 0; i <= PARTS; i++)
    {
        const double angle = 2*mjPI*i/PARTS;
        std::array<mjtNum, 3>& p = circle.emplace_back();
        for (int k = 0; k < 3; k++)
            p[static_cast<std::size_t>(k)] = guide.ground[k] + over*guide.normal[k] + radius*(std::cos(angle)*u[k] + std::sin(angle)*v[k]);
    }
    return strips;
}

}  // namespace mujoco_stage
