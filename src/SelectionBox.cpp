/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "SelectionBox.h"
#include <algorithm>
#include <limits>

namespace mujoco_stage
{

SelectionBox::Range::Range()
{
    low.fill(std::numeric_limits<mjtNum>::max());
    high.fill(std::numeric_limits<mjtNum>::lowest());
}

void SelectionBox::Range::add(const mjtNum point[3])
{
    for (int k = 0; k < 3; k++)
    {
        low[k] = std::min(low[k], point[k]);
        high[k] = std::max(high[k], point[k]);
    }
}

const SelectionBox::Range& SelectionBox::_mesh(const mjModel* m, const int& geom)
{
    const int mesh = m->geom_dataid[geom], count = m->mesh_vertnum[mesh];
    const float* vertices = m->mesh_vert + 3*m->mesh_vertadr[mesh];
    // Another model can have others in the same place of the memory
    std::vector<mjtNum> key = {static_cast<mjtNum>(count)};
    key.insert(key.end(), m->geom_pos + 3*geom, m->geom_pos + 3*geom + 3);
    key.insert(key.end(), m->geom_quat + 4*geom, m->geom_quat + 4*geom + 4);
    for (const int i : {0, count/3, count/2, count - 1})
        key.insert(key.end(), vertices + 3*i, vertices + 3*i + 3);
    MeshBox& box = meshes_[geom];
    if (box.vertices == vertices && box.key == key)
        return box.range;
    box.vertices = vertices;
    box.key = std::move(key);
    box.range = Range();
    mjtNum mat[9];
    mju_quat2Mat(mat, m->geom_quat + 4*geom);
    for (int i = 0; i < count; i++)
    {
        const mjtNum vertex[3] = {vertices[3*i], vertices[3*i + 1], vertices[3*i + 2]};
        mjtNum point[3];
        mju_mulMatVec3(point, mat, vertex);
        mju_addTo3(point, m->geom_pos + 3*geom);
        box.range.add(point);
    }
    return box.range;
}

bool SelectionBox::find(const mjModel* m, const mjvScene& scn, const int& body, const int& geom, const std::vector<mjtNum>& xpos,
                        const std::vector<mjtNum>& xquat, OrientedBox& box, const bool& with_children)
{
    const int root = body >= 0 ? body : geom >= 0 && geom < m->ngeom ? m->geom_bodyid[geom] : -1;
    if (root < 0 || root >= m->nbody || xpos.size() < 3*static_cast<std::size_t>(m->nbody)
        || xquat.size() < 4*static_cast<std::size_t>(m->nbody))
        return false;
    // What is drawn of it, once
    std::map<int, const mjvGeom*> drawn;
    for (int i = 0; i < scn.ngeom; i++)
    {
        const mjvGeom& g = scn.geoms[i];
        if (g.objtype != mjOBJ_GEOM || g.objid < 0 || g.objid >= m->ngeom || g.category == mjCAT_DECOR)
            continue;
        // MuJoCo numbers the bodies in tree order (a parent before its children)
        int b = m->geom_bodyid[g.objid];
        while (body >= 0 && with_children && b > root)
            b = m->body_parentid[b];
        const bool endless = m->geom_type[g.objid] == mjGEOM_PLANE && (g.size[0] <= 0 || g.size[1] <= 0);
        if ((body >= 0 ? b == root : g.objid == geom) && !endless)
            drawn[g.objid] = &g;
    }
    if (drawn.empty())
        return false;

    // The frame of the box: that of the body, or that of a shape that is alone
    mjtNum pos[3], quat[4];
    mju_copy3(pos, xpos.data() + 3*root);
    mju_copy4(quat, xquat.data() + 4*root);
    if (const int only = drawn.begin()->first; drawn.size() == 1 && m->geom_type[only] != mjGEOM_MESH && m->geom_type[only] != mjGEOM_SDF)
    {
        const int b = m->geom_bodyid[only];
        mju_mulPose(pos, quat, xpos.data() + 3*b, xquat.data() + 4*b, m->geom_pos + 3*only, m->geom_quat + 4*only);
    }
    mjtNum inverse_pos[3], inverse_quat[4];
    mju_negPose(inverse_pos, inverse_quat, pos, quat);

    Range range;
    for (const auto& [g, shape] : drawn)
    {
        const int b = m->geom_bodyid[g];
        const mjtNum *x = xpos.data() + 3*b, *q = xquat.data() + 4*b;
        mjtNum low[3], high[3], frame_pos[3], frame_quat[4];  // its box in a frame, and that frame in the world
        if (m->geom_type[g] == mjGEOM_MESH && m->geom_dataid[g] >= 0 && m->mesh_vertnum[m->geom_dataid[g]] > 0)
        {
            // Not geom_aabb: MuJoCo turns the frame of a mesh to its principal axes, where its box can be much larger
            const Range& mesh = _mesh(m, g);
            mju_copy3(low, mesh.low.data());
            mju_copy3(high, mesh.high.data());
            mju_copy3(frame_pos, x);
            mju_copy4(frame_quat, q);
        }
        else
        {
            const mjtNum* aabb = m->geom_aabb + 6*g;  // center and half sizes
            mjtNum half[3];
            mju_copy3(half, aabb + 3);
            const int type = m->geom_type[g];
            const bool is_simple = type == mjGEOM_SPHERE || type == mjGEOM_ELLIPSOID || type == mjGEOM_CYLINDER || type == mjGEOM_BOX
                                   || type == mjGEOM_CAPSULE;
            if (is_simple)  // as it is drawn
                for (int k = 0; k < 3; k++)
                    half[k] = shape->size[k] + (shape->type == mjGEOM_CAPSULE && k == 2 ? shape->size[0] : 0);
            else if (type == mjGEOM_PLANE)
            {
                half[0] = shape->size[0];
                half[1] = shape->size[1];
                half[2] = 0;
            }
            for (int k = 0; k < 3; k++)
            {
                const mjtNum center = is_simple || type == mjGEOM_PLANE ? 0 : aabb[k];
                low[k] = center - half[k];
                high[k] = center + half[k];
            }
            mju_mulPose(frame_pos, frame_quat, x, q, m->geom_pos + 3*g, m->geom_quat + 4*g);
        }
        mjtNum to_box_pos[3], to_box_quat[4];
        mju_mulPose(to_box_pos, to_box_quat, inverse_pos, inverse_quat, frame_pos, frame_quat);
        for (int corner = 0; corner < 8; corner++)
        {
            const mjtNum point[3] = {corner & 1 ? high[0] : low[0], corner & 2 ? high[1] : low[1], corner & 4 ? high[2] : low[2]};
            mjtNum moved[3];
            mju_trnVecPose(moved, to_box_pos, to_box_quat, point);
            range.add(moved);
        }
    }
    mjtNum center[3];
    for (int k = 0; k < 3; k++)
    {
        center[k] = 0.5*(range.low[k] + range.high[k]);
        box.half[k] = 0.5*(range.high[k] - range.low[k]);
    }
    mju_trnVecPose(box.pos, pos, quat, center);
    mju_quat2Mat(box.mat, quat);
    return true;
}

bool SelectionBox::find_site(const mjvScene& scn, const int& site, OrientedBox& box)
{
    for (int i = 0; i < scn.ngeom; i++)
    {
        const mjvGeom& g = scn.geoms[i];
        const bool is_shape = g.type == mjGEOM_SPHERE || g.type == mjGEOM_ELLIPSOID || g.type == mjGEOM_CYLINDER
                              || g.type == mjGEOM_BOX || g.type == mjGEOM_CAPSULE;  // not its label
        if (g.objtype != mjOBJ_SITE || g.objid != site || !is_shape)
            continue;
        std::copy(g.pos, g.pos + 3, box.pos);
        std::copy(g.mat, g.mat + 9, box.mat);
        std::copy(g.size, g.size + 3, box.half);
        if (g.type == mjGEOM_CAPSULE)
            box.half[2] += g.size[0];
        return true;
    }
    return false;
}

}
