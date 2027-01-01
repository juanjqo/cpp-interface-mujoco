/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "ScaleObject.h"
#include <algorithm>
#include <cmath>

namespace mujoco_stage
{

namespace
{
bool is_round(const int& type) { return type == mjGEOM_CAPSULE || type == mjGEOM_CYLINDER; }

// Whether a body is another one or hangs from it. MuJoCo numbers them in tree order (a parent before its children)
bool hangs_from(const mjModel* m, int body, const int& root)
{
    while (body > root)
        body = m->body_parentid[body];
    return body == root;
}
}  // namespace

void AxisTies::_tie(const int& i, const int& j)
{
    const int from = group_[j], to = group_[i];
    std::replace(group_, group_ + 3, from, to);
}

void AxisTies::add(const mjtNum mat[9], const int& type)
{
    constexpr mjtNum TOLERANCE = 1e-4;
    int largest[3];
    for (int a = 0; a < 3; a++)
    {
        int last = -1;
        largest[a] = 0;
        for (int i = 0; i < 3; i++)
        {
            const mjtNum component = std::abs(mat[3*i + a]);
            if (component > std::abs(mat[3*largest[a] + a]))
                largest[a] = i;
            if (component < TOLERANCE)
                continue;
            if (last >= 0)
                _tie(last, i);
            last = i;
        }
    }
    if (type == mjGEOM_SPHERE || is_round(type))
        _tie(largest[0], largest[1]);
    if (type == mjGEOM_SPHERE)
        _tie(largest[0], largest[2]);
}

bool AxisTies::allow(const mjtNum factors[3]) const
{
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < i; j++)
            if (group_[i] == group_[j] && std::abs(factors[i] - factors[j]) > 1e-6*std::abs(factors[i]))
                return false;
    return true;
}

void AxisTies::fit(mjtNum factors[3]) const
{
    const mjtNum given[3] = {factors[0], factors[1], factors[2]};
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            if (group_[i] == group_[j] && std::abs(std::log(given[j])) > std::abs(std::log(factors[i])))
                factors[i] = given[j];
}

void factors_of_shape(const mjtNum mat[9], const mjtNum factors[3], mjtNum shape_factors[3])
{
    for (int a = 0; a < 3; a++)
    {
        shape_factors[a] = 0;
        for (int i = 0; i < 3; i++)
            shape_factors[a] += factors[i]*mat[3*i + a]*mat[3*i + a];
    }
}

void scale_size(const int& type, const mjtNum factors[3], mjtNum size[3])
{
    size[0] *= factors[0];
    size[1] *= is_round(type) ? factors[2] : factors[1];
    size[2] *= factors[2];
}

mjtNum volume_factor(const int& type, const mjtNum size[3], const mjtNum factors[3])
{
    const mjtNum product = factors[0]*factors[1]*factors[2];
    if (type != mjGEOM_CAPSULE || !(size[0] > 0) || !(size[1] > 0))
        return product;
    auto volume = [](const mjtNum s[3]) { return s[0]*s[0]*(2*s[1] + 4*s[0]/3); };  // over pi
    mjtNum scaled[3] = {size[0], size[1], size[2]};
    scale_size(type, factors, scaled);
    return volume(scaled)/volume(size);
}

bool has_joints(const mjModel* m, const int& body)
{
    for (int j = 0; j < m->njnt; j++)
        if (m->jnt_type[j] != mjJNT_FREE && hangs_from(m, m->jnt_bodyid[j], body))
            return true;
    return false;
}

bool can_scale(const mjModel* m, const int& body)
{
    if (body <= 0 || body >= m->nbody || has_joints(m, body))
        return false;
    for (int i = 0; i < m->nlight; i++)
        if (m->light_type[i] == mjLIGHT_IMAGE && hangs_from(m, m->light_bodyid[i], body))
            return false;
    bool has_geoms = false;
    for (int g = 0; g < m->ngeom; g++)
    {
        if (!hangs_from(m, m->geom_bodyid[g], body))
            continue;
        const int type = m->geom_type[g];
        if (type == mjGEOM_PLANE || type == mjGEOM_HFIELD || type == mjGEOM_SDF)
            return false;
        has_geoms = true;
    }
    return has_geoms;
}

void scale_axes(const mjModel* m, const int& body, mjtNum quat[4])
{
    const mjtNum identity[4] = {1, 0, 0, 0};
    mju_copy4(quat, identity);
    int only = -1, count = 0;
    for (int g = 0; g < m->ngeom; g++)
        if (hangs_from(m, m->geom_bodyid[g], body))
            only = g, count++;
    if (count == 1 && m->geom_type[only] != mjGEOM_MESH && m->geom_bodyid[only] == body)
        mju_copy4(quat, m->geom_quat + 4*only);
}

AxisTies axis_ties(const mjModel* m, const int& body)
{
    AxisTies ties;
    mjtNum axes[4], to_axes[4];
    scale_axes(m, body, axes);
    mju_negQuat(to_axes, axes);
    for (int g = 0; g < m->ngeom; g++)
    {
        if (!hangs_from(m, m->geom_bodyid[g], body))
            continue;
        mjtNum quat[4], mat[9];
        mju_copy4(quat, m->geom_quat + 4*g);
        // The axes of its file: MuJoCo turns those of a mesh to its principal axes
        if (m->geom_type[g] == mjGEOM_MESH && m->geom_dataid[g] >= 0)
        {
            mjtNum turned[4];
            mju_negQuat(turned, m->mesh_quat + 4*m->geom_dataid[g]);
            mju_mulQuat(quat, m->geom_quat + 4*g, turned);
        }
        for (int b = m->geom_bodyid[g]; b != body; b = m->body_parentid[b])
        {
            const mjtNum in_child[4] = {quat[0], quat[1], quat[2], quat[3]};
            mju_mulQuat(quat, m->body_quat + 4*b, in_child);
        }
        const mjtNum in_body[4] = {quat[0], quat[1], quat[2], quat[3]};
        mju_mulQuat(quat, to_axes, in_body);
        mju_normalize4(quat);
        mju_quat2Mat(mat, quat);
        ties.add(mat, m->geom_type[g]);
    }
    return ties;
}

}
