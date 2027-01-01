/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): which objects can be scaled, and along which of their axes.

#pragma once
#include "mujoco/mujoco.h"

namespace mujoco_stage
{

/**
 * @brief The axes of an object that can only be scaled together, because of its shapes: e.g., those of the radius of a cylinder, or two axes
 *        if a box is turned between them (it would not be a box any more).
 */
class AxisTies
{
public:
    // A shape of the object. mat: its axes (the columns) in those of the object
    void add(const mjtNum mat[9], const int& type);
    // Whether the shapes can have these factors, one for each axis
    bool allow(const mjtNum factors[3]) const;
    // Gives the axes that are tied the same factor: that of the one that changes the most
    void fit(mjtNum factors[3]) const;

private:
    int group_[3] = {0, 1, 2};
    void _tie(const int& i, const int& j);
};

/// The factor of each axis of a shape, from those of the object. mat: as in AxisTies::add()
void factors_of_shape(const mjtNum mat[9], const mjtNum factors[3], mjtNum shape_factors[3]);

/// The new size of a shape (as geom_size of MuJoCo), with the factors of its axes
void scale_size(const int& type, const mjtNum factors[3], mjtNum size[3]);

/// The volume of a capsule is not that of its box, so it does not change as the product of the factors
mjtNum volume_factor(const int& type, const mjtNum size[3], const mjtNum factors[3]);

/// Whether a body, or what hangs from it, is moved by joints, except by a free one: it is a robot, or a link of one
bool has_joints(const mjModel* m, const int& body);

/// Whether a body is an object: not a robot (it, or what hangs from it, has joints), a floor, a terrain or an environment
bool can_scale(const mjModel* m, const int& body);

/// The axes along which an object is scaled, in the frame of its body: those of its shape if it has only one, or those of the body
void scale_axes(const mjModel* m, const int& body, mjtNum quat[4]);

/// Those of a body that can_scale(), in its scale_axes()
AxisTies axis_ties(const mjModel* m, const int& body);

}
