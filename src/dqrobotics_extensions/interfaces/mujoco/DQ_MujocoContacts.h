/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

#pragma once
#include <mujoco/mujoco.h>
#include <array>
#include <vector>

namespace DQ_robotics_extensions
{

using Point = std::array<mjtNum, 3>;

/**
 * @brief A contact point between two bodies, copied from the data of MuJoCo. Vectors in the world.
 */
struct BodyContact
{
    std::array<int, 2> bodies;  // 0: the world, -1: a flex
    Point point;                // in the middle of the penetration
    Point normal;               // from bodies[0] to bodies[1]
    Point force;                // on bodies[1], with the friction (bodies[0] has the opposite one)
    Point torque;               // the same, at the point: only with torsional or rolling friction (condim 4 or 6)
    mjtNum distance;            // negative: penetration
};

/**
 * @brief find_contacts writes the contacts of the last step that generate forces.
 */
void find_contacts(const mjModel* m, const mjData* d, std::vector<BodyContact>& contacts);

/**
 * @brief is_attached_to returns if a body is the given ancestor, or is attached below it.
 */
bool is_attached_to(const mjModel* m, int body, const int& ancestor);

}  // namespace DQ_robotics_extensions
