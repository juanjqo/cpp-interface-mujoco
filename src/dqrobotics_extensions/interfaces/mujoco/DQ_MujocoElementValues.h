/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

#pragma once
#include <string>
#include "mujoco/mujoco.h"

namespace DQ_robotics_extensions
{

/**
 * @brief The values of a site, a camera or a light that change without recompiling the model, or the pose of a body.
 *        Those of DQ_MujocoInterface::set_site_properties(), etc., and of the Properties panel of the GUI.
 */
struct ElementValues
{
    bool moved = false;      // pos and quat are its new pose
    bool new_shape = false;  // the others are new
    mjtObj type = mjOBJ_SITE;  // or mjOBJ_CAMERA, mjOBJ_LIGHT or mjOBJ_BODY
    int id = -1;
    mjtNum pos[3] = {0, 0, 0};  // in the frame of its body
    mjtNum quat[4] = {1, 0, 0, 0};
    int shape = mjGEOM_SPHERE;
    mjtNum size[3] = {0, 0, 0};
    float rgba[4] = {0, 0, 0, 1};  // also of a light (its diffuse color)
    mjtNum fovy = 45;  // degrees
    // Of a light
    int light_type = mjLIGHT_SPOT;
    bool active = true;
    bool shadows = true;
    float cutoff = 45;  // half of the angle of the cone of a spot light, in degrees
};

/**
 * @brief The bodies that can be placed by their pose: FREE bodies (a free joint: objects, floating bases),
 *        KINEMATIC bodies (mocap), and FIXED bodies attached to the world (e.g., the base of a
 *        fixed robot, which moves the whole robot). The others (NONE) are moved by their joints.
 */
enum class Movable { NONE, FREE, KINEMATIC, FIXED };

inline Movable movable(const mjModel* m, const int& body)
{
    if (body <= 0 || body >= m->nbody)
        return Movable::NONE;
    if (m->body_mocapid[body] >= 0)
        return Movable::KINEMATIC;
    if (m->body_jntnum[body] == 1 && m->jnt_type[m->body_jntadr[body]] == mjJNT_FREE)
        return Movable::FREE;
    if (m->body_parentid[body] == 0 && m->body_jntnum[body] == 0)
        return Movable::FIXED;
    return Movable::NONE;
}

/**
 * @brief A light has a direction, instead of a rotation. To move it as the others, it has the rotation of a frame that
 *        looks along the light, as the cameras: along its -z axis. Its turn about that axis has no effect.
 */
inline void light_quat(const mjtNum dir[3], mjtNum quat[4])
{
    const mjtNum z[3] = {-dir[0], -dir[1], -dir[2]};
    mju_quatZ2Vec(quat, z);
}

inline void light_direction(const mjtNum quat[4], mjtNum dir[3])
{
    const mjtNum forward[3] = {0, 0, -1};
    mju_rotVecQuat(dir, forward, quat);
}

/**
 * @brief The name of the trail that the GUI adds to a body or to a site, with DQ_MujocoInterface::add_trail_trajectory().
 *        The program does not use a name like that.
 */
inline std::string gui_trail_name(const bool& of_site, const std::string& name)
{
    return (of_site ? "gui:site:" : "gui:body:") + name;
}

inline bool is_gui_trail(const std::string& name)
{
    return name.rfind("gui:", 0) == 0;
}

}
