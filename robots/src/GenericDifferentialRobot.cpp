/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

#include <dqrobotics_extensions/interfaces/mujoco/robots/GenericDifferentialRobot.h>

namespace DQ_robotics_extensions
{

// Generated from models/generic_differential by dq_mujoco_embed_model (see robots/CMakeLists.txt)
namespace embedded_models
{
DQ_MujocoModel generic_differential();
}

/**
 * @brief The MuJoCo model of the generic differential-drive robot and the names needed to use it.
 * @return The description. Its model is embedded in the library, so no files are needed.
 */
DQ_MujocoRobotDescription GenericDifferentialRobot::description()
{
    DQ_MujocoRobotDescription robot;
    robot.model = embedded_models::generic_differential();
    robot.floating_base = "base";
    robot.joint_names = {"right_wheel", "left_wheel"};
    robot.home_keyframe = "home";
    robot.end_effector_sites = {"mount"};
    robot.imu_site = "imu";
    return robot;
}

/**
 * @brief The DQ Robotics kinematic model of the generic differential-drive robot.
 * @return The model, with the wheel radius and the distance between the wheels of the MuJoCo model.
 *
 * Its configuration is q = (x, y, phi): the position of the base on the ground and its rotation about
 * the vertical axis. On a flat floor, fkm(q) is the pose of the base, get_base_pose("base").
 *
 * The wheels are in the order of description().joint_names, right and left, which is that of
 * constraint_jacobian() and of the columns of pose_jacobian():
 *
 *     q_dot = constraint_jacobian(phi) * wheel_velocities.
 *
 * The model assumes that the wheels roll without slipping. In the simulation, as in a real robot, they
 * slip a little, so read the pose of the base (get_base_pose()) instead of integrating the
 * velocities of the wheels for a long time.
 */
DQ_robotics::DQ_DifferentialDriveRobot GenericDifferentialRobot::kinematics()
{
    const double wheel_radius = 0.07;
    const double distance_between_wheels = 0.38;
    return DQ_robotics::DQ_DifferentialDriveRobot(wheel_radius, distance_between_wheels);
}

}
