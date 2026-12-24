/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

#pragma once
#include <dqrobotics/robot_modeling/DQ_DifferentialDriveRobot.h>
#include <dqrobotics_extensions/interfaces/mujoco/DQ_MujocoRobotDescription.h>

namespace DQ_robotics_extensions
{

/**
 * @brief A generic differential-drive robot built from primitive shapes (no mesh files).
 *
 * - Floating base: the body "base" (a cylinder of radius 0.17 m and height 0.09 m). Its frame is on
 *   the ground, in the middle of the wheels: x forward, y to the left, z up.
 * - Joints: right_wheel, left_wheel (radius 0.07 m, 0.38 m apart), driven by velocity actuators, up
 *   to 20 rad/s (1.4 m/s). A positive velocity rolls a wheel forward. Two casters without friction
 *   hold the base.
 * - End effector: the site mount, at the center of the top plate, 0.15 m above the ground (e.g., to
 *   mount an arm).
 * - IMU: the site imu (imu_site), at the center of the base, for get_imu_orientation(),
 *   get_imu_angular_velocity() and get_imu_linear_acceleration().
 * - Distance sensor: the site rangefinder, which looks forward, for get_range(). It measures up to
 *   10 m: without an obstacle, it reads 10 (its ray reaches the floor, far away) or -1.
 * - Keyframe "home": at rest on the floor, at the origin.
 * - kinematics(): the DQ Robotics model of the robot (see kinematics()).
 *
 * Example:
 * @code
 * #include <dqrobotics/utils/DQ_LinearAlgebra.h>  // pinv()
 * #include <dqrobotics_extensions/interfaces/mujoco/robots/GenericDifferentialRobot.h>
 *
 * const auto robot = GenericDifferentialRobot::description();
 * mi.load_model(robot.model);
 * mi.reset_simulation(robot.home_keyframe);
 *
 * // Move at 0.3 m/s and turn at 0.5 rad/s
 * DQ_DifferentialDriveRobot base = GenericDifferentialRobot::kinematics();
 * const MatrixXd J = base.constraint_jacobian(0);           // from the wheels to (x, y, phi)
 * const VectorXd velocity = (VectorXd(3) << 0.3, 0, 0.5).finished();
 * mi.set_joint_target_velocities(robot.joint_names, pinv(J)*velocity);
 * @endcode
 */
class GenericDifferentialRobot
{
public:
    static DQ_MujocoRobotDescription description();
    static DQ_robotics::DQ_DifferentialDriveRobot kinematics();
};

}
