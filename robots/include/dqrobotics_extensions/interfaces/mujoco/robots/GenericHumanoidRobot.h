/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.

The generic humanoid is based on the Unitree G1: its data (not the meshes) are from the G1 model of
unitree_mujoco (https://github.com/unitreerobotics/unitree_mujoco), under the BSD 3-Clause License:
Copyright (c) 2016-2024 HangZhou YuShu TECHNOLOGY CO.,LTD. ("Unitree Robotics")
See cmake/third_party/unitree_mujoco/LICENSE
*/


#pragma once
#include <dqrobotics/robot_modeling/DQ_SerialManipulatorDH.h>
#include <dqrobotics_extensions/interfaces/mujoco/DQ_MujocoRobotDescription.h>
#include <vector>

namespace DQ_robotics_extensions
{

/**
 * @brief A generic humanoid with 29 joints, based on the Unitree G1 (no mesh files).
 *
 * The bodies, joints, inertias, torque limits, motors, sensors and contact points of the feet are those
 * of the MuJoCo model of the Unitree G1 (29 DoF), with the same names. The shapes of the links are generic,
 * with approximately the same dimensions. It is not a product of Unitree Robotics.
 *
 * The data are from the G1 model of [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco),
 * Copyright (c) 2016-2024 HangZhou YuShu TECHNOLOGY CO.,LTD. ("Unitree Robotics"), under the BSD 3-Clause
 * License, which is installed with this library (third_party/unitree_mujoco/LICENSE).
 *
 * - Floating base: the body "pelvis".
 * - Joints, in the order of the motors of the G1 (the names end in "_joint", e.g., left_knee_joint):
 *   -  0 to  5: left_hip_pitch, left_hip_roll, left_hip_yaw, left_knee, left_ankle_pitch, left_ankle_roll
 *   -  6 to 11: the same of the right leg
 *   - 12 to 14: waist_yaw, waist_roll, waist_pitch
 *   - 15 to 21: left_shoulder_pitch, left_shoulder_roll, left_shoulder_yaw, left_elbow, left_wrist_roll,
 *     left_wrist_pitch, left_wrist_yaw
 *   - 22 to 28: the same of the right arm
 * - They are driven by torques (motors). Without a controller the robot falls: use, e.g.,
 *   set_joint_motor_commands(), whose command is that of the motors of the G1 (q, dq, tau, kp, kd).
 * - End effectors: the sites left_foot and right_foot, at the soles, and left_hand and right_hand, at the
 *   palms, with the orientation of their links.
 * - IMU: the site imu (imu_site), on the pelvis. There is another one, secondary_imu, on the torso.
 * - Keyframe "home": standing with the knees bent.
 * - kinematics(): the DQ Robotics models of the legs and the arms (see kinematics()).
 *
 * Example:
 * @code
 * #include <dqrobotics_extensions/interfaces/mujoco/robots/GenericHumanoidRobot.h>
 *
 * const auto robot = GenericHumanoidRobot::description();
 * mi.load_model(robot.model);
 * mi.reset_simulation(robot.home_keyframe);
 *
 * // Hold the pose. The legs need a kp of at least 300, or a balance controller: with less, the ankles are softer
 * // than gravity and the robot falls
 * const VectorXd q = mi.get_joint_positions(robot.joint_names);
 * const VectorXd zero = VectorXd::Zero(29);
 * mi.set_joint_motor_commands(robot.joint_names, q, zero, zero, 500*VectorXd::Ones(29), 8*VectorXd::Ones(29));
 *
 * // Pose of the left hand in the world
 * std::vector<DQ_SerialManipulatorDH> limbs = GenericHumanoidRobot::kinematics();
 * DQ x_hand = mi.get_body_pose("torso_link") * limbs.at(2).fkm(q.segment(15, 7));  // = get_site_pose("left_hand")
 * @endcode
 */
class GenericHumanoidRobot
{
public:
    static DQ_MujocoRobotDescription description();
    static std::vector<DQ_robotics::DQ_SerialManipulatorDH> kinematics();
};

}
