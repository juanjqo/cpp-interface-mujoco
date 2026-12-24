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

#include <dqrobotics_extensions/interfaces/mujoco/robots/GenericHumanoidRobot.h>
#include <dqrobotics/utils/DQ_Constants.h>
#include <Eigen/Geometry>
#include <array>
#include <cmath>

namespace DQ_robotics_extensions
{

// Generated from models/generic_humanoid by dq_mujoco_embed_model (see robots/CMakeLists.txt)
namespace embedded_models
{
DQ_MujocoModel generic_humanoid();
}

namespace
{
using namespace DQ_robotics;
using Eigen::Vector3d;

/// A joint, as in the XML: the pose of its link in the parent link at q = 0, its axis, and its limits
struct Joint
{
    Vector3d position;
    std::array<double, 4> quaternion;  // w, x, y, z
    Vector3d axis;                     // in the frame of the link
    double q_min, q_max;
};

DQ pose(const DQ& r, const Vector3d& p)
{
    return r + 0.5*E_*DQ(0, p(0), p(1), p(2))*r;
}

/**
 * @brief serial_manipulator returns the DH model of a chain of revolute joints, by the common normals of their
 *        consecutive axes.
 * @param effector The pose of the end effector in the last link.
 */
DQ_SerialManipulatorDH serial_manipulator(const std::vector<Joint>& joints, const Vector3d& effector)
{
    // The axes of the joints at q = 0, in the frame of the parent link of the first one
    const int n = static_cast<int>(joints.size());
    std::vector<Vector3d> points, axes;
    DQ x_link(1);
    for (const Joint& joint : joints)
    {
        const auto& [w, x, y, z] = joint.quaternion;
        x_link = x_link*pose(DQ(w, x, y, z).normalize(), joint.position);
        const DQ axis(0, joint.axis(0), joint.axis(1), joint.axis(2));
        points.push_back(x_link.translation().vec3());
        axes.push_back((x_link.P()*axis*conj(x_link.P())).vec3());
    }

    // The base frame has its z axis along the first joint
    Vector3d origin = points.at(0), z = axes.at(0), x = z.unitOrthogonal();
    Eigen::Matrix3d R;
    R << x, z.cross(x), z;
    const Eigen::Quaterniond r(R);
    const DQ x_base = pose(DQ(r.w(), r.x(), r.y(), r.z()), origin);

    // Each column goes to the next axis. In the last one, which is zero, the frame is still on the last joint
    Eigen::MatrixXd dh = Eigen::MatrixXd::Zero(5, n);  // theta, d, a, alpha, type (0: revolute)
    DQ x_last = x_base;
    for (int i = 0; i + 1 < n; i++)
    {
        const Vector3d& next_z = axes.at(i + 1);
        const Vector3d to_next = points.at(i + 1) - origin;
        const Vector3d normal = z.cross(next_z);
        const double sine = normal.norm();
        double d = 0;
        Vector3d next_x;
        if (sine > 1e-9)
        {
            next_x = normal/sine;
            d = to_next.cross(next_z).dot(normal)/(sine*sine);
        }
        else  // parallel axes (they never coincide in this robot)
            next_x = (to_next - to_next.dot(z)*z).normalized();
        const double theta = std::atan2(x.cross(next_x).dot(z), x.dot(next_x));
        const double a = to_next.dot(next_x);
        const double alpha = std::atan2(normal.dot(next_x), z.dot(next_z));
        dh.col(i) << theta, d, a, alpha, 0;
        x_last = x_last*pose(cos(theta/2) + k_*sin(theta/2), Vector3d(0, 0, d))
                       *pose(cos(alpha/2) + i_*sin(alpha/2), Vector3d(a, 0, 0));
        origin += d*z + a*next_x;
        x = next_x;
        z = next_z;
    }

    Eigen::VectorXd q_min(n), q_max(n);
    for (int i = 0; i < n; i++)
    {
        q_min(i) = joints.at(i).q_min;
        q_max(i) = joints.at(i).q_max;
    }
    DQ_SerialManipulatorDH chain(dh);
    chain.set_base_frame(x_base);
    chain.set_reference_frame(x_base);
    chain.set_effector(conj(x_last)*x_link*pose(DQ(1), effector));
    chain.set_lower_q_limit(q_min);
    chain.set_upper_q_limit(q_max);
    return chain;
}
}  // namespace

/**
 * @brief The MuJoCo model of the generic humanoid and the names needed to use it.
 * @return The description. Its model is embedded in the library, so no files are needed.
 */
DQ_MujocoRobotDescription GenericHumanoidRobot::description()
{
    DQ_MujocoRobotDescription robot;
    robot.model = embedded_models::generic_humanoid();
    robot.floating_base = "pelvis";
    robot.joint_names = {
        "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
        "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
        "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
        "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
        "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
        "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
        "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint",
        "left_wrist_yaw_joint",
        "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
        "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint",
        "right_wrist_yaw_joint"};
    robot.home_keyframe = "home";
    robot.end_effector_sites = {"left_foot", "right_foot", "left_hand", "right_hand"};
    robot.imu_site = "imu";
    return robot;
}

/**
 * @brief The DQ Robotics kinematic models of the legs and the arms of the generic humanoid.
 * @return The left leg, the right leg, the left arm and the right arm (the order of
 *         description().end_effector_sites). Their joints are description().joint_names from 0, 6, 15 and 22:
 *         6 in each leg and 7 in each arm. Their joint limits are those of the MuJoCo model.
 *
 * The legs are expressed in the frame of the pelvis, and the arms in that of the torso (the body
 * "torso_link", which the waist moves). So the poses of the end effectors in the world are
 *
 *     x_foot = get_base_pose("pelvis") * leg.fkm(q_leg),
 *     x_hand = get_body_pose("torso_link") * arm.fkm(q_arm),
 *
 * and the pose Jacobians in the world are, e.g., hamiplus8(x_torso) * arm.pose_jacobian(q_arm).
 */
std::vector<DQ_SerialManipulatorDH> GenericHumanoidRobot::kinematics()
{
    const Vector3d X(1, 0, 0), Y(0, 1, 0), Z(0, 0, 1);
    const Vector3d foot(0.035, 0, -0.035), hand(0.1, 0, 0);  // the sites

    // From generic_humanoid.xml: position, quaternion, axis and limits
    const std::vector<Joint> left_leg = {
        {{0, 0.064452, -0.1027},              {1, 0, 0, 0},                                        Y, -2.5307, 2.8798},  // left_hip_pitch
        {{0, 0.052, -0.030465},               {0.996179, 0, -0.0873386, 0},                        X, -0.5236, 2.9671},  // left_hip_roll
        {{0.025001, 0, -0.12412},             {1, 0, 0, 0},                                        Z, -2.7576, 2.7576},  // left_hip_yaw
        {{-0.078273, 0.0021489, -0.17734},    {0.996179, 0, 0.0873386, 0},                         Y, -0.087267, 2.8798},  // left_knee
        {{0, -9.4445e-05, -0.30001},          {1, 0, 0, 0},                                        Y, -0.87267, 0.5236},  // left_ankle_pitch
        {{0, 0, -0.017558},                   {1, 0, 0, 0},                                        X, -0.2618, 0.2618},  // left_ankle_roll
    };
    const std::vector<Joint> right_leg = {
        {{0, -0.064452, -0.1027},             {1, 0, 0, 0},                                        Y, -2.5307, 2.8798},  // right_hip_pitch
        {{0, -0.052, -0.030465},              {0.996179, 0, -0.0873386, 0},                        X, -2.9671, 0.5236},  // right_hip_roll
        {{0.025001, 0, -0.12412},             {1, 0, 0, 0},                                        Z, -2.7576, 2.7576},  // right_hip_yaw
        {{-0.078273, -0.0021489, -0.17734},   {0.996179, 0, 0.0873386, 0},                         Y, -0.087267, 2.8798},  // right_knee
        {{0, 9.4445e-05, -0.30001},           {1, 0, 0, 0},                                        Y, -0.87267, 0.5236},  // right_ankle_pitch
        {{0, 0, -0.017558},                   {1, 0, 0, 0},                                        X, -0.2618, 0.2618},  // right_ankle_roll
    };
    const std::vector<Joint> left_arm = {
        {{0.0039563, 0.10022, 0.23778},       {0.990264, 0.139201, 1.38722e-05, -9.86868e-05},     Y, -3.0892, 2.6704},  // left_shoulder_pitch
        {{0, 0.038, -0.013831},               {0.990268, -0.139172, 0, 0},                         X, -1.5882, 2.2515},  // left_shoulder_roll
        {{0, 0.00624, -0.1032},               {1, 0, 0, 0},                                        Z, -2.618, 2.618},  // left_shoulder_yaw
        {{0.015783, 0, -0.080518},            {1, 0, 0, 0},                                        Y, -1.0472, 2.0944},  // left_elbow
        {{0.1, 0.00188791, -0.01},            {1, 0, 0, 0},                                        X, -1.97222, 1.97222},  // left_wrist_roll
        {{0.038, 0, 0},                       {1, 0, 0, 0},                                        Y, -1.61443, 1.61443},  // left_wrist_pitch
        {{0.046, 0, 0},                       {1, 0, 0, 0},                                        Z, -1.61443, 1.61443},  // left_wrist_yaw
    };
    const std::vector<Joint> right_arm = {
        {{0.0039563, -0.10021, 0.23778},      {0.990264, -0.139201, 1.38722e-05, 9.86868e-05},     Y, -3.0892, 2.6704},  // right_shoulder_pitch
        {{0, -0.038, -0.013831},              {0.990268, 0.139172, 0, 0},                          X, -2.2515, 1.5882},  // right_shoulder_roll
        {{0, -0.00624, -0.1032},              {1, 0, 0, 0},                                        Z, -2.618, 2.618},  // right_shoulder_yaw
        {{0.015783, 0, -0.080518},            {1, 0, 0, 0},                                        Y, -1.0472, 2.0944},  // right_elbow
        {{0.1, -0.00188791, -0.01},           {1, 0, 0, 0},                                        X, -1.97222, 1.97222},  // right_wrist_roll
        {{0.038, 0, 0},                       {1, 0, 0, 0},                                        Y, -1.61443, 1.61443},  // right_wrist_pitch
        {{0.046, 0, 0},                       {1, 0, 0, 0},                                        Z, -1.61443, 1.61443},  // right_wrist_yaw
    };
    return {serial_manipulator(left_leg, foot), serial_manipulator(right_leg, foot),
            serial_manipulator(left_arm, hand), serial_manipulator(right_arm, hand)};
}

}
