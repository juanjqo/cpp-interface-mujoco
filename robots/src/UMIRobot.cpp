/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include <mujoco_stage/robots/UMIRobot.h>
#include <dqrobotics/utils/DQ_Constants.h>

// Generated from models/umirobot by mujoco_stage_embed_model (see robots/CMakeLists.txt): umirobot.xml, with
// umirobot_metal.xml and the robot that both include (umirobot_robot.xml) as more assets
namespace mujoco_stage::embedded_models
{
Model umirobot();
}

namespace mujoco_stage::robots
{

/**
 * @brief The MuJoCo model of the UMIRobot and the names needed to use it.
 * @param finish FINISH::PLASTIC (default) or FINISH::METAL.
 * @return The description. Its model is embedded in the library, so no files are needed.
 */
RobotDescription UMIRobot::description(const FINISH& finish)
{
    const std::string metal_file = "umirobot_metal.xml";
    RobotDescription robot;
    robot.model = embedded_models::umirobot();
    if (finish == FINISH::METAL)
    {
        const auto& xml = robot.model.assets.at(metal_file);
        robot.model.xml.assign(xml.begin(), xml.end());
        robot.model.name = metal_file;
    }
    robot.model.assets.erase(metal_file);
    robot.floating_base = "";  // fixed base
    robot.joint_names = {"UMIRobot_joint_1", "UMIRobot_joint_2", "UMIRobot_joint_3", "UMIRobot_joint_4", "UMIRobot_joint_5"};
    robot.home_keyframe = "home";
    robot.end_effector_sites = {"end_effector"};
    return robot;
}

/**
 * @brief The DQ Robotics kinematic model of the UMIRobot.
 * @return A DQ_SerialManipulatorDH (standard DH) whose forward kinematics, fkm(q), is the pose of the end_effector
 *         site in the world, for q in the order of description().joint_names. The joint limits are the joint ranges of
 *         the MuJoCo model.
 *
 * The DH parameters are those of umirobot_control/commons/_umirobot_csim_robot.py of
 * https://github.com/mmmarinho/umirobot. Its reference frame is at joint 1, with the axes of the base: there, it is turned -6
 * degrees about z (see robots/models/umirobot/README.md).
 */
DQ_robotics::DQ_SerialManipulatorDH UMIRobot::kinematics()
{
    using namespace DQ_robotics;
    const double pi2 = pi/2.0;

    Matrix<double, 5, 5> dh;
    //     joint1  joint2  joint3  joint4   joint5
    dh <<  0,      -pi2,   0,      0,       0,     // theta (offset added to q)
           0.0245, 0,      0,      0.16519, 0,     // d
           0,      0.0813, 0,      0,       0,     // a
           -pi2,   pi,     pi2,    -pi2,    0,     // alpha
           0,      0,      0,      0,       0;     // joint types (all revolute)

    DQ_SerialManipulatorDH arm(dh);
    const DQ x = 1 + 0.5*E_*(-0.015722*i_ + 0.001595*j_ + 0.059873*k_);
    arm.set_reference_frame(x);
    arm.set_base_frame(x);
    arm.set_lower_q_limit(VectorXd::Constant(5, -pi2));
    arm.set_upper_q_limit(VectorXd::Constant(5, pi2));
    return arm;
}

}
