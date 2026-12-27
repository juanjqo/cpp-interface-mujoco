/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/


#pragma once
#include <mujoco_stage/Model.h>
#include <string>
#include <vector>

namespace mujoco_stage
{

/**
 * @brief A robot of the robots library: its MuJoCo model and the names needed to use it, so that
 *        they do not have to be hardcoded.
 *
 * Example:
 * @code
 * const RobotDescription robot = GenericQuadrupedRobot::description();
 * Simulator sim;
 * sim.load_model(robot.model);
 * sim.reset_simulation(robot.home_keyframe);
 * VectorXd q = sim.get_joint_positions(robot.joint_names);
 * DQ x_base = sim.get_base_pose(robot.floating_base);
 * @endcode
 */
struct RobotDescription
{
    /// The MuJoCo model, held in memory (no files needed).
    Model model;

    /// Body that owns the free joint, for get_base_pose() etc. Empty for fixed-base robots.
    std::string floating_base;

    /// Actuated joints, in the order of the actuators (and of the keyframe ctrl), without those of
    /// the grippers: the joints of the kinematic model of the robot.
    std::vector<std::string> joint_names;
    /// Actuated joints of the grippers, if any (e.g., set_joint_target_positions() opens and closes
    /// them).
    std::vector<std::string> gripper_joint_names;

    /// Keyframe with the default configuration, for reset_simulation(). Empty if there is none.
    std::string home_keyframe;

    /// Sites at the end effectors (e.g., the feet of a legged robot), for get_site_pose().
    std::vector<std::string> end_effector_sites;
    /// Site of the IMU of the robot (e.g., on its floating base), for get_imu_orientation(),
    /// get_imu_angular_velocity() and get_imu_linear_acceleration(). Empty if it has none.
    std::string imu_site;
};

}
