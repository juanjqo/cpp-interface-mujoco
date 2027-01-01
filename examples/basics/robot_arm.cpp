/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Move a robot. It is in the web page, in Basic examples

#include <mujoco_stage/Simulator.h>
#include <mujoco_stage/robots/GenericManipulatorRobot.h>
#include <cmath>

using Eigen::VectorXd;
using mujoco_stage::robots::GenericManipulatorRobot;

int main()
{
    const auto robot = GenericManipulatorRobot::description();

    mujoco_stage::Simulator sim;
    sim.load_model(robot.model);
    sim.reset_simulation(robot.home_keyframe);
    const VectorXd q_home = sim.get_joint_positions(robot.joint_names);

    sim.run(500, [&]()  // your control loop, at 500 Hz
    {
        // In radians
        const double offset = 0.2*std::sin(sim.get_simulation_time());
        const VectorXd q = q_home + VectorXd::Constant(q_home.size(), offset);
        sim.set_joint_target_positions(robot.joint_names, q);
    });
}
