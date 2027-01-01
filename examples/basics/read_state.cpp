/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Read the state of a robot. It is in the web page, in Basic examples

#include <mujoco_stage/Simulator.h>
#include <mujoco_stage/robots/GenericManipulatorRobot.h>
#include <iostream>

using mujoco_stage::robots::GenericManipulatorRobot;

int main()
{
    const auto robot = GenericManipulatorRobot::description();

    mujoco_stage::Simulator sim;
    sim.load_model(robot.model);
    sim.reset_simulation(robot.home_keyframe);

    int cycle = 0;
    sim.run(500, [&]()
    {
        if (++cycle % 500 != 0)  // it prints once per second
            return;
        const auto q = sim.get_joint_positions(robot.joint_names);
        // A unit dual quaternion
        const auto x = sim.get_site_pose(robot.end_effector_sites.at(0));
        std::cout << "Joints (rad): " << q.transpose() << std::endl;
        std::cout << "Tip (m): " << x.translation() << std::endl;
    });
}
