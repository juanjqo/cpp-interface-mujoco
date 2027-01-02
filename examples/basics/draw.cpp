/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Draw on the scene. It is in the web page, in Basic examples

#include <mujoco_stage/Simulator.h>
#include <mujoco_stage/robots/GenericManipulatorRobot.h>
#include <cmath>

using Eigen::VectorXd;
using mujoco_stage::Simulator;
using mujoco_stage::robots::GenericManipulatorRobot;

int main()
{
    const auto robot = GenericManipulatorRobot::description();
    const std::string tip = robot.end_effector_sites.at(0);

    Simulator sim;
    sim.load_model(robot.model);
    sim.reset_simulation(robot.home_keyframe);
    const VectorXd q_home = sim.get_joint_positions(robot.joint_names);

    // A frame with axes of 20 cm, the line that the tip leaves, and a text
    // that follows it
    const auto site = Simulator::TRAIL_SOURCE::SITE;
    sim.add_reference_frame("frame", 0.2);
    sim.add_trail_trajectory("trail", tip, site);
    sim.add_text("name", tip, site, "Hello, I am a robot");

    // Clearance from link3 alone to the floor, even if the wrist moves closer.
    using Scope = Simulator::BODY_SCOPE;
    sim.add_measurement("clearance", "link3", "world", Simulator::MEASUREMENT::SURFACES, Scope::BODY, Scope::BODY);

    sim.run(500, [&]()
    {
        const double offset = 0.3*std::sin(sim.get_simulation_time());
        const VectorXd q = q_home + VectorXd::Constant(q_home.size(), offset);
        sim.set_joint_target_positions(robot.joint_names, q);
        sim.set_reference_frame_pose("frame", sim.get_site_pose(tip));
    });
}
