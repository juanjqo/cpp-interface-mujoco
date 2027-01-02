/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

/**
Joint space control example.

Moves every joint of the generic manipulator with a sinusoidal reference around a home
configuration, using MuJoCo's position actuators, and prints the joint positions,
velocities and actuator torques. A transparent copy of the arm, its ghost, shows the reference,
so that the delay of the arm is seen.

The model is embedded in the robots library (GenericManipulatorRobot), so the example runs from any
directory.
*/

#include "mujoco_stage/Simulator.h"
#include "mujoco_stage/robots/GenericManipulatorRobot.h"
#include <atomic>
#include <cmath>
#include <csignal>
#include <iostream>

using Eigen::VectorXd;
using mujoco_stage::RobotDescription;
using mujoco_stage::Simulator;
using mujoco_stage::robots::GenericManipulatorRobot;

/*********************************************
 * SIGNAL HANDLER
 * *******************************************/

static std::atomic_bool kill_this_process(false);

static void sig_int_handler(int)
{
    kill_this_process = true;
}


int main()
{
    std::signal(SIGINT, sig_int_handler);

    const RobotDescription robot = GenericManipulatorRobot::description();

    Simulator sim;
    sim.load_model(robot.model);
    sim.set_panel_visible(Simulator::PANEL::MESSAGES, false);  // this example has no messages

    //sim.set_wireframe_view(true);
    //sim.set_joint_view(true);
    //sim.set_contact_view(true);
    // To show a sphere scaled to the arm and a disc with a radius of 2 cm, uncomment these lines.
    // sim.set_center_of_mass_size(Simulator::MARKER_SIZE_MODE::AUTO, 0.6);
    // sim.set_ground_projection_size(Simulator::MARKER_SIZE_MODE::MANUAL, 0.02);
    // sim.set_center_of_mass_view(true);

    const std::vector<std::string>& jointnames = robot.joint_names;

    // Start from the "home" keyframe, a bent configuration, instead of the arm pointing straight up
    sim.reset_simulation(robot.home_keyframe);
    const VectorXd q_home = sim.get_joint_positions(jointnames);

    // A ghost of the arm, from its base, shows the reference
    sim.add_ghost("reference", "base");

    // The simulation runs in real time in its own thread, and the window is drawn automatically
    sim.start_simulation();

    // Control loop at 500 Hz, like the control loop of a real robot
    sim.set_control_period(0.002);
    double next_print_time = 0.0;
    while (!sim.should_close_window() && !kill_this_process)
    {
        const double t = sim.get_simulation_time();
        VectorXd q_ref = q_home + VectorXd::Constant(q_home.size(), 0.3 * sin(2.0 * t));
        sim.set_joint_target_positions(jointnames, q_ref);
        sim.set_ghost_joint_positions("reference", jointnames, q_ref);

        if (t >= next_print_time)
        {
            std::cout << "--------------------------------------" << std::endl;
            std::cout << "t:     " << t << " s (real-time factor " << sim.get_real_time_factor() << ")" << std::endl;
            std::cout << "q:     " << sim.get_joint_positions(jointnames).transpose() << std::endl;
            std::cout << "q_dot: " << sim.get_joint_velocities(jointnames).transpose() << std::endl;
            std::cout << "tau:   " << sim.get_joint_forces(jointnames).transpose() << std::endl;
            next_print_time += 0.1;
        }

        sim.wait_for_next_cycle();
    }
    sim.stop_simulation();
    return 0;
}
