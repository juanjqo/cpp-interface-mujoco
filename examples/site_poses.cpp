/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

/**
Site poses example.

Sites are frames with no physics. This example:
  - moves the free-standing "target" site along a circle while rotating it, with set_site_pose()
  - moves the arm with its position actuators
  - reads the pose of the "end_effector" site, attached to the last link, with get_site_pose()
and prints both poses and the distance between them.

The model is embedded in the robots library (GenericManipulatorRobot), so the example runs from any
directory.
*/

#include "mujoco_stage/Simulator.h"
#include "mujoco_stage/robots/GenericManipulatorRobot.h"
#include <marinholab/sas/core/sas_clock.hpp>
#include <atomic>
#include <cmath>
#include <csignal>
#include <iostream>

using DQ_robotics::DQ;
using DQ_robotics::i_;
using DQ_robotics::j_;
using DQ_robotics::k_;
using DQ_robotics::E_;
using Eigen::VectorXd;
using marinholab::sas::core::Clock;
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

    const std::vector<std::string>& jointnames = robot.joint_names;

    sim.reset_simulation(robot.home_keyframe);  // q = (0, 0.5, 1.2, 0, 1.0, 0)
    const VectorXd q_home = sim.get_joint_positions(jointnames);

    // The simulation runs in real time in its own thread, and the window is drawn automatically
    sim.start_simulation();

    // Control loop at 500 Hz
    Clock clock(0.002);
    clock.init();
    double next_print_time = 0.0;
    while (!sim.should_close_window() && !kill_this_process)
    {
        const double t = sim.get_simulation_time();

        // Target: a circle of radius 0.2 m at height 0.4 m, rotating about a moving axis
        DQ axis = (i_*cos(t) + j_*sin(t)).normalize();
        DQ r = cos(M_PI/8) + axis*sin(M_PI/8);
        DQ p = 0.4*i_ + 0.2*cos(t)*j_ + (0.4 + 0.2*sin(t))*k_;
        sim.set_site_pose("target", r + 0.5*E_*p*r);

        // Arm: sweep the base joint back and forth
        VectorXd q_ref = q_home;
        q_ref(0) = 0.8 * sin(0.5 * t);
        sim.set_joint_target_positions(jointnames, q_ref);

        if (t >= next_print_time)
        {
            DQ x_target = sim.get_site_pose("target");
            DQ x_effector = sim.get_site_pose(robot.end_effector_sites.at(0));
            VectorXd p_target = x_target.translation().vec3();
            VectorXd p_effector = x_effector.translation().vec3();

            std::cout << "--------------------------------------" << std::endl;
            std::cout << "target:       " << p_target.transpose() << std::endl;
            std::cout << "end effector: " << p_effector.transpose() << std::endl;
            std::cout << "distance:     " << (p_target - p_effector).norm() << " m" << std::endl;
            next_print_time += 0.1;
        }

        clock.update_and_sleep();
    }
    sim.stop_simulation();
    return 0;
}
