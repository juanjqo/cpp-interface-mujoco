/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

/**
Reference frames and trajectories example.

Reference frames are created at runtime with add_reference_frame(). They do not need to be
declared in the XML model, and they are only drawn (no physics). This example draws:
  - "home": the end-effector pose at the start (a fixed frame)
  - "x_desired": a semi-transparent desired pose moving along a circle
  - "x": the measured end-effector pose (read from the "end_effector" site)
  - the desired path (add_trajectory()) and the trail of the end effector (add_trail_trajectory()), whose oldest
    points are removed when its buffer is full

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
#include <vector>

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

    // Hide the frames of the XML sites, so they do not overlap the reference frames
    sim.set_site_frame_view(false);

    //                     name         axis length  axis width  opacity  label
    sim.add_reference_frame("home",      0.15,        0.006);
    sim.add_reference_frame("x_desired", 0.2,         0.009,      0.5);
    sim.add_reference_frame("x",         0.15,        0.006);
    sim.set_reference_frame_pose("home", sim.get_site_pose(robot.end_effector_sites.at(0)));

    // The path of the desired pose: a circle of radius 0.2 m at height 0.4 m
    std::vector<DQ> circle;
    for (int i = 0; i <= 100; i++)
    {
        const double angle = 2*M_PI*i/100;
        circle.push_back(0.4*i_ + 0.2*cos(angle)*j_ + (0.4 + 0.2*sin(angle))*k_);
    }
    sim.add_trajectory("desired_path", circle, {0.2, 0.8, 1.0, 0.6});

    // The trail of the end effector: its last 500 points, at least 2 mm apart
    sim.add_trail_trajectory("x_trail", robot.end_effector_sites.at(0), Simulator::TRAIL_SOURCE::SITE, 500, 0.002);

    // The simulation runs in real time in its own thread, and the window is drawn automatically
    sim.start_simulation();

    // Control loop at 500 Hz
    Clock clock(0.002);
    clock.init();
    while (!sim.should_close_window() && !kill_this_process)
    {
        const double t = sim.get_simulation_time();

        // Desired pose: a circle of radius 0.2 m at height 0.4 m, rotating about a moving axis
        DQ axis = (i_*cos(t) + j_*sin(t)).normalize();
        DQ r = cos(M_PI/8) + axis*sin(M_PI/8);
        DQ p = 0.4*i_ + 0.2*cos(t)*j_ + (0.4 + 0.2*sin(t))*k_;
        sim.set_reference_frame_pose("x_desired", r + 0.5*E_*p*r);

        // Arm: sweep the base joint back and forth
        VectorXd q_ref = q_home;
        q_ref(0) = 0.8 * sin(0.5 * t);
        sim.set_joint_target_positions(jointnames, q_ref);

        // Draw the measured end-effector pose
        const DQ x = sim.get_site_pose(robot.end_effector_sites.at(0));
        sim.set_reference_frame_pose("x", x);

        clock.update_and_sleep();
    }
    sim.stop_simulation();
    return 0;
}
