/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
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

#include "dqrobotics_extensions/interfaces/mujoco/DQ_MujocoInterface.h"
#include "dqrobotics_extensions/interfaces/mujoco/robots/GenericManipulatorRobot.h"
#include <marinholab/sas/core/sas_clock.hpp>
#include <atomic>
#include <cmath>
#include <csignal>
#include <iostream>
#include <vector>

using namespace DQ_robotics;
using namespace DQ_robotics_extensions;
using namespace Eigen;
using marinholab::sas::core::Clock;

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

    const DQ_MujocoRobotDescription robot = GenericManipulatorRobot::description();

    DQ_MujocoInterface mi;
    mi.load_model(robot.model);
    mi.set_panel_visible(DQ_MujocoInterface::PANEL::MESSAGES, false);  // this example has no messages

    const std::vector<std::string>& jointnames = robot.joint_names;

    mi.reset_simulation(robot.home_keyframe);  // q = (0, 0.5, 1.2, 0, 1.0, 0)
    const VectorXd q_home = mi.get_joint_positions(jointnames);

    // Hide the frames of the XML sites, so they do not overlap the reference frames
    mi.set_site_frame_view(false);

    //                     name         axis length  axis width  opacity  label
    mi.add_reference_frame("home",      0.15,        0.006);
    mi.add_reference_frame("x_desired", 0.2,         0.009,      0.5);
    mi.add_reference_frame("x",         0.15,        0.006);
    mi.set_reference_frame_pose("home", mi.get_site_pose(robot.end_effector_sites.at(0)));

    // The path of the desired pose: a circle of radius 0.2 m at height 0.4 m
    std::vector<DQ> circle;
    for (int i = 0; i <= 100; i++)
    {
        const double angle = 2*M_PI*i/100;
        circle.push_back(0.4*i_ + 0.2*cos(angle)*j_ + (0.4 + 0.2*sin(angle))*k_);
    }
    mi.add_trajectory("desired_path", circle, {0.2, 0.8, 1.0, 0.6});

    // The trail of the end effector: its last 500 points, at least 2 mm apart
    mi.add_trail_trajectory("x_trail", robot.end_effector_sites.at(0), DQ_MujocoInterface::TRAIL_SOURCE::SITE, 500, 0.002);

    // The simulation runs in real time in its own thread, and the window is drawn automatically
    mi.start_simulation();

    // Control loop at 500 Hz
    Clock clock(0.002);
    clock.init();
    while (!mi.should_close_window() && !kill_this_process)
    {
        const double t = mi.get_simulation_time();

        // Desired pose: a circle of radius 0.2 m at height 0.4 m, rotating about a moving axis
        DQ axis = (i_*cos(t) + j_*sin(t)).normalize();
        DQ r = cos(M_PI/8) + axis*sin(M_PI/8);
        DQ p = 0.4*i_ + 0.2*cos(t)*j_ + (0.4 + 0.2*sin(t))*k_;
        mi.set_reference_frame_pose("x_desired", r + 0.5*E_*p*r);

        // Arm: sweep the base joint back and forth
        VectorXd q_ref = q_home;
        q_ref(0) = 0.8 * sin(0.5 * t);
        mi.set_joint_target_positions(jointnames, q_ref);

        // Draw the measured end-effector pose
        const DQ x = mi.get_site_pose(robot.end_effector_sites.at(0));
        mi.set_reference_frame_pose("x", x);

        clock.update_and_sleep();
    }
    mi.stop_simulation();
    return 0;
}
