/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/


/**
Laboratory example: a room made for the realistic images (Filament), with different materials and their maps.

The model (laboratory_scene/laboratory.xml) was made in Blender (see its README.md). The program saves an image, laboratory.png, and
shows the room in the window.

It can also put a UMIRobot of aluminium on the bench, which moves. Its model is in mujoco_stage_robots
(https://github.com/juanjqo/mujoco_stage_robots): give its file,
  ./laboratory ~/git/mujoco_stage_robots/models/umirobot/umirobot_metal.xml

It needs a library built with MUJOCO_STAGE_BUILD_FILAMENT (the default), and Vulkan on Linux.
*/

#include "mujoco_stage/Simulator.h"
#include "mujoco_stage/SceneBuilder.h"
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
using mujoco_stage::RobotDescription;
using mujoco_stage::SceneBuilder;
using mujoco_stage::Simulator;
using RENDERER = Simulator::RENDERER;

static std::atomic_bool kill_this_process(false);

static void sig_int_handler(int)
{
    kill_this_process = true;
}

/// The joint positions at a time: slow movements of different periods, that start at rest
static VectorXd movement(const double& t)
{
    const double start = 1 - std::exp(-t);
    VectorXd q(5);
    q << -0.35 + 0.55*start*std::sin(0.50*t),
          0.35 + 0.25*start*std::sin(0.80*t),
          0.45 + 0.35*start*std::sin(0.65*t),
          0.60*start*std::sin(0.90*t),
          0.80*start*std::sin(1.10*t);
    return q;
}

int main(int argc, char** argv)
{
    std::signal(SIGINT, sig_int_handler);
    if (!Simulator::is_renderer_available(RENDERER::FILAMENT))
    {
        std::cout << "This example needs Filament: a library built with MUJOCO_STAGE_BUILD_FILAMENT=ON (the default), and Vulkan "
                     "on Linux (e.g., sudo apt install mesa-vulkan-drivers)." << std::endl;
        return 0;
    }

    //--------------------------------------------------------------------------------------------
    // The laboratory, and a robot on its bench, if its file is given
    //--------------------------------------------------------------------------------------------
    Simulator sim(Simulator::DISPLAY::WINDOW, "", 1600, 900);
    sim.load_model("laboratory_scene/laboratory.xml");
    const std::string robot_file = argc > 1 ? argv[1] : "";
    RobotDescription robot;
    if (!robot_file.empty())
    {
        sim.edit_scene([&](SceneBuilder& scene)
        {
            const DQ r = cos(-0.45) + k_*sin(-0.45);
            const DQ p = -0.22*i_ + 0.55*j_ + 0.902*k_;
            robot = scene.add_robot_from_file(robot_file, "umirobot_", r + 0.5*E_*p*r);
            // Brushed, as the frame of the bench
            for (int link = 1; link <= 5; link++)
            {
                const std::string body = "umirobot_UMIRobot_link_" + std::to_string(link);
                scene.set_normal_map(body, "laboratory_scene/brushed_normal.png");
                scene.set_roughness_map(body, "laboratory_scene/brushed_roughness.png");
            }
        });
        sim.set_joint_positions(robot.joint_names, movement(0));
        sim.set_joint_target_positions(robot.joint_names, movement(0));
    }

    // Only the image: the menu View shows the panels again
    using PANEL = Simulator::PANEL;
    for (const PANEL& panel : {PANEL::SCENE, PANEL::PROPERTIES, PANEL::JOINTS, PANEL::SENSORS, PANEL::VISUALIZATION,
                               PANEL::PROFILER, PANEL::PLOTS, PANEL::NAVIGATION_GIZMO, PANEL::MESSAGES,
                               PANEL::TOOLS, PANEL::VIEW_MODES})
        sim.set_panel_visible(panel, false);
    sim.set_site_frame_view(false);
    sim.set_camera_view({-0.55*i_ + 0.74*j_ + 1.05*k_, 1.25, 128, -9});

    sim.set_image_renderer(RENDERER::FILAMENT);
    sim.save_screenshot("laboratory.png");
    std::cout << "Saved laboratory.png" << std::endl;
    sim.set_view_mode(Simulator::VIEW_MODE::REALISTIC);  // the window

    //--------------------------------------------------------------------------------------------
    // Until the window is closed. The robot, if there is one, moves
    //--------------------------------------------------------------------------------------------
    sim.start_simulation();
    sim.set_control_period(0.002);
    while (!sim.should_close_window() && !kill_this_process)
    {
        if (!robot_file.empty())
            sim.set_joint_target_positions(robot.joint_names, movement(sim.get_simulation_time()));
        sim.wait_for_next_cycle();
    }
}
