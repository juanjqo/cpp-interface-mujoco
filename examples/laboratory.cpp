/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/


/**
Laboratory example: a room made for the realistic images (Filament), with different materials and their maps.

The model (laboratory_scene/laboratory.xml) was made in Blender (see its README.md), and the program puts a UMIRobot of aluminium
on the bench. It saves an image, laboratory.png, and shows the room in the window, where the robot moves.

It needs a library built with DQ_MUJOCO_BUILD_FILAMENT (the default), and Vulkan on Linux.

The model of the UMIRobot is under the GPL-3.0-or-later, and so is this program if it is distributed built.
*/

#include "dqrobotics_extensions/interfaces/mujoco/DQ_MujocoInterface.h"
#include "dqrobotics_extensions/interfaces/mujoco/DQ_MujocoSceneBuilder.h"
#include "dqrobotics_extensions/interfaces/mujoco/robots/UMIRobot.h"
#include <marinholab/sas/core/sas_clock.hpp>
#include <atomic>
#include <cmath>
#include <csignal>
#include <iostream>

using namespace DQ_robotics;
using namespace DQ_robotics_extensions;
using namespace Eigen;
using marinholab::sas::core::Clock;
using RENDERER = DQ_MujocoInterface::RENDERER;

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

int main()
{
    std::signal(SIGINT, sig_int_handler);
    if (!DQ_MujocoInterface::is_renderer_available(RENDERER::FILAMENT))
    {
        std::cout << "This example needs Filament: a library built with DQ_MUJOCO_BUILD_FILAMENT=ON (the default), and Vulkan "
                     "on Linux (e.g., sudo apt install mesa-vulkan-drivers)." << std::endl;
        return 0;
    }

    //--------------------------------------------------------------------------------------------
    // The laboratory, and a robot on its bench
    //--------------------------------------------------------------------------------------------
    DQ_MujocoInterface mi(DQ_MujocoInterface::RENDERING::WINDOW, "", 1600, 900);
    mi.load_model("laboratory_scene/laboratory.xml");
    DQ_MujocoRobotDescription robot;
    mi.edit_scene([&robot](DQ_MujocoSceneBuilder& scene)
    {
        const DQ r = cos(-0.45) + k_*sin(-0.45);
        const DQ p = -0.22*i_ + 0.55*j_ + 0.902*k_;
        robot = scene.add_robot(UMIRobot::description(UMIRobot::FINISH::METAL), "umirobot_", r + 0.5*E_*p*r);
        // Brushed, as the frame of the bench
        for (int link = 1; link <= 5; link++)
        {
            const std::string body = "umirobot_UMIRobot_link_" + std::to_string(link);
            scene.set_normal_map(body, "laboratory_scene/brushed_normal.png");
            scene.set_roughness_map(body, "laboratory_scene/brushed_roughness.png");
        }
    });
    mi.set_joint_positions(robot.joint_names, movement(0));
    mi.set_joint_target_positions(robot.joint_names, movement(0));

    // Only the image: the menu View shows the panels again
    using PANEL = DQ_MujocoInterface::PANEL;
    for (const PANEL& panel : {PANEL::SCENE, PANEL::PROPERTIES, PANEL::JOINTS, PANEL::SENSORS, PANEL::VISUALIZATION,
                               PANEL::PROFILER, PANEL::PLOTS, PANEL::NAVIGATION_GIZMO, PANEL::MESSAGES})
        mi.set_panel_visible(panel, false);
    mi.set_site_frame_view(false);
    mi.set_camera_view({-0.55*i_ + 0.74*j_ + 1.05*k_, 1.25, 128, -9});

    mi.set_image_renderer(RENDERER::FILAMENT);
    mi.save_screenshot("laboratory.png");
    std::cout << "Saved laboratory.png" << std::endl;
    mi.set_view_mode(DQ_MujocoInterface::VIEW_MODE::REALISTIC);  // the window

    //--------------------------------------------------------------------------------------------
    // The robot moves until the window is closed
    //--------------------------------------------------------------------------------------------
    mi.start_simulation();
    Clock clock(0.002);
    clock.init();
    while (!mi.should_close_window() && !kill_this_process)
    {
        mi.set_joint_target_positions(robot.joint_names, movement(mi.get_simulation_time()));
        clock.update_and_sleep();
    }
}
