/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/


/**
Realistic images example.

The generic manipulator moves over some objects, made of metal, plastic and rubber (set_material()). The program
writes the same instant with both renderers, realistic_images_classic.png and realistic_images_filament.png, and
then a video of 8 seconds with Filament, realistic_images.mp4 (it needs ffmpeg). The window shows it too: the buttons
in the top-right corner of the 3D view change how it is drawn (VIEW_MODE::REALISTIC is the last one).

Filament needs a library built with DQ_MUJOCO_BUILD_FILAMENT (the default), and Vulkan on Linux. Without it, only the first image
is written.
*/

#include "dqrobotics_extensions/interfaces/mujoco/DQ_MujocoInterface.h"
#include "dqrobotics_extensions/interfaces/mujoco/DQ_MujocoSceneBuilder.h"
#include "dqrobotics_extensions/interfaces/mujoco/robots/GenericManipulatorRobot.h"
#include <marinholab/sas/core/sas_clock.hpp>
#include <atomic>
#include <cmath>
#include <csignal>
#include <iostream>
#include <string>

using namespace DQ_robotics;
using namespace DQ_robotics_extensions;
using namespace Eigen;
using marinholab::sas::core::Clock;
using BODY = DQ_MujocoSceneBuilder::BODY;
using CAPTURE_AREA = DQ_MujocoInterface::CAPTURE_AREA;
using RENDERER = DQ_MujocoInterface::RENDERER;

static std::atomic_bool kill_this_process(false);

static void sig_int_handler(int)
{
    kill_this_process = true;
}

/// The pose at a position (a pure quaternion), without rotation
static DQ at(const DQ& position)
{
    return 1 + 0.5*E_*position;
}

int main()
{
    std::signal(SIGINT, sig_int_handler);

    //--------------------------------------------------------------------------------------------
    // The scene. set_material(body, metallic, roughness) is only seen in the images of Filament.
    // There is also a list of materials
    //--------------------------------------------------------------------------------------------
    DQ_MujocoSceneBuilder scene("realistic images example");
    scene.add_floor();
    scene.set_material("floor", 0.0, 0.4);
    // A directional light has shadows only around the point of the floor that it looks at: here, the objects
    scene.add_light("sun", -0.8*i_ - 1.5*j_ + 3*k_, DQ(0, 0.4, 0.5, -1), true);

    // The generic robots already have materials for these images
    const DQ_MujocoRobotDescription arm = scene.add_robot(GenericManipulatorRobot::description(), "arm_");

    scene.add_sphere("gold", at(0.45*i_ - 0.35*j_ + 0.08*k_), 0.08, BODY::FREE, {1.0, 0.77, 0.34, 1.0});
    scene.set_material("gold", 1.0, 0.2);
    scene.add_cylinder("steel", at(0.62*i_ - 0.12*j_ + 0.08*k_), 0.06, 0.08, BODY::FREE, {0.75, 0.76, 0.78, 1.0});
    scene.set_material("steel", 1.0, 0.35);
    scene.add_box("plastic", at(0.55*i_ + 0.15*j_ + 0.06*k_), {0.06, 0.06, 0.06}, BODY::FREE, {0.85, 0.12, 0.10, 1.0});
    scene.set_material("plastic", DQ_MujocoSceneBuilder::MATERIAL::GLOSSY_PLASTIC);
    scene.add_sphere("rubber", at(0.38*i_ + 0.38*j_ + 0.07*k_), 0.07, BODY::FREE, {0.12, 0.45, 0.25, 1.0});
    scene.set_material("rubber", DQ_MujocoSceneBuilder::MATERIAL::RUBBER);

    DQ_MujocoInterface mi(DQ_MujocoInterface::RENDERING::WINDOW, "", 1600, 900);
    mi.load_model(scene.build());
    mi.set_panel_visible(DQ_MujocoInterface::PANEL::MESSAGES, false);  // this example has no messages
    mi.reset_simulation("home");
    mi.set_site_frame_view(false);
    mi.set_camera_view({0.25*i_ + 0.32*k_, 1.9, 150, -18});

    //--------------------------------------------------------------------------------------------
    // The same instant with both renderers
    //--------------------------------------------------------------------------------------------
    mi.save_screenshot("realistic_images_classic.png", CAPTURE_AREA::VIEW_3D);
    std::cout << "Saved realistic_images_classic.png" << std::endl;
    const bool filament = DQ_MujocoInterface::is_renderer_available(RENDERER::FILAMENT);
    if (filament)
    {
        mi.set_image_renderer(RENDERER::FILAMENT);
        mi.save_screenshot("realistic_images_filament.png");
        std::cout << "Saved realistic_images_filament.png" << std::endl;
        mi.set_view_mode(DQ_MujocoInterface::VIEW_MODE::REALISTIC);  // the window
        try
        {
            mi.start_recording("realistic_images.mp4", 30);
        }
        catch (const std::runtime_error& e)  // e.g., without ffmpeg
        {
            std::cout << e.what() << std::endl;
        }
    }
    else
        std::cout << "Filament is not available: it needs a library built with DQ_MUJOCO_BUILD_FILAMENT=ON (the default), "
                     "and Vulkan on Linux (e.g., sudo apt install mesa-vulkan-drivers)." << std::endl;

    //--------------------------------------------------------------------------------------------
    // The robot moves around its home configuration
    //--------------------------------------------------------------------------------------------
    const VectorXd q_home = mi.get_joint_positions(arm.joint_names);
    mi.start_simulation();
    Clock clock(0.002);
    clock.init();
    while (!mi.should_close_window() && !kill_this_process)
    {
        const double t = mi.get_simulation_time();
        VectorXd q = q_home;
        q(0) += 0.7*std::sin(2*M_PI*t/8);
        q(1) += 0.15*(1 - std::cos(2*M_PI*t/4));
        mi.set_joint_target_positions(arm.joint_names, q);
        if (t > 8 && mi.is_recording())
        {
            mi.stop_recording();
            std::cout << "Saved realistic_images.mp4" << std::endl;
        }
        clock.update_and_sleep();
    }
}
