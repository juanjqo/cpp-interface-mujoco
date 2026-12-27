/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/


/**
Realistic images example.

The generic manipulator moves over some objects, made of metal, plastic and rubber (set_material()). The program
writes the same instant with both renderers, realistic_images_classic.png and realistic_images_filament.png, and
then a video of 8 seconds with Filament, realistic_images.mp4 (it needs ffmpeg). The window shows it too: the buttons
in the top-right corner of the 3D view change how it is drawn (VIEW_MODE::REALISTIC is the last one).

Filament needs a library built with MUJOCO_STAGE_BUILD_FILAMENT (the default), and Vulkan on Linux. Without it, only the first image
is written.
*/

#include "mujoco_stage/Simulator.h"
#include "mujoco_stage/SceneBuilder.h"
#include "mujoco_stage/robots/GenericManipulatorRobot.h"
#include <marinholab/sas/core/sas_clock.hpp>
#include <atomic>
#include <cmath>
#include <csignal>
#include <iostream>
#include <string>

using DQ_robotics::DQ;
using DQ_robotics::i_;
using DQ_robotics::j_;
using DQ_robotics::k_;
using DQ_robotics::E_;
using Eigen::VectorXd;
using marinholab::sas::core::Clock;
using mujoco_stage::RobotDescription;
using mujoco_stage::SceneBuilder;
using mujoco_stage::Simulator;
using mujoco_stage::robots::GenericManipulatorRobot;
using BODY = SceneBuilder::BODY;
using CAPTURE_AREA = Simulator::CAPTURE_AREA;
using RENDERER = Simulator::RENDERER;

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
    SceneBuilder scene("realistic images example");
    scene.add_floor();
    scene.set_material("floor", 0.0, 0.4);
    // A directional light has shadows only around the point of the floor that it looks at: here, the objects
    scene.add_light("sun", -0.8*i_ - 1.5*j_ + 3*k_, DQ(0, 0.4, 0.5, -1), true);

    // The generic robots already have materials for these images
    const RobotDescription arm = scene.add_robot(GenericManipulatorRobot::description(), "arm_");

    scene.add_sphere("gold", at(0.45*i_ - 0.35*j_ + 0.08*k_), 0.08, BODY::FREE, {1.0, 0.77, 0.34, 1.0});
    scene.set_material("gold", 1.0, 0.2);
    scene.add_cylinder("steel", at(0.62*i_ - 0.12*j_ + 0.08*k_), 0.06, 0.08, BODY::FREE, {0.75, 0.76, 0.78, 1.0});
    scene.set_material("steel", 1.0, 0.35);
    scene.add_box("plastic", at(0.55*i_ + 0.15*j_ + 0.06*k_), {0.06, 0.06, 0.06}, BODY::FREE, {0.85, 0.12, 0.10, 1.0});
    scene.set_material("plastic", SceneBuilder::MATERIAL::GLOSSY_PLASTIC);
    scene.add_sphere("rubber", at(0.38*i_ + 0.38*j_ + 0.07*k_), 0.07, BODY::FREE, {0.12, 0.45, 0.25, 1.0});
    scene.set_material("rubber", SceneBuilder::MATERIAL::RUBBER);

    Simulator sim(Simulator::DISPLAY::WINDOW, "", 1600, 900);
    sim.load_model(scene.build());
    sim.set_panel_visible(Simulator::PANEL::MESSAGES, false);  // this example has no messages
    sim.reset_simulation("home");
    sim.set_site_frame_view(false);
    sim.set_camera_view({0.25*i_ + 0.32*k_, 1.9, 150, -18});

    //--------------------------------------------------------------------------------------------
    // The same instant with both renderers
    //--------------------------------------------------------------------------------------------
    sim.save_screenshot("realistic_images_classic.png", CAPTURE_AREA::VIEW_3D);
    std::cout << "Saved realistic_images_classic.png" << std::endl;
    const bool filament = Simulator::is_renderer_available(RENDERER::FILAMENT);
    if (filament)
    {
        sim.set_image_renderer(RENDERER::FILAMENT);
        sim.save_screenshot("realistic_images_filament.png");
        std::cout << "Saved realistic_images_filament.png" << std::endl;
        sim.set_view_mode(Simulator::VIEW_MODE::REALISTIC);  // the window
        try
        {
            sim.start_recording("realistic_images.mp4", 30);
        }
        catch (const std::runtime_error& e)  // e.g., without ffmpeg
        {
            std::cout << e.what() << std::endl;
        }
    }
    else
        std::cout << "Filament is not available: it needs a library built with MUJOCO_STAGE_BUILD_FILAMENT=ON (the default), "
                     "and Vulkan on Linux (e.g., sudo apt install mesa-vulkan-drivers)." << std::endl;

    //--------------------------------------------------------------------------------------------
    // The robot moves around its home configuration
    //--------------------------------------------------------------------------------------------
    const VectorXd q_home = sim.get_joint_positions(arm.joint_names);
    sim.start_simulation();
    Clock clock(0.002);
    clock.init();
    while (!sim.should_close_window() && !kill_this_process)
    {
        const double t = sim.get_simulation_time();
        VectorXd q = q_home;
        q(0) += 0.7*std::sin(2*M_PI*t/8);
        q(1) += 0.15*(1 - std::cos(2*M_PI*t/4));
        sim.set_joint_target_positions(arm.joint_names, q);
        if (t > 8 && sim.is_recording())
        {
            sim.stop_recording();
            std::cout << "Saved realistic_images.mp4" << std::endl;
        }
        clock.update_and_sleep();
    }
}
