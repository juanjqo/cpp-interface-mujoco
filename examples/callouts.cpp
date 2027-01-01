/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2027 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Explains a demo, as in a video: a title, and callouts that appear one by one. Each one is a text on the screen with a line to a part
// of the scene, which it follows while the arm moves and the camera turns.
//
//   ./callouts                 with the fonts of the library
//   ./callouts MyFont.ttf      the callouts, with the font of a file

#include <mujoco_stage/SceneBuilder.h>
#include <mujoco_stage/Simulator.h>
#include <mujoco_stage/robots/GenericManipulatorRobot.h>
#include <algorithm>
#include <cmath>
#include <exception>
#include <format>
#include <iostream>
#include <string>
#include <vector>

using DQ_robotics::E_;
using DQ_robotics::i_;
using DQ_robotics::j_;
using DQ_robotics::k_;
using Eigen::VectorXd;
using mujoco_stage::SceneBuilder;
using mujoco_stage::Simulator;
using mujoco_stage::robots::GenericManipulatorRobot;

int main(int argc, char** argv)
{
    try
    {
        SceneBuilder scene("callouts");
        scene.add_floor();
        scene.add_light("light", 3*k_ - i_, 0.3*i_ - k_);
        const auto robot = scene.add_robot(GenericManipulatorRobot::description(), "arm_");
        scene.add_box("crate", 1 + 0.5*E_*(0.35*i_ + 0.85*j_ + 0.1*k_), {0.1, 0.1, 0.1}, SceneBuilder::BODY::FREE, {0.85, 0.5, 0.2, 1});
        const std::string tip = robot.end_effector_sites.at(0);

        Simulator sim;
        sim.set_window_maximized(true);
        sim.load_model(scene.build());
        sim.reset_simulation("home");
        using PANEL = Simulator::PANEL;
        for (const PANEL& panel : {PANEL::SCENE, PANEL::PROPERTIES, PANEL::JOINTS, PANEL::SENSORS, PANEL::VISUALIZATION, PANEL::PROFILER,
                                   PANEL::MESSAGES, PANEL::VIEW_MODES, PANEL::TOOLS})
            sim.set_panel_visible(panel, false);
        sim.set_headlight_intensity(0.6);

        // The places go from the top left corner of the view, (0, 0), to the bottom right one, (1, 1)
        using SOURCE = Simulator::TRAIL_SOURCE;
        sim.add_screen_text("title", "What is in this demo?", {0.5, 0.07}, 56);
        sim.add_callout("robot", "arm_base", SOURCE::BODY, "Robot arm\n6 joints", {0.17, 0.25}, 36);
        sim.set_callout_with_children("robot", true);  // the whole robot, and not only its base
        sim.add_callout("tip", tip, SOURCE::SITE, "", {0.82, 0.25}, 36, {1.0, 0.8, 0.2, 1.0});
        sim.add_callout("crate", "crate", SOURCE::BODY, "Crate", {0.82, 0.75}, 36, {0.5, 0.9, 1.0, 1.0});
        // One of the library, or a file
        using FONT = Simulator::FONT;
        sim.set_screen_text_font("title", FONT::CONDENSED);
        sim.set_callout_font("tip", FONT::MONO);  // its letters have the same width, so the text does not move while the number changes
        if (argc > 1)
            for (const std::string& name : sim.get_callout_names())
                sim.set_callout_font(name, argv[1]);

        // How they look. The first color is that of the callout, and the line and the text have those of the style, unless they have others
        using STYLE = Simulator::CALLOUT_STYLE;
        const std::vector<STYLE> styles = {STYLE::FRAME, STYLE::CARD, STYLE::UNDERLINE, STYLE::LABEL};
        sim.set_callout_line_color("crate", {1.0, 1.0, 1.0, 0.8});

        const VectorXd q_home = sim.get_joint_positions(robot.joint_names);
        sim.run(500, [&]()
        {
            const double t = sim.get_simulation_time();
            VectorXd q = q_home;
            q(0) += 0.6*std::sin(0.8*t);
            q(1) += 0.25*std::sin(1.1*t);
            sim.set_joint_target_positions(robot.joint_names, q);
            sim.set_camera_view({0.4*k_, 2.4, 120 + 15*std::sin(0.3*t), -18});

            // One after another
            sim.set_callout_visible("robot", t > 1.5);
            sim.set_callout_visible("tip", t > 3);
            sim.set_callout_visible("crate", t > 4.5);
            // Another style every 5 seconds
            const STYLE style = styles.at(static_cast<std::size_t>(std::max(t - 3, 0.0)/5) % styles.size());
            for (const std::string& name : sim.get_callout_names())
                sim.set_callout_style(name, style);
            const double height = sim.get_site_pose(tip).translation().q(3);
            sim.set_callout_text("tip", std::format("End effector\nheight: {:.2f} m", height));
        });
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << std::endl;
        return 1;
    }
    return 0;
}
