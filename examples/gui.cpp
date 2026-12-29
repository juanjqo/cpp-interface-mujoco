/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

/**
GUI example.

Shows the GUI of the viewer with a scene built in code: an arm of the robots
library, a quadruped (with the IMU of its model), a rangefinder, a camera, and a few free objects. Try:
  - Scene panel, or a click in the 3D view: select a body (e.g., "dog_trunk", which highlights the
    whole quadruped) to see its pose (position and rotation) in the Properties panel, and
    follow it with the camera. Escape clears the selection. The tree also has the joints, sites,
    cameras, lights and sensors: select "arm_joint2" to see its axis.
  - Ctrl + drag in the 3D view: right drag moves the selected body (with Shift: horizontally), left
    drag rotates it. Lift the crate, or push the quadruped and watch its controller respond.
  - Gizmo (toolbar in the 3D view, or W and E): place the selected body with handles. Select
    "arm_base" to move the whole arm. Or type exact values in the Pose fields of the Properties
    panel, and move the joints with their sliders in the Joints panel. The navigation gizmo (top-right corner) shows the axes of
    the world: click an axis to look along it, or drag it to turn the camera.
  - Add menu: a site (a primitive without physics) on the selected body, e.g., on "arm_link3". Move it
    with the gizmo, or drop it on another body in the Scene panel. Del removes it. Also sensors, e.g.,
    a force/torque sensor on "arm_link6", and cameras.
  - Joints and Sensors panels: the joint positions within their limits, and the values of the
    IMU of the quadruped and of the rangefinder.
  - Plots panel: the tracking error of the arm, given by the program with plot(). Right-click a joint
    or a sensor in its panel to plot it too.
  - Messages panel: what happened, given by the program with log_message(), the window and MuJoCo. Drop the
    crate from the table to see a warning.
  - Cappy, the capybara in the corner of the 3D view: it says some of the messages of the program, given with
    show_assistant_message(). A click on it gives a tip. If you do not see it, make the window larger: it needs some room.
  - Visualization panel: contact forces, joint axes, frames, labels, ...
  - Menu bar: pause, step and reset the simulation (or Space, Right and Backspace), and look
    through the camera of the scene (Camera menu), or see its images in a window (View > Camera windows).

The program keeps commanding the robots while the simulation is paused: the commands are applied
when it runs again.

No model file is needed.
*/

#include "mujoco_stage/Simulator.h"
#include "mujoco_stage/SceneBuilder.h"
#include "mujoco_stage/robots/GenericManipulatorRobot.h"
#include "mujoco_stage/robots/GenericQuadrupedRobot.h"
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
using mujoco_stage::SceneBuilder;
using mujoco_stage::Simulator;
using mujoco_stage::robots::GenericManipulatorRobot;
using mujoco_stage::robots::GenericQuadrupedRobot;
using BODY = SceneBuilder::BODY;

/*********************************************
 * SIGNAL HANDLER
 * *******************************************/

static std::atomic_bool kill_this_process(false);

static void sig_int_handler(int)
{
    kill_this_process = true;
}

static DQ translation(const double& x, const double& y, const double& z)
{
    return 1 + 0.5*E_*(x*i_ + y*j_ + z*k_);
}


int main()
{
    std::signal(SIGINT, sig_int_handler);

    if (!Simulator::is_gui_available())
    {
        std::cerr << "This build of the library has no GUI (MUJOCO_STAGE_BUILD_GUI=OFF)." << std::endl;
        return 1;
    }

    //--------------------------------------------------------------------------------------------
    // Build the scene
    //--------------------------------------------------------------------------------------------
    SceneBuilder scene("gui example");
    scene.add_floor();
    scene.add_light("sun", 3*k_, DQ(0, 0.36, 0, -1), true);
    scene.add_box("table", translation(0.6, 0, 0.2), {0.25, 0.25, 0.2}, BODY::FIXED, {0.55, 0.4, 0.3, 1});
    scene.add_box("crate", translation(0.6, 0.1, 0.45), {0.04, 0.04, 0.04}, BODY::FREE, {0.85, 0.55, 0.2, 1}, 0.2);
    scene.add_sphere("ball", translation(0.55, -0.12, 0.45), 0.04, BODY::FREE, {0.3, 0.55, 0.85, 1}, 0.1);

    const DQ r_dog = cos(M_PI/4) + k_*sin(M_PI/4);  // the quadruped faces +y
    const auto arm = scene.add_robot(GenericManipulatorRobot::description(), "arm_", translation(0, 0, 0));
    const auto dog = scene.add_robot(GenericQuadrupedRobot::description(), "dog_",
                                     r_dog + 0.5*E_*(-0.7*j_)*r_dog);
    scene.add_rangefinder("range", translation(0.6, 0, 1.2)*i_);  // above the table, its z axis down
    scene.add_camera("overview", SceneBuilder::look_at(1.6*i_ + 1.2*j_ + 1.1*k_, 0.2*i_ - 0.2*j_ + 0.2*k_));

    //--------------------------------------------------------------------------------------------
    // Show it with the GUI, and run it in real time
    //--------------------------------------------------------------------------------------------
    Simulator sim(Simulator::DISPLAY::WINDOW, "", 1600, 960);
    sim.load_model(scene.build());
    sim.reset_simulation("home");  // every robot at its home configuration, where it was placed
    sim.set_site_frame_view(false);
    sim.set_panel_visible(Simulator::PANEL::ASSISTANT, true);  // Cappy: only an editor has it from the start
    sim.start_simulation();

    const VectorXd q_arm_home = sim.get_joint_positions(arm.joint_names);
    sim.log_message("The arm and the quadruped are moving");
    bool crate_on_table = true;
    Clock clock(0.002);  // control loop at 500 Hz
    clock.init();
    while (!sim.should_close_window() && !kill_this_process)
    {
        const double t = sim.get_simulation_time();

        // The arm sweeps its first two joints; the quadruped rocks its trunk
        VectorXd q_arm = q_arm_home;
        q_arm(0) = 0.8*sin(0.5*t);
        q_arm(1) = q_arm_home(1) + 0.3*sin(0.7*t);
        sim.set_joint_target_positions(arm.joint_names, q_arm);
        sim.plot("tracking error of the arm (rad)", q_arm - sim.get_joint_positions(arm.joint_names));
        const double front_hip = 0.6 + 0.25*sin(2.0*t);
        const double rear_hip  = 0.6 - 0.25*sin(2.0*t);
        VectorXd q_dog(8);
        q_dog << front_hip, -2.0*front_hip, front_hip, -2.0*front_hip,
                 rear_hip,  -2.0*rear_hip,  rear_hip,  -2.0*rear_hip;
        sim.set_joint_target_positions(dog.joint_names, q_dog);

        // A message when something happens, not in each iteration
        const bool on_table = sim.get_body_pose("crate").translation().q(3) > 0.4;
        if (crate_on_table && !on_table)
            sim.show_assistant_message("The crate fell off the table", Simulator::MESSAGE::WARNING);
        crate_on_table = on_table;

        clock.update_and_sleep();
    }
    sim.stop_simulation();
    return 0;
}
