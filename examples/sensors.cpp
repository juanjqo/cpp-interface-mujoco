/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

/**
Sensors example.

Builds a scene with sensors, and reads them in real time:
  - the generic quadruped, whose model has an IMU (its imu_site), with a touch sensor added to each
    foot and a rangefinder under its trunk, looking down. It bobs up and down with its legs: the IMU
    measures the acceleration, the feet share its weight, and the rangefinder measures the height.
  - the generic manipulator, with a force/torque sensor added to its wrist (its last link). It moves
    its wrist joint: the sensor measures the weight of the last link, in the frame of the sensor.

The sensors are read with get_imu_orientation(), get_imu_linear_acceleration(), get_touch(),
get_range() and get_wrench(), by the names of their sites.
*/

#include "mujoco_stage/Simulator.h"
#include "mujoco_stage/SceneBuilder.h"
#include "mujoco_stage/robots/GenericManipulatorRobot.h"
#include "mujoco_stage/robots/GenericQuadrupedRobot.h"
#include <marinholab/sas/core/sas_clock.hpp>
#include <atomic>
#include <cmath>
#include <csignal>
#include <iomanip>
#include <iostream>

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
using mujoco_stage::robots::GenericQuadrupedRobot;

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

    //--------------------------------------------------------------------------------------------
    // The scene, with the sensors
    //--------------------------------------------------------------------------------------------
    SceneBuilder scene("sensors example");
    scene.add_floor();
    scene.add_light("sun", 3*k_, DQ(0, 0.36, 0, -1), true);

    const RobotDescription dog = scene.add_robot(GenericQuadrupedRobot::description(), "dog_");
    const std::vector<std::string> legs = {"FL", "FR", "RL", "RR"};
    for (const auto& leg : legs)  // a box around each foot (0.15 m below the knee)
        scene.add_touch_sensor(leg + "_touch", 1 + 0.5*E_*(-0.15*k_), {0.04, 0.04, 0.04}, "dog_" + leg + "_calf");
    const DQ down = i_;  // 180 degrees about x: the z axis of the rangefinder points down
    scene.add_rangefinder("height", down + 0.5*E_*(-0.05*k_)*down, dog.floating_base);

    const RobotDescription arm = scene.add_robot(GenericManipulatorRobot::description(), "arm_",
                                                 1 + 0.5*E_*(-1.0*j_));
    scene.add_force_torque_sensor("wrist", DQ(1), "arm_link6");

    Simulator sim;
    sim.load_model(scene.build());
    sim.set_panel_visible(Simulator::PANEL::MESSAGES, false);  // this example has no messages
    sim.reset_simulation("home");
    sim.set_site_frame_view(false);

    std::cout << "Sensors:";
    for (const auto& name : sim.get_sensor_names())
        std::cout << " " << name;
    std::cout << std::endl;

    //--------------------------------------------------------------------------------------------
    // Run it in real time
    //--------------------------------------------------------------------------------------------
    sim.start_simulation();
    const VectorXd q_arm_home = sim.get_joint_positions(arm.joint_names);
    Clock clock(0.002);  // control loop at 500 Hz
    clock.init();
    double next_print_time = 0.5;
    std::cout << std::fixed << std::setprecision(2);
    while (!sim.should_close_window() && !kill_this_process)
    {
        const double t = sim.get_simulation_time();

        // The quadruped bobs up and down (hips and knees together), and the arm turns its wrist
        const double hip = 0.6 + 0.2*sin(3.0*t);
        VectorXd q_dog(8);
        for (int i = 0; i < 4; i++)
            q_dog.segment(2*i, 2) << hip, -2.0*hip;
        sim.set_joint_target_positions(dog.joint_names, q_dog);
        VectorXd q_arm = q_arm_home;
        q_arm(4) = q_arm_home(4) + 0.8*sin(1.0*t);
        sim.set_joint_target_positions(arm.joint_names, q_arm);

        if (t >= next_print_time)
        {
            const DQ a = sim.get_imu_linear_acceleration(dog.imu_site);
            const DQ wrench = sim.get_wrench("wrist");
            std::cout << "t = " << t
                      << "  IMU acceleration: (" << a.q(1) << ", " << a.q(2) << ", " << a.q(3) << ") m/s^2"
                      << "  feet:";
            for (const auto& leg : legs)
                std::cout << " " << sim.get_touch(leg + "_touch");
            std::cout << " N  height: " << sim.get_range("height") << " m"
                      << "  wrist force: (" << wrench.q(1) << ", " << wrench.q(2) << ", " << wrench.q(3) << ") N"
                      << std::endl;
            next_print_time += 0.5;
        }

        clock.update_and_sleep();
    }
    sim.stop_simulation();
    return 0;
}
