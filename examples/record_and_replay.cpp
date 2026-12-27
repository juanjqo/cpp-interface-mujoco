/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

/**
Record and replay example.

It has two independent parts, which could be two programs:
  1. record(): an arm knocks down a wall of boxes, and the simulation is recorded in a file (.mjrec). There is no window, and
     the simulation is stepped, so it takes less time than what is simulated.
  2. replay(): reads the file, which has the model and the state of each step. It knows nothing about the scene of the
     first part: it says what the recording has, reads its signals with the same functions as in a simulation, writes them
     in a .csv file, and shows it in the window: first in real time, and then the strongest hit in slow motion.
     After that, the bar below the 3D view goes to any instant.

Usage:
    ./record_and_replay                    # record record_and_replay.mjrec, and replay it
    ./record_and_replay experiment.mjrec   # replay any recording, e.g., one of Capture > Record the simulation
*/

#include "mujoco_stage/Simulator.h"
#include "mujoco_stage/SceneBuilder.h"
#include "mujoco_stage/robots/GenericManipulatorRobot.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <exception>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

using DQ_robotics::DQ;
using DQ_robotics::DQ_SerialManipulatorDH;
using DQ_robotics::i_;
using DQ_robotics::j_;
using DQ_robotics::k_;
using DQ_robotics::E_;
using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;
using mujoco_stage::RobotDescription;
using mujoco_stage::SceneBuilder;
using mujoco_stage::Simulator;
using mujoco_stage::robots::GenericManipulatorRobot;
using BODY = SceneBuilder::BODY;

/*********************************************
 * SIGNAL HANDLER
 * *******************************************/

static std::atomic_bool kill_this_process(false);

static void sig_int_handler(int)
{
    kill_this_process = true;
}

/*********************************************
 * 1. RECORD
 * *******************************************/

/// The pose with the rotation r (a unit quaternion) and the position p (a pure quaternion)
static DQ pose(const DQ& r, const DQ& p)
{
    return r + 0.5*E_*p*r;
}

/// The joints that put the hand of the robot at a pose (inverse kinematics, with damped least squares)
static VectorXd inverse_kinematics(const DQ_SerialManipulatorDH& kinematics, VectorXd q, DQ x_desired)
{
    for (int i = 0; i < 500; i++)
    {
        const DQ x = kinematics.fkm(q);
        if (vec8(x_desired).dot(vec8(x)) < 0)
            x_desired = -1*x_desired;  // x and -x are the same pose: the nearest one
        const MatrixXd J = kinematics.pose_jacobian(q);
        const MatrixXd A = J*J.transpose() + 1e-4*MatrixXd::Identity(8, 8);
        q += 0.2*J.transpose()*A.ldlt().solve(vec8(x_desired - x));
    }
    return q;
}

static void record(const std::string& file)
{
    // The scene: the robot, with a force/torque sensor and a hand on its last link, and the wall
    SceneBuilder scene("record and replay example");
    scene.add_floor();
    scene.add_light("sun", 3*k_, DQ(0, 0.36, 0, -1), true);
    const RobotDescription arm = scene.add_robot(GenericManipulatorRobot::description(), "arm_");
    const DQ hand_position = 0.10*k_;  // seen from the last link
    scene.add_box("hand", pose(DQ(1), hand_position), {0.03, 0.03, 0.06}, BODY::FIXED, {0.2, 0.5, 0.9, 1.0}, 0.3, "arm_link6");
    scene.add_force_torque_sensor("wrist", pose(DQ(1), -0.06*k_), "hand");

    const double half_size = 0.04;
    for (int row = 0; row < 5; row++)
        for (int column = 0; column < 4; column++)
        {
            const DQ position = (0.42 + 2.05*half_size*column)*i_ + half_size*(2*row + 1)*k_;
            scene.add_box("box_" + std::to_string(row) + "_" + std::to_string(column), pose(DQ(1), position),
                          Vector3d::Constant(half_size), BODY::FREE, {0.95, 0.35 + 0.12*row, 0.2, 1.0}, 0.1);
        }

    Simulator sim(Simulator::DISPLAY::HEADLESS);
    sim.load_model(scene.build());
    sim.reset_simulation("home");
    sim.add_trail_trajectory("path of the hand", "hand", Simulator::TRAIL_SOURCE::BODY);  // it is also recorded

    // The hand points down, and the first joint moves it through the wall, from one side to the other and back
    DQ_SerialManipulatorDH kinematics = GenericManipulatorRobot::kinematics();
    kinematics.set_effector(pose(DQ(1), hand_position));
    const VectorXd q_wall = inverse_kinematics(kinematics, sim.get_joint_positions(arm.joint_names),
                                               pose(j_, 0.54*i_ + 0.22*k_));
    auto q_desired = [&](const double& t) {
        VectorXd q = q_wall;
        q(0) -= 1.2*std::cos(M_PI*std::clamp((t - 1.0)/1.5, 0.0, 2.0));  // still in the first second, and in the last one
        return q;
    };
    sim.set_joint_positions(arm.joint_names, q_desired(0));

    const auto start = std::chrono::steady_clock::now();
    const double duration = 5.0;
    sim.start_state_recording(file);
    while (sim.get_simulation_time() < duration && !kill_this_process)
    {
        const VectorXd q = q_desired(sim.get_simulation_time());
        sim.set_joint_target_positions(arm.joint_names, q);
        sim.plot("error of the first joint (rad)", q(0) - sim.get_joint_positions(arm.joint_names)(0));  // recorded too
        sim.trigger_next_simulation_step();
    }
    sim.stop_state_recording();

    const std::chrono::duration<double> elapsed_time = std::chrono::steady_clock::now() - start;
    std::cout << "Recorded " << sim.get_simulation_time() << " s of simulation in " << elapsed_time.count() << " s: "
              << std::filesystem::absolute(file).string() << " ("
              << static_cast<double>(std::filesystem::file_size(file))/1e6 << " MB)" << std::endl;
}

/*********************************************
 * 2. REPLAY
 * *******************************************/

/// Shows the recording until an instant. Returns false if there is nothing more to do: the window was closed, or
/// "Continue from here" was clicked in it, so that it is a simulation again.
static bool play_until(Simulator& sim, const double& time)
{
    sim.start_simulation();
    while (sim.get_replay_time() < time)
    {
        if (sim.should_close_window() || kill_this_process || !sim.is_replaying())
            return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return true;
}

static void replay(const std::string& file)
{
    Simulator sim(Simulator::DISPLAY::WINDOW, "", 1920, 1080);
    sim.load_state_recording(file);  // instead of load_model(): the file has the model

    // What it has
    const double duration = sim.get_replay_duration();
    const std::vector<std::string> joints = sim.get_joint_names(true);
    const std::vector<std::string> sensors = sim.get_sensor_names();
    std::cout << "The recording has " << duration << " s, " << joints.size() << " joints and " << sensors.size()
              << " sensors" << std::endl;

    // Its values are read as in a simulation. All the steps, as fast as possible, to find the largest value of the first sensor
    double largest_value = 0.0, time_of_largest_value = 0.0;
    while (!sensors.empty() && sim.get_replay_time() < duration)
    {
        sim.trigger_next_simulation_step();
        const double value = sim.get_sensor_data(sensors.front()).norm();
        if (value > largest_value)
        {
            largest_value = value;
            time_of_largest_value = sim.get_replay_time();
        }
    }
    if (!sensors.empty())
        std::cout << "The largest value of the sensor \"" << sensors.front() << "\" is " << largest_value << ", at t = "
                  << time_of_largest_value << " s" << std::endl;

    // Any instant
    sim.set_replay_time(duration/2);
    std::cout << "The joints at t = " << sim.get_replay_time() << " s: " << sim.get_joint_positions(joints).transpose()
              << std::endl;

    // All the signals in a file, e.g., for Python or MATLAB
    const std::string csv_file = std::filesystem::path(file).replace_extension(".csv").string();
    Simulator::export_state_recording(file, csv_file);
    std::cout << "Its signals are in " << std::filesystem::absolute(csv_file).string() << std::endl;

    // Show it, with plots that were not in the recorded simulation
    if (!joints.empty())
        sim.plot_joint(joints.front());
    if (!sensors.empty())
        sim.plot_sensor(sensors.front());
    sim.log_message("Replaying the recording in real time");
    sim.reset_simulation();  // to its beginning
    if (!play_until(sim, duration))
        return;
    if (!sensors.empty())
    {
        sim.log_message("The largest value of " + sensors.front() + ", 10 times slower");
        sim.set_replay_time(time_of_largest_value - 0.1);
        sim.set_replay_speed(0.1);
        if (!play_until(sim, std::min(duration, time_of_largest_value + 0.3)))
            return;
        sim.set_replay_speed(1);
    }

    // From here on, the user has the control
    sim.stop_simulation();
    sim.log_message("Use the bar below the 3D view to go to any instant");
    while (!sim.should_close_window() && !kill_this_process)
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
}


int main(int argc, char** argv)
{
    std::signal(SIGINT, sig_int_handler);
    std::cout << std::fixed << std::setprecision(3);
    try
    {
        std::string file = "record_and_replay.mjrec";
        if (argc > 1)
            file = argv[1];
        else
            record(file);
        if (!kill_this_process)
            replay(file);
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << std::endl;
        return 1;
    }
    return 0;
}
