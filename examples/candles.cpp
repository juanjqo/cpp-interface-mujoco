/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

/**
Candles example

A manipulator (GenericManipulatorRobot) carries a torch, whose flame (add_flame()) lights five candles, one by one. A candle
lights up when the tip of the torch reaches its wick, wherever the arm really is. Then they go out, little by little
(set_flame_intensity()), and the arm starts again.

The flames are only drawn: there is no heat, and the candles do not get shorter.

No model file is needed.
*/

#include "mujoco_stage/Simulator.h"
#include "mujoco_stage/SceneBuilder.h"
#include "mujoco_stage/robots/GenericManipulatorRobot.h"
#include <marinholab/sas/core/sas_clock.hpp>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <csignal>
#include <string>
#include <vector>

using DQ_robotics::DQ;
using DQ_robotics::DQ_SerialManipulatorDH;
using DQ_robotics::i_;
using DQ_robotics::j_;
using DQ_robotics::k_;
using DQ_robotics::E_;
using Eigen::MatrixXd;
using Eigen::VectorXd;
using marinholab::sas::core::Clock;
using mujoco_stage::SceneBuilder;
using mujoco_stage::Simulator;
using mujoco_stage::robots::GenericManipulatorRobot;
using BODY = SceneBuilder::BODY;
using TRAIL_SOURCE = Simulator::TRAIL_SOURCE;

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

/// J^T (J J^T + damping^2 I)^-1 v: the least squares solution of J*u = v, which is damped near singularities
static VectorXd damped_solution(const MatrixXd& J, const VectorXd& v, const double& damping = 0.02)
{
    const MatrixXd A = J*J.transpose() + damping*damping*MatrixXd::Identity(J.rows(), J.rows());
    return J.transpose()*A.ldlt().solve(v);
}


int main()
{
    std::signal(SIGINT, sig_int_handler);

    constexpr double TABLE_TOP = 0.16;
    constexpr double TORCH_LENGTH = 0.17;
    constexpr double RADIUS = 0.55;             // the candles are on an arc around the arm
    constexpr double LIGHTING_DISTANCE = 0.03;  // between the tip of the torch and the wick
    const std::vector<double> angles = {-0.7, -0.35, 0.0, 0.35, 0.7};
    const std::vector<double> heights = {0.10, 0.15, 0.20, 0.15, 0.10};

    // The scene: a table with the candles, and the arm with the torch
    SceneBuilder scene("candles example");
    scene.add_floor();
    scene.add_light("lamp", 0.3*i_ - 1.0*j_ + 2.5*k_, DQ(0, 0.1, 0.4, -1));
    scene.add_box("table", translation(0.52, 0, 0.5*TABLE_TOP), {0.2, 0.5, 0.5*TABLE_TOP}, BODY::FIXED, {0.35, 0.22, 0.14, 1});
    std::vector<DQ> wicks;
    for (std::size_t n = 0; n < angles.size(); n++)
    {
        const double x = RADIUS*cos(angles[n]), y = RADIUS*sin(angles[n]), top = TABLE_TOP + heights[n];
        const std::string candle = "candle_" + std::to_string(n + 1);
        scene.add_cylinder(candle, translation(x, y, TABLE_TOP + 0.5*heights[n]), 0.02, 0.5*heights[n], BODY::FIXED,
                           {0.93, 0.9, 0.8, 1});
        scene.add_cylinder(candle + "_wick", translation(x, y, top + 0.005), 0.0015, 0.005, BODY::FIXED, {0.1, 0.1, 0.1, 1});
        scene.set_collisions(candle + "_wick", false);
        wicks.push_back(x*i_ + y*j_ + (top + 0.01)*k_);
    }
    const auto arm = scene.add_robot(GenericManipulatorRobot::description(), "arm_");
    const std::string hand = "arm_link6";
    scene.add_cylinder("torch", translation(0, 0, 0.06 + 0.5*TORCH_LENGTH), 0.008, 0.5*TORCH_LENGTH, BODY::FIXED,
                       {0.4, 0.26, 0.15, 1}, 0.1, hand);
    scene.set_collisions("torch", false);
    scene.add_site("torch_tip", translation(0, 0, 0.06 + TORCH_LENGTH), 0.001, {0, 0, 0, 0}, hand);

    Simulator sim;
    sim.load_model(scene.build());
    sim.reset_simulation("home");
    sim.set_site_frame_view(false);
    sim.set_panel_visible(Simulator::PANEL::MESSAGES, false);  // this example has no messages
    sim.set_camera_view({0.38*i_ + 0.3*k_, 1.35, 160, -20});

    // The flames, which are only drawn. Those of the candles are not lit yet
    sim.add_flame("torch", "torch_tip", TRAIL_SOURCE::SITE, 0.6, 0.035);
    for (std::size_t n = 0; n < wicks.size(); n++)
    {
        const std::string candle = "candle_" + std::to_string(n + 1);
        sim.add_flame(candle, candle + "_wick", TRAIL_SOURCE::BODY, 0.5, 0.025);
        sim.set_flame_enabled(candle, false);
    }

    // The kinematics of the arm, up to the tip of the torch
    DQ_SerialManipulatorDH kinematics = GenericManipulatorRobot::kinematics();
    kinematics.set_effector(kinematics.get_effector()*translation(0, 0, TORCH_LENGTH));
    VectorXd q = sim.get_joint_positions(arm.joint_names);

    sim.start_simulation();

    // Control loop at 500 Hz. For each candle: come from the previous one, go down, wait and go up
    constexpr double T = 0.002, COME = 1.5, DOWN = 0.6, WAIT = 0.4, UP = 0.6, EACH = COME + DOWN + WAIT + UP;
    constexpr double BURN = 2, GO_OUT = 2;
    const double all = EACH*static_cast<double>(wicks.size());
    Clock clock(T);
    clock.init();
    double previous_s = 0;
    while (!sim.should_close_window() && !kill_this_process)
    {
        const double s = std::fmod(sim.get_simulation_time(), all + BURN + GO_OUT);
        auto smooth = [](const double& a) { return 0.5 - 0.5*cos(M_PI*std::clamp(a, 0.0, 1.0)); };

        // The desired position of the tip, next to the wick, with the torch tilted outwards
        const std::size_t n = std::min(static_cast<std::size_t>(s/EACH), wicks.size() - 1);
        const double of_candle = s - EACH*static_cast<double>(n);
        const std::size_t previous = n > 0 ? n - 1 : wicks.size() - 1;
        const double come = smooth(of_candle/COME);
        double height = 0.012 + 0.1*(1 - smooth((of_candle - COME)/DOWN) + smooth((of_candle - COME - DOWN - WAIT)/UP));
        if (n == 0)
            height += 0.1*sin(M_PI*come);  // it comes back over the other candles
        const double angle = angles[previous] + come*(angles[n] - angles[previous]);
        const double top = wicks[previous].q(3) + come*(wicks[n].q(3) - wicks[previous].q(3));
        const DQ outwards = cos(angle)*i_ + sin(angle)*j_;
        const DQ p_desired = (RADIUS - 0.012)*outwards + (top + height)*k_;
        const DQ r_desired = (cos(angle/2) + k_*sin(angle/2))*(cos(3*M_PI/8) + j_*sin(3*M_PI/8));

        const DQ x_desired = r_desired + 0.5*E_*p_desired*r_desired;
        const DQ x = kinematics.fkm(q);
        VectorXd error = vec8(x_desired - x);
        if ((x_desired + x).q.norm() < error.norm())  // x and -x are the same pose
            error = vec8(-1*x_desired - x);
        VectorXd q_dot = damped_solution(kinematics.pose_jacobian(q), 10.0*error);
        q_dot *= std::min(1.0, 1.5/std::max(1e-9, q_dot.cwiseAbs().maxCoeff()));  // at most 1.5 rad/s
        q += T*q_dot;
        sim.set_joint_target_positions(arm.joint_names, q);

        // A candle lights up when the torch, where it really is, reaches its wick. At the end they go out
        const DQ tip = sim.get_site_pose("torch_tip").translation();
        const double intensity = 0.5*std::clamp((all + BURN + GO_OUT - s)/GO_OUT, 0.0, 1.0);  // 0.5 until they go out
        for (std::size_t c = 0; c < wicks.size(); c++)
        {
            const std::string candle = "candle_" + std::to_string(c + 1);
            if (s < previous_s)  // it starts again
                sim.set_flame_enabled(candle, false);
            else if (c == n && s < all && (tip - wicks[c]).q.norm() < LIGHTING_DISTANCE)
                sim.set_flame_enabled(candle, true);
            sim.set_flame_intensity(candle, intensity);
        }
        previous_s = s;

        clock.update_and_sleep();
    }
    sim.stop_simulation();
    return 0;
}
