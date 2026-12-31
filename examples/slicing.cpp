/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

/**
Slicing example

A manipulator (GenericManipulatorRobot) cuts a watermelon in slices with a knife. When the edge reaches the board, cut_object() divides the
watermelon with the plane of the blade: the slice is then another object, with its mass and its contacts, and falls. After the last one,
reset_simulation() makes the watermelon whole again.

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

/// From 0 to 1, starting and ending at rest
static double smooth(const double& s)
{
    const double x = std::clamp(s, 0.0, 1.0);
    return x*x*(3 - 2*x);
}


int main()
{
    std::signal(SIGINT, sig_int_handler);

    constexpr double X = 0.48;           // the center of the board
    constexpr double BOARD = 0.12;       // the height of its top
    constexpr double RADIUS = 0.07;      // of the watermelon, which is LENGTH long to each side
    constexpr double LENGTH = 0.13;
    constexpr double RAIL = 0.012;       // two rails keep it from rolling
    constexpr double KNIFE = 0.21;       // from the end of the arm to the edge
    constexpr int SLICES = 7;
    constexpr double THICKNESS = 0.027;  // of each one

    // The scene: a watermelon on a board, and the arm with the knife, whose blade has no collisions
    SceneBuilder scene("slicing example");
    scene.add_floor();
    scene.add_light("lamp", 0.3*i_ + 1.0*j_ + 2.5*k_, DQ(0, 0.1, -0.4, -1));
    scene.add_box("table", translation(X, 0, 0.5*(BOARD - 0.02)), {0.15, 0.32, 0.5*(BOARD - 0.02)}, BODY::FIXED, {0.25, 0.26, 0.28, 1});
    scene.add_box("board", translation(X, 0, BOARD - 0.01), {0.14, 0.31, 0.01}, BODY::FIXED, {0.76, 0.58, 0.38, 1});
    for (const double side : {-1, 1})
        scene.add_box(side < 0 ? "rail" : "other_rail", translation(X + 0.04*side, -0.02, BOARD + 0.5*RAIL), {0.005, 0.12, 0.5*RAIL},
                      BODY::FIXED, {0.60, 0.44, 0.27, 1});
    const double center = BOARD + RAIL + std::sqrt(RADIUS*RADIUS - 0.035*0.035);  // it rests on the edges of the rails
    scene.add_sphere("watermelon", translation(X, 0, center), RADIUS, BODY::FREE, {0.10, 0.36, 0.13, 1}, 1.5);
    scene.set_shape("watermelon", SceneBuilder::SITE_SHAPE::ELLIPSOID, {RADIUS, LENGTH, RADIUS});
    const auto arm = scene.add_robot(GenericManipulatorRobot::description(), "arm_");
    const std::string hand = "arm_link6";
    scene.add_box("handle", translation(0, 0, 0.06 + 0.02), {0.035, 0.012, 0.02}, BODY::FIXED, {0.12, 0.12, 0.13, 1}, 0.03, hand);
    scene.add_box("blade", translation(0, 0, 0.06 + 0.5*(0.04 + KNIFE)), {0.10, 0.001, 0.5*(KNIFE - 0.04)}, BODY::FIXED,
                  {0.80, 0.82, 0.85, 1}, 0.05, hand);
    scene.set_collisions("blade", false);
    scene.add_site("edge", translation(0, 0, 0.06 + KNIFE), 0.001, {0, 0, 0, 0}, hand);

    Simulator sim;
    sim.load_model(scene.build());
    sim.set_site_frame_view(false);
    sim.set_camera_view({X*i_ + 0.2*k_, 0.95, -145, -22});

    // The kinematics of the arm, up to the edge of the knife
    DQ_SerialManipulatorDH kinematics = GenericManipulatorRobot::kinematics();
    kinematics.set_effector(kinematics.get_effector()*translation(0, 0, KNIFE));

    // Control loop at 500 Hz
    constexpr double T = 0.002, START = 2.0, PERIOD = 2.2, LAST_PAUSE = 4.0;
    constexpr double UP = BOARD + 2*RADIUS + 0.06, DOWN = BOARD + RAIL + 0.002;  // heights of the edge
    VectorXd q = sim.get_joint_positions(arm.joint_names);
    int slices = 0;
    double previous = -START;
    sim.start_simulation();

    Clock clock(T);
    clock.init();
    while (!sim.should_close_window() && !kill_this_process)
    {
        const double t = sim.get_simulation_time() - START;
        if (t > SLICES*PERIOD + LAST_PAUSE)
        {
            sim.reset_simulation();  // another watermelon
            continue;
        }
        if (t < previous)  // it was reset, here or in the window
        {
            q = sim.get_joint_positions(arm.joint_names);
            slices = 0;
        }
        previous = t;
        // Each slice: it goes over its place, down through the watermelon, and up
        const int n = std::clamp(static_cast<int>(std::floor(t/PERIOD)), 0, SLICES - 1);
        const double s = t - n*PERIOD;
        auto place = [&](const int& k) { return LENGTH - THICKNESS*(k + 1); };
        const double y = place(std::max(0, n - 1)) + (place(n) - place(std::max(0, n - 1)))*smooth(s/0.5);
        const double z = UP + (DOWN - UP)*(smooth((s - 0.5)/0.8) - smooth((s - 1.4)/0.8));
        const DQ edge = sim.get_site_pose("edge");
        if (slices == n && s > 1.3)
        {
            // The plane of the blade, whose normal points to the slice
            const DQ normal = rotation(edge)*j_*conj(rotation(edge));
            const std::string slice = sim.cut_object("watermelon", normal + E_*dot(translation(edge), normal), {0.86, 0.16, 0.18, 1});
            if (!slice.empty())
                sim.set_base_twist(slice, -1.5*i_ + E_*(0.12*j_), Simulator::REFERENCE_FRAME::BODY_FRAME);  // the knife pushes it to the side
            slices++;
        }

        const DQ x_desired = j_ + 0.5*E_*(X*i_ + y*j_ + z*k_)*j_;  // the knife points down
        const DQ x = kinematics.fkm(q);
        const double sign = (x_desired + x).q.norm() < (x_desired - x).q.norm() ? -1 : 1;  // x and -x are the same pose
        VectorXd q_dot = damped_solution(kinematics.pose_jacobian(q), 12.0*vec8(sign*x_desired - x));
        q_dot *= std::min(1.0, 2.5/std::max(1e-9, q_dot.cwiseAbs().maxCoeff()));  // at most 2.5 rad/s
        q += T*q_dot;
        sim.set_joint_target_positions(arm.joint_names, q);

        clock.update_and_sleep();
    }
    sim.stop_simulation();
    return 0;
}
