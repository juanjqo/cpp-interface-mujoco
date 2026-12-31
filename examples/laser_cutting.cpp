/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

/**
Laser cutting example

A manipulator (GenericManipulatorRobot) cuts a square out of a plate with a laser (add_laser()). The smoke and the sparks come out
where the laser hits (get_laser_point()), and the piece falls when the square is closed.

The laser is only drawn. The piece was apart from the start: a weld holds it, and the program releases it. A pen (add_pen()) draws the
cut on the plate.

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

    constexpr double X = 0.5;             // the center of the plate
    constexpr double PLATE_TOP = 0.3;     // its height
    constexpr double THICKNESS = 0.004;
    constexpr double PLATE = 0.17;        // half of its side
    constexpr double PIECE = 0.07;        // half of the side of the piece
    constexpr double CUT = PIECE + 0.0015; // the line is on the plate, not on the piece
    constexpr double PIECE_MASS = 0.3;
    constexpr double HEAD_LENGTH = 0.13;
    constexpr double GAP = 0.07;          // between the head and the plate

    // The scene: a plate on four legs, made of a piece and what surrounds it, and the arm with the head of the laser
    SceneBuilder scene("laser cutting example");
    scene.add_floor();
    scene.add_light("lamp", 0.3*i_ - 1.0*j_ + 2.5*k_, DQ(0, 0.1, 0.4, -1));
    scene.add_box("table", translation(X, 0, 0.05), {0.22, 0.22, 0.05}, BODY::FIXED, {0.2, 0.21, 0.23, 1});
    const Eigen::Vector4d steel(0.45, 0.47, 0.5, 1);
    const double z = PLATE_TOP - 0.5*THICKNESS, border = 0.5*(PLATE - PIECE), middle = 0.5*(PLATE + PIECE);
    for (const int side : {-1, 1})
    {
        const std::string name = side < 0 ? "a" : "b";
        scene.add_box("plate_x_" + name, translation(X + side*middle, 0, z), {border, PLATE, 0.5*THICKNESS}, BODY::FIXED, steel);
        scene.add_box("plate_y_" + name, translation(X, side*middle, z), {PIECE, border, 0.5*THICKNESS}, BODY::FIXED, steel);
        for (const std::string plate : {"plate_x_", "plate_y_"})
            scene.set_collisions(plate + name, false);  // the piece fits exactly
        for (const int other : {-1, 1})
            scene.add_box("leg_" + name + (other < 0 ? "a" : "b"),
                          translation(X + side*(PLATE - 0.01), other*(PLATE - 0.01), 0.5*(0.1 + PLATE_TOP - THICKNESS)),
                          {0.008, 0.008, 0.5*(PLATE_TOP - THICKNESS - 0.1)}, BODY::FIXED, {0.2, 0.21, 0.23, 1});
    }
    scene.add_box("piece", translation(X, 0, z), {PIECE, PIECE, 0.5*THICKNESS}, BODY::FREE, steel, PIECE_MASS);
    scene.add_weld("uncut", "piece", "world");
    const auto arm = scene.add_robot(GenericManipulatorRobot::description(), "arm_");
    const std::string hand = "arm_link6";
    scene.add_cylinder("head", translation(0, 0, 0.06 + 0.045), 0.02, 0.045, BODY::FIXED, {0.12, 0.12, 0.13, 1}, 0.1, hand);
    scene.add_cylinder("nozzle", translation(0, 0, 0.06 + 0.11), 0.008, 0.02, BODY::FIXED, {0.8, 0.5, 0.25, 1}, 0.05, hand);
    scene.add_site("head_tip", translation(0, 0, 0.06 + HEAD_LENGTH), 0.001, {0, 0, 0, 0}, hand);

    Simulator sim;
    sim.load_model(scene.build());
    sim.set_site_frame_view(false);
    sim.set_panel_visible(Simulator::PANEL::MESSAGES, false);  // this example has no messages
    sim.set_camera_view({X*i_ + (PLATE_TOP - 0.02)*k_, 1.0, 140, -22});

    // Only drawn: the laser, and what it makes where it hits
    sim.add_laser("laser", "head_tip", TRAIL_SOURCE::SITE, 0.6);
    sim.add_reference_frame("cut", 0.001, 0.0005, 0, false);
    sim.add_smoke("fumes", "cut", TRAIL_SOURCE::REFERENCE_FRAME, 0.25, 0.015, 1.8);
    sim.add_pen("cold cut", "head_tip", TRAIL_SOURCE::SITE, {0.03, 0.03, 0.03, 1}, 0.003, 2*GAP);
    sim.add_trail_trajectory("hot cut", "cut", TRAIL_SOURCE::REFERENCE_FRAME, 12, 0.002, {1.0, 0.45, 0.1, 1}, 4);

    // The kinematics of the arm, up to the tip of the head
    DQ_SerialManipulatorDH kinematics = GenericManipulatorRobot::kinematics();
    kinematics.set_effector(kinematics.get_effector()*translation(0, 0, HEAD_LENGTH));

    // Control loop at 500 Hz. Each pass: go to the corner, cut the four sides, wait and start again
    constexpr double T = 0.002, START = 2, SIDE = 2.2, END = START + 4*SIDE, PASS = END + 2.5;
    VectorXd q;
    DQ correction(0);
    bool cutting = false;
    double next_sparks = 0;
    auto start = [&]() {
        sim.set_laser_enabled("laser", false);
        sim.set_pen_enabled("cold cut", false);
        sim.set_smoke_enabled("fumes", false);
        sim.reset_simulation("home");
        sim.clear_trails();
        sim.set_weld_enabled("uncut", true);
        sim.set_external_wrench("piece", 9.81*PIECE_MASS*k_);  // its weight would bend the weld
        q = sim.get_joint_positions(arm.joint_names);
        correction = DQ(0);
        cutting = false;
        next_sparks = 0;
    };
    start();
    sim.start_simulation();

    Clock clock(T);
    clock.init();
    while (!sim.should_close_window() && !kill_this_process)
    {
        const double t = sim.get_simulation_time();
        if (t > PASS)
        {
            start();
            continue;
        }
        // The corners, and the point of the square at this instant
        static constexpr double CORNERS[5][2] = {{1, -1}, {1, 1}, {-1, 1}, {-1, -1}, {1, -1}};
        const double s = std::clamp((t - START)/SIDE, 0.0, 3.999999);
        const int side = static_cast<int>(s);
        const double u = t >= END ? 1 : 0.5 - 0.5*std::cos(M_PI*(s - side));  // it stops in the corners
        const double du = t < START || t >= END ? 0 : 0.5*M_PI*std::sin(M_PI*(s - side))/SIDE;  // its derivative
        const double *from = CORNERS[side], *to = CORNERS[side + 1];
        const double x = X + CUT*((1 - u)*from[0] + u*to[0]);
        const double y = CUT*((1 - u)*from[1] + u*to[1]);
        const DQ velocity = CUT*du*((to[0] - from[0])*i_ + (to[1] - from[1])*j_);

        // The weight bends the arm a little, so the desired point moves until the laser hits where it must, before cutting
        const DQ p_desired = x*i_ + y*j_ + (PLATE_TOP + GAP)*k_;
        const DQ tip = sim.get_site_pose("head_tip").translation();
        const DQ hit = sim.get_laser_point("laser");  // also while it is off
        const DQ missing = (x - hit.q(1))*i_ + (y - hit.q(2))*j_ + (PLATE_TOP + GAP - tip.q(3))*k_;
        if (t < START && missing.q.norm() < 0.03)  // not while it comes from far away
            correction = correction + 4.0*T*missing;
        const DQ x_desired = j_ + 0.5*E_*(p_desired + correction)*j_;  // the head points down
        const DQ x_now = kinematics.fkm(q);
        const double sign = (x_desired + x_now).q.norm() < (x_desired - x_now).q.norm() ? -1 : 1;  // x and -x are the same pose
        const VectorXd x_dot = 10.0*vec8(sign*x_desired - x_now) + vec8(sign*0.5*E_*velocity*j_);
        VectorXd q_dot = damped_solution(kinematics.pose_jacobian(q), x_dot);
        q_dot *= std::min(1.0, 1.5/std::max(1e-9, q_dot.cwiseAbs().maxCoeff()));  // at most 1.5 rad/s
        q += T*q_dot;
        sim.set_joint_target_positions(arm.joint_names, q);

        // The effects, where the laser hits
        const bool was_cutting = cutting;
        cutting = t > START && t < END;
        if (cutting)
            sim.set_reference_frame_pose("cut", 1 + 0.5*E_*(hit + 0.0005*k_));
        if (cutting != was_cutting)
        {
            sim.set_laser_enabled("laser", cutting);
            sim.set_pen_enabled("cold cut", cutting);
            sim.set_smoke_enabled("fumes", cutting);
            if (cutting)
                sim.clear_trails();  // without a line from the last place
            else
            {
                sim.set_weld_enabled("uncut", false);  // the square is closed
                sim.set_external_wrench("piece", DQ(0));
            }
        }
        if (cutting && t >= next_sparks)
        {
            sim.emit_sparks(hit - (THICKNESS + 0.002)*k_, -1*k_, 0.06, 2.0);  // below the plate
            next_sparks = t + 0.02;
        }

        clock.update_and_sleep();
    }
    sim.stop_simulation();
    return 0;
}
