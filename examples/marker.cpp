/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

/**
Marker example

A manipulator (GenericManipulatorRobot) draws with a marker on a disc that turns. The marker only goes from one side of the disc to the
other: since what a pen draws (add_pen()) stays on the object that it touches, the lines are roses. Each one has another color, and the
marker goes up between them (set_pen_enabled()).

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
using Eigen::Vector4d;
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

struct Rose
{
    double radius;      // of the disc that it covers
    double turns;       // of the marker, from one side to the other and back, for each turn of the disc
    double disc_turns;  // until the line closes
    Vector4d color;
};


int main()
{
    std::signal(SIGINT, sig_int_handler);

    constexpr double X = 0.5;            // the center of the disc
    constexpr double DISC_TOP = 0.25;    // its height
    constexpr double DISC = 0.2;         // its radius
    constexpr double THICKNESS = 0.02;
    constexpr double MARKER = 0.13;      // the length of the marker, from the end of the arm
    constexpr double SPEED = 1.2;        // of the disc, in rad/s
    constexpr double GAP = 0.002;        // between the tip and the disc: it does not need to push it

    // The scene: a disc on a column, and the arm with the marker
    SceneBuilder scene("marker example");
    scene.add_floor();
    scene.add_light("lamp", 0.3*i_ - 1.0*j_ + 2.5*k_, DQ(0, 0.1, 0.4, -1));
    const DQ disc_pose = translation(X, 0, DISC_TOP - 0.5*THICKNESS);
    scene.add_cylinder("column", translation(X, 0, 0.5*(DISC_TOP - THICKNESS)), 0.05, 0.5*(DISC_TOP - THICKNESS), BODY::FIXED,
                       {0.2, 0.21, 0.23, 1});
    scene.add_cylinder("disc", disc_pose, DISC, 0.5*THICKNESS, BODY::KINEMATIC, {0.75, 0.74, 0.7, 1});
    const auto arm = scene.add_robot(GenericManipulatorRobot::description(), "arm_");
    const std::string hand = "arm_link6";
    scene.add_cylinder("marker", translation(0, 0, 0.06 + 0.055), 0.011, 0.055, BODY::FIXED, {0.9, 0.9, 0.92, 1}, 0.03, hand);
    scene.add_cylinder("felt", translation(0, 0, 0.06 + 0.5*(0.11 + MARKER)), 0.004, 0.5*(MARKER - 0.11), BODY::FIXED, {0.1, 0.1, 0.1, 1},
                       0.005, hand);
    scene.add_site("marker_tip", translation(0, 0, 0.06 + MARKER), 0.001, {0, 0, 0, 0}, hand);

    Simulator sim;
    sim.load_model(scene.build());
    sim.set_site_frame_view(false);
    sim.set_camera_view({X*i_ + (DISC_TOP - 0.02)*k_, 1.0, 140, -40});

    const Rose roses[] = {{0.18, 5.0/3, 1.5, {0.10, 0.25, 0.75, 1}},
                          {0.13, 7.0/3, 1.5, {0.80, 0.12, 0.15, 1}},
                          {0.07, 4, 1, {0.05, 0.50, 0.30, 1}}};
    sim.add_pen("ink", "marker_tip", TRAIL_SOURCE::SITE, roses[0].color, 0.004);  // it draws up to 1 cm away from its tip

    // The kinematics of the arm, up to the tip of the marker
    DQ_SerialManipulatorDH kinematics = GenericManipulatorRobot::kinematics();
    kinematics.set_effector(kinematics.get_effector()*translation(0, 0, MARKER));

    // Control loop at 500 Hz
    constexpr double T = 0.002, UP = 0.05, PAUSE = 2.5, LAST_PAUSE = 5.0, MORE = 0.8;
    VectorXd q = sim.get_joint_positions(arm.joint_names);
    std::size_t n = 0;       // the rose that is drawn
    double start = 2*PAUSE;  // when the marker touches the disc
    DQ correction(0);        // the weight bends the arm a little
    sim.start_simulation();

    Clock clock(T);
    clock.init();
    while (!sim.should_close_window() && !kill_this_process)
    {
        const double t = sim.get_simulation_time();
        const Rose& rose = roses[n];
        const double end = start + 2*M_PI*rose.disc_turns/SPEED + 0.06;  // the ends overlap
        const bool draws = t >= start && t < end;
        if (draws != sim.is_pen_enabled("ink"))
            sim.set_pen_enabled("ink", draws);
        if (t > end + (n == 2 ? LAST_PAUSE : MORE))
        {
            n = (n + 1) % 3;
            start = t + PAUSE;
            sim.set_pen_color("ink", roses[n].color);
            if (n == 0)
                sim.clear_pen("ink");  // another drawing
            continue;
        }
        sim.set_body_pose("disc", disc_pose*(std::cos(0.5*SPEED*t) + std::sin(0.5*SPEED*t)*k_));

        // The marker goes along the x axis, and is over the disc when it does not draw. It moves since a little before it draws, and until
        // a little after: a line that starts while the arm accelerates would not close
        const double s = std::clamp(t, start - MORE, end + MORE);
        const double angle = SPEED*rose.turns*(s - start);
        const double x = X + rose.radius*std::cos(angle), vx = s == t ? -rose.radius*SPEED*rose.turns*std::sin(angle) : 0;
        const double above = draws ? 0 : UP*std::min(1.0, 2*(t < start ? start - t : t - end));
        const double z = DISC_TOP + GAP + above;
        const DQ p_desired = x*i_ + z*k_;
        const DQ error = p_desired - sim.get_site_pose("marker_tip").translation();
        if (error.q.norm() < 0.03)  // not while it comes from far away. When it moves to the sides, only its height
            correction = correction + 4.0*T*(s == t ? error.q(3)*k_ : error);

        const DQ x_desired = j_ + 0.5*E_*(p_desired + correction)*j_;  // the marker points down
        const DQ x_now = kinematics.fkm(q);
        const double sign = (x_desired + x_now).q.norm() < (x_desired - x_now).q.norm() ? -1 : 1;  // x and -x are the same pose
        const VectorXd x_dot = 10.0*vec8(sign*x_desired - x_now) + vec8(sign*0.5*E_*(vx*i_)*j_);
        VectorXd q_dot = damped_solution(kinematics.pose_jacobian(q), x_dot);
        q_dot *= std::min(1.0, 2.0/std::max(1e-9, q_dot.cwiseAbs().maxCoeff()));  // at most 2 rad/s
        q += T*q_dot;
        sim.set_joint_target_positions(arm.joint_names, q);

        clock.update_and_sleep();
    }
    sim.stop_simulation();
    return 0;
}
