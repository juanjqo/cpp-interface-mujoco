/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

/**
Welding example

A manipulator (GenericManipulatorRobot) carries a welding torch along the joint of two steel plates, with sparks
(emit_sparks()), smoke (add_smoke()), and a red-hot seam that is the trail of the torch.

The sparks and the smoke are only drawn. There is no heat, and the plates are not joined: they were fixed from the start.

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

    constexpr double PLATE_TOP = 0.27;    // height of the plates
    constexpr double SEAM_X = 0.52;       // the seam goes along y
    constexpr double SEAM_HALF = 0.16;    // its half length
    constexpr double GAP = 0.006;         // between the torch and the plates
    constexpr double TORCH_LENGTH = 0.15;

    // The scene: a table with two plates, and the arm with a torch
    SceneBuilder scene("welding example");
    scene.add_floor();
    scene.add_light("lamp", 0.3*i_ - 1.0*j_ + 2.5*k_, DQ(0, 0.1, 0.4, -1));
    scene.add_box("table", translation(0.6, 0, 0.13), {0.25, 0.35, 0.13}, BODY::FIXED, {0.35, 0.3, 0.27, 1});
    for (const int side : {-1, 1})
    {
        const std::string plate = side < 0 ? "left_plate" : "right_plate";
        scene.add_box(plate, translation(SEAM_X + side*0.081, 0, PLATE_TOP - 0.005), {0.08, 0.2, 0.005}, BODY::FIXED,
                      {0.45, 0.47, 0.5, 1});
        scene.set_material(plate, SceneBuilder::MATERIAL::BRUSHED_METAL);
    }
    const auto arm = scene.add_robot(GenericManipulatorRobot::description(), "arm_");
    const std::string hand = "arm_link6";
    scene.add_cylinder("torch", translation(0, 0, 0.06 + 0.05), 0.014, 0.05, BODY::FIXED, {0.12, 0.12, 0.13, 1}, 0.1, hand);
    scene.add_cylinder("nozzle", translation(0, 0, 0.06 + 0.12), 0.007, 0.03, BODY::FIXED, {0.8, 0.5, 0.25, 1}, 0.05, hand);
    scene.set_collisions("nozzle", false);
    scene.add_site("torch_tip", translation(0, 0, 0.06 + TORCH_LENGTH), 0.001, {0, 0, 0, 0}, hand);

    Simulator sim;
    sim.load_model(scene.build());
    sim.reset_simulation("home");
    sim.set_site_frame_view(false);
    sim.set_panel_visible(Simulator::PANEL::MESSAGES, false);  // this example has no messages
    sim.set_camera_view({SEAM_X*i_ + (PLATE_TOP + 0.08)*k_, 1.1, 130, -18});

    // Only drawn: the fumes, and the seam, which is red-hot behind the torch
    sim.add_smoke("fumes", "torch_tip", TRAIL_SOURCE::SITE);
    sim.set_smoke_enabled("fumes", false);
    sim.add_reference_frame("bead", 0.001, 0.0005, 0, false);  // it follows the torch on the plates
    sim.add_trail_trajectory("cold seam", "bead", TRAIL_SOURCE::REFERENCE_FRAME, 1000, 0.002, {0.2, 0.2, 0.22, 1}, 7);
    sim.add_trail_trajectory("hot seam", "bead", TRAIL_SOURCE::REFERENCE_FRAME, 25, 0.002, {1.0, 0.35, 0.05, 1}, 7);

    // The kinematics of the arm, up to the tip of the torch
    DQ_SerialManipulatorDH kinematics = GenericManipulatorRobot::kinematics();
    kinematics.set_effector(kinematics.get_effector()*translation(0, 0, TORCH_LENGTH));
    const DQ r = cos(1.4) + j_*sin(1.4);  // the torch points down, a little tilted
    VectorXd q = sim.get_joint_positions(arm.joint_names);

    sim.start_simulation();

    // Control loop at 500 Hz. Each pass: go down, weld, go up and come back
    constexpr double T = 0.002, DOWN = 2, WELD = 9, UP = 1, BACK = 2, PASS = DOWN + WELD + UP + BACK;
    Clock clock(T);
    clock.init();
    bool welding = false;
    double next_sparks = 0;
    DQ correction(0);
    while (!sim.should_close_window() && !kill_this_process)
    {
        const double t = sim.get_simulation_time();
        const double s = std::fmod(t, PASS);
        auto smooth = [](const double& a) { return 0.5 - 0.5*cos(M_PI*std::clamp(a, 0.0, 1.0)); };
        const double y = SEAM_HALF*(s < DOWN + WELD + UP ? -1 + 2*std::clamp((s - DOWN)/WELD, 0.0, 1.0)
                                                         : 1 - 2*smooth((s - DOWN - WELD - UP)/BACK));
        const double height = GAP + 0.1*(s < DOWN ? 1 - smooth(1.6*s/DOWN) : smooth((s - DOWN - WELD)/UP));

        // The weight bends the arm a little, so the desired point moves until the tip is where it must be
        const DQ p_desired = SEAM_X*i_ + y*j_ + (PLATE_TOP + height)*k_;
        const DQ tip = sim.get_site_pose("torch_tip").translation();
        if ((p_desired - tip).q.norm() < 0.02)  // not while it comes from far away
            correction = correction + 3.0*T*(p_desired - tip);
        const DQ x_desired = r + 0.5*E_*(p_desired + correction)*r;
        const DQ x = kinematics.fkm(q);
        VectorXd error = vec8(x_desired - x);
        if ((x_desired + x).q.norm() < error.norm())  // x and -x are the same pose
            error = vec8(-1*x_desired - x);
        VectorXd q_dot = damped_solution(kinematics.pose_jacobian(q), 10.0*error);
        q_dot *= std::min(1.0, 1.5/std::max(1e-9, q_dot.cwiseAbs().maxCoeff()));  // at most 1.5 rad/s
        q += T*q_dot;
        sim.set_joint_target_positions(arm.joint_names, q);

        // The effects, where the torch really is
        const bool was_welding = welding;
        welding = s > DOWN && s < DOWN + WELD;
        if (welding != was_welding)
            sim.set_smoke_enabled("fumes", welding);
        if (welding)
        {
            const DQ bead = tip.q(1)*i_ + tip.q(2)*j_ + (PLATE_TOP + 0.001)*k_;
            sim.set_reference_frame_pose("bead", 1 + 0.5*E_*bead);
            if (!was_welding)
                sim.clear_trails();  // a new seam, without a line from the end of the last one
            if (t >= next_sparks || t < next_sparks - 1)
            {
                sim.emit_sparks(bead + 0.012*i_ + 0.002*k_, k_ + 0.3*i_, 0.08);  // next to the nozzle, which would stop them
                next_sparks = t + 0.02;
            }
        }

        clock.update_and_sleep();
    }
    sim.stop_simulation();
    return 0;
}
