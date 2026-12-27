/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

/**
mobile_manipulator example

A manipulator (GenericManipulatorRobot) mounted on a differential-drive base (GenericDifferentialRobot): the hand
follows a figure of eight of 2.4 x 1.2 m, much larger than the reach of the arm, so the base has to drive too.

A single kinematic controller moves both. It uses the whole-body model of DQ Robotics (DQ_WholeBody) with the wheel
constraint of the base (DQ_DifferentialDriveRobot), so the inputs are the velocities of the two wheels and of the six
joints of the arm. The pose of the hand uses six of these eight degrees of freedom; the other two keep the arm near a
folded configuration, which makes the base follow the hand. With the arm folded, the center of mass stays over the
support polygon of the base (both are drawn): with the arm stretched forward, the robot could tip over.

It also draws the desired path, the trails of the hand and of the base, and the desired and current poses of the hand.

No model file is needed.
*/

#include "mujoco_stage/Simulator.h"
#include "mujoco_stage/SceneBuilder.h"
#include "mujoco_stage/robots/GenericDifferentialRobot.h"
#include "mujoco_stage/robots/GenericManipulatorRobot.h"
#include <dqrobotics/robot_modeling/DQ_WholeBody.h>
#include <marinholab/sas/core/sas_clock.hpp>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <csignal>
#include <iostream>
#include <memory>
#include <vector>

using DQ_robotics::DQ;
using DQ_robotics::DQ_DifferentialDriveRobot;
using DQ_robotics::DQ_HolonomicBase;
using DQ_robotics::DQ_SerialManipulatorDH;
using DQ_robotics::DQ_WholeBody;
using DQ_robotics::i_;
using DQ_robotics::j_;
using DQ_robotics::k_;
using DQ_robotics::E_;
using Eigen::MatrixXd;
using Eigen::VectorXd;
using marinholab::sas::core::Clock;
using mujoco_stage::RobotDescription;
using mujoco_stage::SceneBuilder;
using mujoco_stage::Simulator;
using mujoco_stage::robots::GenericDifferentialRobot;
using mujoco_stage::robots::GenericManipulatorRobot;
using TRAIL_SOURCE = Simulator::TRAIL_SOURCE;

/*********************************************
 * SIGNAL HANDLER
 * *******************************************/

static std::atomic_bool kill_this_process(false);

static void sig_int_handler(int)
{
    kill_this_process = true;
}

/*********************************************
 * HELPERS
 * *******************************************/

constexpr double SAMPLING_TIME = 0.002;  // sampling time of the control loop, in seconds (500 Hz)

/// The pose with the rotation r (a unit quaternion) and the position p (a pure quaternion)
static DQ pose(const DQ& r, const DQ& p)
{
    return r + 0.5*E_*p*r;
}

static DQ rotation(const double& angle, const DQ& axis)
{
    return cos(angle/2) + axis*sin(angle/2);
}

/// x and -x are the same pose: the one that is nearest to the reference
static DQ nearest(const DQ& x, const DQ& reference)
{
    return vec8(x).dot(vec8(reference)) < 0 ? -1*x : x;
}

/// The targets of the joints, at most 0.3 rad from their positions. The controller adds small steps to the targets, so
/// without this limit they would run away while something blocks the joints (e.g., the arm hits an object)
static VectorXd limit_targets(const VectorXd& q_target, const VectorXd& q)
{
    return q_target.cwiseMax((q.array() - 0.3).matrix()).cwiseMin((q.array() + 0.3).matrix());
}

/*********************************************
 * DESIRED POSE OF THE HAND
 * *******************************************/

constexpr double PATH_SPEED = 0.2;  // rad/s: a loop takes 31 s

/// The point of the path at each time, as an angle. It starts slowly, and reaches its speed in a few seconds
static double path_angle(const double& t)
{
    return PATH_SPEED*(t - (1 - std::exp(-t)));
}

/// The direction of the path, as an angle about the vertical axis
static double heading(const double& a)
{
    return std::atan2(cos(2*a), cos(a));
}

static DQ position(const double& a)
{
    return 1.2*sin(a)*i_ + 0.6*sin(2*a)*j_ + (0.6 + 0.1*sin(3*a))*k_;
}

/// The hand points forward, along the path, and down
static DQ desired_pose(const double& t)
{
    const double a = path_angle(t);
    return pose(rotation(heading(a), k_)*rotation(3*M_PI/4, j_), position(a));
}

static DQ desired_pose_derivative(const double& t)
{
    const double h = 1e-4;
    const DQ x = desired_pose(t);
    return (nearest(desired_pose(t + h), x) - nearest(desired_pose(t - h), x))*(1/(2*h));
}

/*********************************************
 * WHOLE-BODY KINEMATIC CONTROLLER
 * *******************************************/

class MobileManipulator
{
public:
    /// @param x_mount Pose of the base of the arm, seen from the mobile base. The configuration of the arm
    ///        at this moment is the folded one, which it keeps when it can
    MobileManipulator(Simulator& sim, const RobotDescription& base,
                      const RobotDescription& arm, const DQ& x_mount)
        : sim_(sim), base_(base), arm_(arm), wheels_(GenericDifferentialRobot::kinematics()),
          body_(whole_body(x_mount)), q_folded_(sim.get_joint_positions(arm.joint_names)), q_target_(q_folded_)
    {
    }

    /// Folds the arm and forgets the previous motion: to call when the simulation is reset
    void restart()
    {
        q_target_ = q_folded_;
        sim_.set_joint_positions(arm_.joint_names, q_target_);
        sim_.set_joint_target_positions(arm_.joint_names, q_target_);
    }

    /// The configuration: x, y and phi of the base, and the joints of the arm
    VectorXd get_configuration() const
    {
        const DQ x_base = sim_.get_base_pose(base_.floating_base);
        const DQ p = x_base.translation(), r = x_base.P();
        VectorXd q(9);
        q << p.q(1), p.q(2), 2*std::atan2(r.q(3), r.q(0)), sim_.get_joint_positions(arm_.joint_names);
        return q;
    }

    DQ get_hand_pose() const
    {
        return body_.fkm(get_configuration());
    }

    /// Moves the hand towards x_desired, which moves with the derivative x_desired_dot
    void update(const DQ& x_desired, const DQ& x_desired_dot)
    {
        const VectorXd q = get_configuration();
        const DQ x = body_.fkm(q);
        // x_desired and -x_desired are the same pose: the error is computed with the nearest one
        const double sign = vec8(x_desired).dot(vec8(x)) < 0 ? -1 : 1;

        // The Jacobian of the whole body has a column for x, y and phi, as if the base could move in any
        // direction. The constraint of the wheels turns them into a column for each wheel.
        const MatrixXd J_body = body_.pose_jacobian(q);
        MatrixXd J(8, 8);
        J << J_body.leftCols(3)*wheels_.constraint_jacobian(q(2)), J_body.rightCols(6);

        // The velocities (u: the two wheels and the six joints) that follow the desired pose, J*u = v, and are the
        // nearest ones to u0, which folds the arm. One radian of a wheel moves the hand much less than one radian of
        // a joint, so the weights let the wheels turn more: without them, the arm stretches instead of driving
        const VectorXd v = sign*vec8(x_desired_dot) + 4.0*vec8(sign*x_desired - x);
        VectorXd u0(8);
        u0 << 0, 0, 1.0*(q_folded_ - q.tail(6));
        const double damping = 0.02;  // near singularities
        VectorXd weights(8);
        weights << 100, 100, VectorXd::Ones(6);
        const MatrixXd WJt = weights.asDiagonal()*J.transpose();
        const MatrixXd A = J*WJt + damping*damping*MatrixXd::Identity(8, 8);
        VectorXd u = u0 + WJt*A.ldlt().solve(v - J*u0);

        // Slower, in the same direction, if a velocity is over its limit
        VectorXd limits(8);
        limits << 12, 12, VectorXd::Constant(6, 2.0);  // rad/s
        u /= std::max(1.0, u.cwiseQuotient(limits).cwiseAbs().maxCoeff());

        sim_.set_joint_target_velocities(base_.joint_names, u.head(2));
        q_target_ = limit_targets(q_target_ + SAMPLING_TIME*u.tail(6), q.tail(6));  // the arm has position actuators
        sim_.set_joint_target_positions(arm_.joint_names, q_target_);
    }

private:
    static DQ_WholeBody whole_body(const DQ& x_mount)
    {
        const auto base = std::make_shared<DQ_HolonomicBase>();
        base->set_frame_displacement(x_mount);
        DQ_WholeBody body(base);
        body.add(std::make_shared<DQ_SerialManipulatorDH>(GenericManipulatorRobot::kinematics()));
        return body;
    }

    Simulator& sim_;
    RobotDescription base_, arm_;
    DQ_DifferentialDriveRobot wheels_;
    DQ_WholeBody body_;
    VectorXd q_folded_;
    VectorXd q_target_;
};


int main()
{
    std::signal(SIGINT, sig_int_handler);

    //--------------------------------------------------------------------------------------------
    // Build the scene
    //--------------------------------------------------------------------------------------------
    SceneBuilder scene("mobile_manipulator");
    scene.add_floor();
    scene.add_light("sun", 4*k_, DQ(0, 0.36, 0, -1), true);

    // The arm is on the top of the base (its site "mount"). The base starts where the hand, with the arm folded, is
    // behind the first point of the path
    const DQ x_mount = pose(DQ(1), 0.15*k_);
    const VectorXd q_folded = (VectorXd(6) << 0, -0.2, 1.9, 0, 3*M_PI/4 - 1.7, 0).finished();
    const double reach = GenericManipulatorRobot::kinematics().fkm(q_folded).translation().q(1);
    const DQ r_start = rotation(heading(0), k_);
    const auto base = scene.add_robot(GenericDifferentialRobot::description(), "mobile_",
                                      pose(r_start, r_start*(-reach*i_)*conj(r_start)));
    const auto arm = scene.add_robot(GenericManipulatorRobot::description(), "arm_", x_mount, base.floating_base);

    Simulator sim;
    sim.load_model(scene.build());
    sim.set_panel_visible(Simulator::PANEL::MESSAGES, false);  // this example has no messages
    sim.reset_simulation("home");
    sim.set_joint_positions(arm.joint_names, q_folded);
    sim.set_joint_target_positions(arm.joint_names, q_folded);
    sim.set_site_frame_view(false);

    //--------------------------------------------------------------------------------------------
    // The desired path, the trails and the frames of the hand
    //--------------------------------------------------------------------------------------------
    std::vector<DQ> path;
    for (int i = 0; i <= 200; i++)
        path.push_back(position(2*M_PI*i/200));
    sim.add_trajectory("path", path, {0.2, 0.8, 1.0, 0.5});
    sim.add_trail_trajectory("hand trail", arm.end_effector_sites.at(0), TRAIL_SOURCE::SITE, 2000, 0.01,
                             {1.0, 0.8, 0.1, 1.0});
    sim.add_trail_trajectory("base trail", base.floating_base, TRAIL_SOURCE::BODY, 2000, 0.01, {0.3, 0.9, 0.3, 0.8});
    sim.add_reference_frame("desired", 0.18, 0.008, 0.4, false);
    sim.add_reference_frame("hand", 0.14, 0.005);
    sim.add_support_polygon(base.floating_base);

    //--------------------------------------------------------------------------------------------
    // Run it in real time
    //--------------------------------------------------------------------------------------------
    MobileManipulator robot(sim, base, arm, x_mount);
    sim.start_simulation();
    double next_print_time = 1.0, previous_time = 0.0;
    Clock clock(SAMPLING_TIME);
    clock.init();
    while (!sim.should_close_window() && !kill_this_process)
    {
        const double t = sim.get_simulation_time();
        if (t < previous_time)  // the simulation was reset (e.g., in the GUI): the controller also starts again
        {
            robot.restart();
            next_print_time = 1.0;
        }
        previous_time = t;

        const DQ x_desired = desired_pose(t);
        robot.update(x_desired, desired_pose_derivative(t));

        const DQ x_hand = robot.get_hand_pose();
        sim.set_reference_frame_pose("desired", x_desired);
        sim.set_reference_frame_pose("hand", x_hand);

        if (t >= next_print_time)
        {
            std::cout << "t = " << t << "  distance from the hand to its desired position: "
                      << 1000*vec4(x_desired.translation() - x_hand.translation()).norm()
                      << " mm, stability margin: " << 1000*sim.get_stability_margin(base.floating_base) << " mm"
                      << std::endl;
            next_print_time += 1.0;
        }
        clock.update_and_sleep();
    }
    sim.stop_simulation();
    return 0;
}
