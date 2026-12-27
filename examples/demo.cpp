/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

/**
demo example

Several robots of the robots library in a warehouse (the asset environment_warehouse_a), each one with its own controller:
  - a humanoid (GenericHumanoidRobot, modeled as the Unitree G1) bends its knees and turns its waist while
    its hands draw circles. Its joints are driven by torques, with a joint PD in the motors
    (set_joint_motor_commands). Its support polygon and its center of mass are drawn
  - two manipulators follow a circle and a figure of eight, with the kinematic control of the pose of
    their end effectors, with DQ Robotics
  - two quadrupeds trot around them, in opposite directions
  - a mobile manipulator (an arm on a differential-drive base) drives at their side while its hand follows a figure of
    eight. A single controller moves the wheels and the arm (see the mobile_manipulator example). The long yellow line
    is its distance sensor, and a floating window shows what the camera of its hand sees

It also shows reference frames (the desired and the current poses), the desired paths (add_trajectory) and the
trails of the hands, the end effectors, the quadrupeds and the mobile base (add_trail_trajectory). The Plots panel
of the GUI shows the errors of the controllers of the manipulators, the velocities of the wheels of the mobile
manipulator, and the stability margin of the humanoid (plot).

The window is drawn with the realistic images (Filament), if they are available. Without a GPU they are slow:
./demo classic uses the renderer of MuJoCo.

No model file is needed.
*/

#include "mujoco_stage/Simulator.h"
#include "mujoco_stage/SceneBuilder.h"
#include "mujoco_stage/robots/GenericDifferentialRobot.h"
#include "mujoco_stage/robots/GenericHumanoidRobot.h"
#include "mujoco_stage/robots/GenericManipulatorRobot.h"
#include "mujoco_stage/robots/GenericQuadrupedRobot.h"
#include <dqrobotics/robot_modeling/DQ_WholeBody.h>
#include <marinholab/sas/core/sas_clock.hpp>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <csignal>
#include <functional>
#include <iostream>
#include <memory>
#include <string>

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
using Eigen::Vector4d;
using Eigen::VectorXd;
using marinholab::sas::core::Clock;
using mujoco_stage::RobotDescription;
using mujoco_stage::SceneBuilder;
using mujoco_stage::Simulator;
using mujoco_stage::robots::GenericDifferentialRobot;
using mujoco_stage::robots::GenericHumanoidRobot;
using mujoco_stage::robots::GenericManipulatorRobot;
using mujoco_stage::robots::GenericQuadrupedRobot;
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

/// The points of a closed path, a function of an angle, seen from a frame
static std::vector<DQ> sample_path(const DQ& frame, const std::function<DQ(double)>& path)
{
    std::vector<DQ> points;
    for (int i = 0; i <= 100; i++)
        points.push_back((frame*pose(DQ(1), path(2*M_PI*i/100))).translation());
    return points;
}

/// J^T (J J^T + damping^2 I)^-1 v: the least squares solution of J*u = v, which is damped near singularities
static VectorXd damped_solution(const MatrixXd& J, const VectorXd& v, const double& damping = 0.02)
{
    const MatrixXd A = J*J.transpose() + damping*damping*MatrixXd::Identity(J.rows(), J.rows());
    return J.transpose()*A.ldlt().solve(v);
}

/// The targets of the joints, at most 0.3 rad from their positions. The controllers add small steps to the targets, so
/// without this limit they would run away while something blocks the joints (e.g., the robot fell on its arm)
static VectorXd limit_targets(const VectorXd& q_target, const VectorXd& q)
{
    return q_target.cwiseMax((q.array() - 0.3).matrix()).cwiseMin((q.array() + 0.3).matrix());
}

/*********************************************
 * MANIPULATOR: KINEMATIC CONTROL OF THE POSE
 * *******************************************/

class Manipulator
{
public:
    /// @param path Position of the end effector, seen from the base, as a function of an angle
    Manipulator(Simulator& sim, const RobotDescription& robot, const std::string& name,
                const DQ& x_base, const std::function<DQ(double)>& path)
        : sim_(sim), robot_(robot), name_(name), x_base_(x_base), path_(path),
          kinematics_(GenericManipulatorRobot::kinematics())
    {
        restart();
        kinematics_.set_reference_frame(x_base*kinematics_.get_reference_frame());
        sim.add_trajectory(name + " path", sample_path(x_base, path), {0.2, 0.8, 1.0, 0.5});
        sim.add_trail_trajectory(name + " trail", robot.end_effector_sites.at(0), TRAIL_SOURCE::SITE, 400, 0.002,
                                 {1.0, 0.8, 0.1, 1.0});
        sim.add_reference_frame(name + " desired", 0.18, 0.008, 0.4, false);
        sim.add_reference_frame(name, 0.14, 0.005);
    }

    /// Forgets the previous motion: to call when the simulation is reset
    void restart()
    {
        q_target_ = sim_.get_joint_positions(robot_.joint_names);
    }

    void update(const double& t)
    {
        // The desired pose: the end effector points forward and down, and rolls while it follows the path
        const DQ r = rotation(3*M_PI/4, j_)*rotation(0.8*sin(0.7*t), k_);
        DQ x_desired = x_base_*pose(r, path_(0.8*t));

        // Kinematic control: J*q_dot = gain*(x_desired - x)
        const VectorXd q = sim_.get_joint_positions(robot_.joint_names);
        const DQ x = kinematics_.fkm(q);
        if (vec8(x_desired).dot(vec8(x)) < 0)
            x_desired = -1*x_desired;  // x and -x are the same pose: the nearest one
        const VectorXd q_dot = damped_solution(kinematics_.pose_jacobian(q), 10.0*vec8(x_desired - x));
        q_target_ = limit_targets(q_target_ + SAMPLING_TIME*q_dot.cwiseMax(-2.0).cwiseMin(2.0), q);
        sim_.set_joint_target_positions(robot_.joint_names, q_target_);

        sim_.set_reference_frame_pose(name_ + " desired", x_desired);
        sim_.set_reference_frame_pose(name_, x);
        sim_.plot(name_ + ": pose error", vec8(x_desired - x).norm());
    }

private:
    Simulator& sim_;
    RobotDescription robot_;
    std::string name_;
    DQ x_base_;
    std::function<DQ(double)> path_;
    DQ_SerialManipulatorDH kinematics_;
    VectorXd q_target_;
};

/*********************************************
 * MOBILE MANIPULATOR: WHOLE-BODY KINEMATIC CONTROL
 * *******************************************/

class MobileManipulator
{
public:
    /// The base of the arm, seen from the mobile base: on its top
    static DQ mount()
    {
        return pose(DQ(1), 0.15*k_);
    }

    /// The arm folded, with its hand in front of the base
    static VectorXd folded_arm()
    {
        return (VectorXd(6) << 0, -0.2, 1.9, 0, 3*M_PI/4 - 1.7, 0).finished();
    }

    /// The pose of the base with the hand at the beginning of the path, when the arm is folded
    static DQ initial_base_pose(const DQ& center)
    {
        const double reach = GenericManipulatorRobot::kinematics().fkm(folded_arm()).translation().q(1);
        const DQ r = rotation(heading(0), k_);
        return pose(r, center - reach*r*i_*conj(r));
    }

    /// @param center Of the figure of eight that the hand follows, on the ground
    MobileManipulator(Simulator& sim, const RobotDescription& base,
                      const RobotDescription& arm, const DQ& center)
        : sim_(sim), base_(base), arm_(arm), center_(center), wheels_(GenericDifferentialRobot::kinematics()),
          body_(whole_body())
    {
        restart();
        sim.add_trajectory("mobile path", sample_path(pose(DQ(1), center), position), {0.2, 0.8, 1.0, 0.5});
        sim.add_trail_trajectory("mobile hand trail", arm.end_effector_sites.at(0), TRAIL_SOURCE::SITE, 1200, 0.005,
                                 {1.0, 0.8, 0.1, 1.0});
        sim.add_trail_trajectory("mobile base trail", base.floating_base, TRAIL_SOURCE::BODY, 600, 0.01,
                                 {0.9, 0.6, 0.3, 0.8});
        sim.add_reference_frame("mobile desired", 0.18, 0.008, 0.4, false);
        sim.add_reference_frame("mobile hand", 0.14, 0.005);
    }

    /// Folds the arm and forgets the previous motion: to call when the simulation is reset
    void restart()
    {
        q_target_ = folded_arm();
        sim_.set_joint_positions(arm_.joint_names, q_target_);
        sim_.set_joint_target_positions(arm_.joint_names, q_target_);
    }

    void update(const double& t)
    {
        // The configuration: x, y and phi of the base, and the joints of the arm
        const DQ x_base = sim_.get_base_pose(base_.floating_base);
        const DQ p = x_base.translation(), r = x_base.P();
        VectorXd q(9);
        q << p.q(1), p.q(2), 2*std::atan2(r.q(3), r.q(0)), sim_.get_joint_positions(arm_.joint_names);

        // The desired pose and its derivative. Both change their sign to be near the current pose
        const DQ x = body_.fkm(q);
        const auto desired_pose = [&](const double& time) {
            const DQ x_desired = this->desired_pose(time);
            return vec8(x_desired).dot(vec8(x)) < 0 ? -1*x_desired : x_desired;
        };
        const DQ x_desired = desired_pose(t);
        const VectorXd x_desired_dot = vec8(desired_pose(t + 1e-4) - desired_pose(t - 1e-4))/2e-4;

        // The Jacobian: the constraint of the wheels turns the columns of x, y and phi into one for each wheel
        const MatrixXd J_body = body_.pose_jacobian(q);
        MatrixXd J(8, 8);
        J << J_body.leftCols(3)*wheels_.constraint_jacobian(q(2)), J_body.rightCols(6);

        // The velocities of the wheels and of the arm that follow the desired pose, near the ones that fold the arm.
        // The scale lets the wheels turn more than the joints
        VectorXd to_folded(8), scale(8);
        to_folded << 0, 0, folded_arm() - q.tail(6);
        scale << 10, 10, VectorXd::Ones(6);
        const VectorXd v = x_desired_dot + 4.0*vec8(x_desired - x) - J*to_folded;
        const VectorXd u = to_folded + scale.cwiseProduct(damped_solution(J*scale.asDiagonal(), v));

        const VectorXd wheels = u.head(2).cwiseMax(-12.0).cwiseMin(12.0);
        sim_.set_joint_target_velocities(base_.joint_names, wheels);
        sim_.plot("wheels of the mobile manipulator (rad/s)", wheels);
        q_target_ = limit_targets(q_target_ + SAMPLING_TIME*u.tail(6).cwiseMax(-2.0).cwiseMin(2.0), q.tail(6));
        sim_.set_joint_target_positions(arm_.joint_names, q_target_);

        sim_.set_reference_frame_pose("mobile desired", x_desired);
        sim_.set_reference_frame_pose("mobile hand", x);
    }

private:
    /// The direction of the path, as an angle about the vertical axis
    static double heading(const double& a)
    {
        return std::atan2(std::cos(2*a), std::cos(a));
    }

    /// The path, seen from its center, as a function of an angle
    static DQ position(const double& a)
    {
        return 1.1*std::sin(a)*i_ + 0.55*std::sin(2*a)*j_ + (0.6 + 0.1*std::sin(3*a))*k_;
    }

    /// The hand points forward, along the path, and down
    DQ desired_pose(const double& t) const
    {
        const double a = 0.25*(t - (1 - std::exp(-t)));  // it starts slowly
        return pose(rotation(heading(a), k_)*rotation(3*M_PI/4, j_), center_ + position(a));
    }

    static DQ_WholeBody whole_body()
    {
        const auto base = std::make_shared<DQ_HolonomicBase>();
        base->set_frame_displacement(mount());
        DQ_WholeBody body(base);
        body.add(std::make_shared<DQ_SerialManipulatorDH>(GenericManipulatorRobot::kinematics()));
        return body;
    }

    Simulator& sim_;
    RobotDescription base_, arm_;
    DQ center_;
    DQ_DifferentialDriveRobot wheels_;
    DQ_WholeBody body_;
    VectorXd q_target_;
};

/*********************************************
 * QUADRUPED: TROT ALONG A CIRCLE
 * *******************************************/

class Quadruped
{
public:
    /// @param radius Of the circle, around the origin of the world
    /// @param direction 1: counterclockwise, seen from above. -1: clockwise
    Quadruped(Simulator& sim, const RobotDescription& robot, const double& radius,
              const double& direction, const Vector4d& color)
        : sim_(sim), robot_(robot), radius_(radius), direction_(direction)
    {
        sim.add_trail_trajectory(robot.floating_base + " trail", robot.floating_base, TRAIL_SOURCE::BODY, 600, 0.01, color);
        sim.add_reference_frame(robot.floating_base, 0.2, 0.006, 1.0, false);
    }

    void update(const double& t)
    {
        // Steer towards the tangent of the circle, and back to it if the robot is inside or outside
        const DQ x = sim_.get_base_pose(robot_.floating_base);
        sim_.set_reference_frame_pose(robot_.floating_base, x);
        const VectorXd p = x.translation().vec3();
        const VectorXd forward = (x.P()*i_*conj(x.P())).vec3();
        const double distance = std::hypot(p(0), p(1));
        const double tangent = std::atan2(p(1), p(0)) + direction_*M_PI/2;
        const double heading = tangent + direction_*std::clamp(1.5*(distance - radius_), -0.8, 0.8);
        const double error = std::remainder(heading - std::atan2(forward(1), forward(0)), 2*M_PI);
        const double turn = std::clamp(direction_*0.04 + 0.25*error, -0.09, 0.09);

        // The legs in diagonal pairs move out of phase. The steps of one side are longer, to turn.
        VectorXd q(8);
        for (int leg = 0; leg < 4; leg++)  // FL, FR, RL, RR
        {
            const bool is_left = leg % 2 == 0;
            const bool is_first_pair = leg == 0 || leg == 3;
            const double step = std::min(1.0, t)*(STEP + (is_left ? -turn : turn));
            const double phase = std::fmod(t/PERIOD + (is_first_pair ? 0.0 : 0.5), 1.0);
            double foot_x, foot_z = -HEIGHT;
            if (phase < STANCE)  // on the ground: it moves backwards, which pushes the robot forwards
                foot_x = step*(0.5 - phase/STANCE);
            else                 // in the air
            {
                const double s = (phase - STANCE)/(1 - STANCE);
                foot_x = step*(-0.5*std::cos(M_PI*s));
                foot_z += LIFT*std::sin(M_PI*s);
            }
            // Inverse kinematics of the leg: two links of 0.15 m
            const double length = std::min(std::hypot(foot_x, foot_z), 0.299);
            const double knee = -2*std::acos(length/0.3);
            q(2*leg) = -knee/2 + std::atan2(-foot_x, -foot_z);
            q(2*leg + 1) = knee;
        }
        sim_.set_joint_target_positions(robot_.joint_names, q);
    }

private:
    static constexpr double STEP = 0.10, LIFT = 0.04, HEIGHT = 0.24;  // in meters
    static constexpr double PERIOD = 0.4, STANCE = 0.55;              // in seconds, and a fraction of the period

    Simulator& sim_;
    RobotDescription robot_;
    double radius_;
    double direction_;
};

/*********************************************
 * HUMANOID: JOINT PD, WITH THE HANDS ON CIRCLES
 * *******************************************/

class Humanoid
{
public:
    Humanoid(Simulator& sim, const RobotDescription& robot, const std::string& prefix)
        : sim_(sim), robot_(robot), torso_(prefix + "torso_link"), limbs_(GenericHumanoidRobot::kinematics()),
          q_home_(sim.get_joint_positions(robot.joint_names)), q_target_(q_home_)
    {
        sim.add_support_polygon(robot.floating_base);
        sim.add_center_of_mass(robot.floating_base);
        for (const int hand : {LEFT_HAND, RIGHT_HAND})
        {
            const std::string& site = robot.end_effector_sites.at(hand);
            sim.add_trail_trajectory(site + " trail", site, TRAIL_SOURCE::SITE, 300, 0.003,
                                     hand == LEFT_HAND ? Vector4d(1.0, 0.3, 0.6, 1.0) : Vector4d(0.3, 1.0, 0.6, 1.0));
            sim.add_reference_frame(site, 0.1, 0.004, 1.0, false);
        }
    }

    /// Forgets the previous motion: to call when the simulation is reset
    void restart()
    {
        q_target_ = q_home_;
    }

    void update(const double& t)
    {
        const VectorXd q = sim_.get_joint_positions(robot_.joint_names);
        const double start = std::min(1.0, t/2.0);  // the motions start smoothly

        // Bend the knees. The hips and the ankles keep the trunk upright and the soles on the ground
        const double bend = 0.2*start*(1 - std::cos(0.9*t));
        for (const int leg : {0, 6})
        {
            q_target_(leg + HIP_PITCH)   = q_home_(leg + HIP_PITCH) - bend;
            q_target_(leg + KNEE)        = q_home_(leg + KNEE) + 2*bend;
            q_target_(leg + ANKLE_PITCH) = q_home_(leg + ANKLE_PITCH) - bend;
        }
        q_target_(WAIST_YAW) = 0.35*start*std::sin(0.6*t);

        // The hands draw circles in front of the torso, with the kinematics of the arms in its frame
        const DQ x_torso = sim_.get_body_pose(torso_);
        for (const int hand : {LEFT_HAND, RIGHT_HAND})
        {
            const int first = hand == LEFT_HAND ? 15 : 22;
            const double side = hand == LEFT_HAND ? 1 : -1;
            const DQ p_desired = 0.30*i_ + side*(0.20 + 0.08*std::cos(1.8*t))*j_ + (0.16 + 0.08*std::sin(1.8*t))*k_;

            DQ_SerialManipulatorDH& arm = limbs_.at(hand);
            const VectorXd q_arm = q.segment(first, 7);
            const DQ x = arm.fkm(q_arm);
            const MatrixXd J = arm.translation_jacobian(arm.pose_jacobian(q_arm), x).bottomRows(3);
            VectorXd q_dot = damped_solution(J, 6.0*(p_desired - x.translation()).vec3(), 0.05);
            // The arm has more joints than needed for a position: the rest stay near the initial configuration
            const VectorXd to_home = 1.0*(q_home_.segment(first, 7) - q_arm);
            q_dot += to_home - damped_solution(J, J*to_home, 0.05);
            const VectorXd step = SAMPLING_TIME*start*q_dot.cwiseMax(-2.0).cwiseMin(2.0);
            q_target_.segment(first, 7) = limit_targets(q_target_.segment(first, 7) + step, q_arm);

            sim_.set_reference_frame_pose(robot_.end_effector_sites.at(hand), x_torso*x);
        }

        // The motors: torque = kp*(q_target - q) - kd*q_dot, limited as in the model
        VectorXd kp = VectorXd::Constant(29, 100.0), kd = VectorXd::Constant(29, 3.0);
        kp.head(15).setConstant(500.0);  // the legs and the waist
        kd.head(15).setConstant(8.0);
        const VectorXd zero = VectorXd::Zero(29);
        sim_.set_joint_motor_commands(robot_.joint_names, q_target_, zero, zero, kp, kd);
    }

private:
    // In end_effector_sites and in kinematics()
    static constexpr int LEFT_HAND = 2, RIGHT_HAND = 3;
    // In joint_names (from the first joint of each leg)
    static constexpr int HIP_PITCH = 0, KNEE = 3, ANKLE_PITCH = 4, WAIST_YAW = 12;

    Simulator& sim_;
    RobotDescription robot_;
    std::string torso_;
    std::vector<DQ_SerialManipulatorDH> limbs_;
    VectorXd q_home_;
    VectorXd q_target_;
};


int main(int argc, char** argv)
{
    std::signal(SIGINT, sig_int_handler);
    const bool classic = argc > 1 && std::string(argv[1]) == "classic";
    if (argc > 1 && !classic)
    {
        std::cerr << "Usage: ./demo [classic]" << std::endl;
        return 1;
    }

    //--------------------------------------------------------------------------------------------
    // Build the scene
    //--------------------------------------------------------------------------------------------
    SceneBuilder scene("demo");
    scene.add_asset("warehouse", "environment_warehouse_a", pose(DQ(1), 1.0*i_ + 0.8*j_));  // with its floor and its lights

    const DQ x_arm1 = pose(DQ(1), -1.0*j_ + 0.2*k_), x_arm2 = pose(DQ(1), 1.0*j_ + 0.2*k_);
    scene.add_box("pedestal1", pose(DQ(1), -1.0*j_ + 0.1*k_), {0.15, 0.15, 0.1}, BODY::FIXED, {0.35, 0.35, 0.4, 1});
    scene.add_box("pedestal2", pose(DQ(1),  1.0*j_ + 0.1*k_), {0.15, 0.15, 0.1}, BODY::FIXED, {0.35, 0.35, 0.4, 1});
    for (const std::string pedestal : {"pedestal1", "pedestal2"})
        scene.set_material(pedestal, SceneBuilder::MATERIAL::BRUSHED_METAL);

    const double radius1 = 1.8, radius2 = 2.4;  // of the circles of the quadrupeds
    const auto humanoid = scene.add_robot(GenericHumanoidRobot::description(), "humanoid_");
    const auto arm1 = scene.add_robot(GenericManipulatorRobot::description(), "arm1_", x_arm1);
    const auto arm2 = scene.add_robot(GenericManipulatorRobot::description(), "arm2_", x_arm2);
    const auto dog1 = scene.add_robot(GenericQuadrupedRobot::description(), "dog1_",
                                      pose(rotation(M_PI/2, k_), radius1*i_));
    const auto dog2 = scene.add_robot(GenericQuadrupedRobot::description(), "dog2_",
                                      pose(rotation(-M_PI/2, k_), radius2*i_));
    const DQ mobile_center = 3.2*j_;  // beside the circles of the quadrupeds
    const auto mobile_base = scene.add_robot(GenericDifferentialRobot::description(), "mobile_",
                                             MobileManipulator::initial_base_pose(mobile_center));
    const auto mobile_arm = scene.add_robot(GenericManipulatorRobot::description(), "mobile_arm_",
                                            MobileManipulator::mount(), mobile_base.floating_base);
    // A camera over the hand, which looks ahead (the z axis of the hand points forward and down)
    scene.add_camera("hand_camera", SceneBuilder::look_at(-0.06*i_ + 0.03*k_, -0.36*i_ + 1.0*k_, -1.0*i_),
                     "mobile_arm_link6", 70, 640, 480);

    Simulator sim(Simulator::DISPLAY::WINDOW, "", 1600, 960);
    sim.load_model(scene.build());
    sim.set_panel_visible(Simulator::PANEL::MESSAGES, false);  // this example has no messages
    sim.reset_simulation("home");  // every robot at its home configuration, where it was placed
    sim.set_site_frame_view(false);
    sim.set_camera_view({1.9*j_ + 0.5*k_, 7.8, 165, -17});
    if (!classic && Simulator::is_renderer_available(Simulator::RENDERER::FILAMENT))
    {
        sim.set_view_mode(Simulator::VIEW_MODE::REALISTIC);
        sim.set_image_renderer(Simulator::RENDERER::FILAMENT);  // the images of the camera
    }
    sim.set_camera_window("hand_camera", true);  // a floating window with its images

    //--------------------------------------------------------------------------------------------
    // The controllers, which also draw the frames, the paths and the trails
    //--------------------------------------------------------------------------------------------
    Humanoid humanoid_control(sim, humanoid, "humanoid_");
    Manipulator circle(sim, arm1, "circle", x_arm1, [](const double& a) {
        return 0.55*i_ + 0.2*cos(a)*j_ + (0.5 + 0.2*sin(a))*k_;
    });
    Manipulator eight(sim, arm2, "eight", x_arm2, [](const double& a) {
        return 0.55*i_ + 0.25*sin(a)*j_ + (0.5 + 0.15*sin(2*a))*k_;
    });
    Quadruped dog1_control(sim, dog1, radius1, 1, {0.3, 0.9, 0.3, 0.8});
    Quadruped dog2_control(sim, dog2, radius2, -1, {0.9, 0.4, 0.9, 0.8});
    MobileManipulator mobile_control(sim, mobile_base, mobile_arm, mobile_center);

    //--------------------------------------------------------------------------------------------
    // Run it in real time
    //--------------------------------------------------------------------------------------------
    // The first commands, before the start: the robots hold their posture even if the first image takes a while (Filament)
    const auto update_controllers = [&](const double& t)
    {
        humanoid_control.update(t);
        circle.update(t);
        eight.update(t);
        dog1_control.update(t);
        dog2_control.update(t);
        mobile_control.update(t);
    };
    update_controllers(0.0);
    sim.start_simulation();
    double next_print_time = 0.0, previous_time = 0.0;
    Clock clock(SAMPLING_TIME);
    clock.init();
    while (!sim.should_close_window() && !kill_this_process)
    {
        const double t = sim.get_simulation_time();
        if (t < previous_time)  // the simulation was reset (e.g., in the GUI): the controllers also start again
        {
            sim.reset_simulation("home");  // a reset without a keyframe leaves the joints at zero
            humanoid_control.restart();
            circle.restart();
            eight.restart();
            mobile_control.restart();
            next_print_time = 0.0;
            previous_time = 0.0;
            continue;
        }
        previous_time = t;
        update_controllers(t);

        const double stability_margin = sim.get_stability_margin(humanoid.floating_base);
        sim.plot("stability margin of the humanoid (m)", stability_margin);
        if (t >= next_print_time)
        {
            std::cout << "t = " << t << "  stability margin of the humanoid: "
                      << stability_margin << " m  (real-time factor "
                      << sim.get_real_time_factor() << ")" << std::endl;
            next_print_time += 1.0;
        }
        clock.update_and_sleep();
    }
    sim.stop_simulation();
    return 0;
}
