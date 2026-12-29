/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

/**
Force sensor example.

The generic manipulator pushes a box on the floor to one side and to the other, with a paddle on its
flange and a force/torque sensor between both. The Plots panel of the GUI shows:
  - the force of the sensor, in its frame. As the paddle points down, y is the direction of the pushes,
    and z has the weight of the paddle, which hangs from the sensor.
  - the force that pushes the box, without the weight of the paddle and with a low-pass filter, and the
    friction between the box and the floor, friction*mass*g. They are similar while the box slides.
Two arrows in front of the box show the force that pushes it (red) and the friction of the floor (green),
with their values in texts.
A floating window shows the images of a camera on the last link, which sees the paddle and the box.

The robot has kinematic control: it follows a path, and does not control the force.
*/

#include "mujoco_stage/Simulator.h"
#include "mujoco_stage/SceneBuilder.h"
#include "mujoco_stage/robots/GenericManipulatorRobot.h"
#include <marinholab/sas/core/sas_clock.hpp>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

using DQ_robotics::DQ;
using DQ_robotics::DQ_SerialManipulatorDH;
using DQ_robotics::i_;
using DQ_robotics::j_;
using DQ_robotics::k_;
using DQ_robotics::E_;
using Eigen::MatrixXd;
using Eigen::Vector2d;
using Eigen::VectorXd;
using marinholab::sas::core::Clock;
using mujoco_stage::RobotDescription;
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

/*********************************************
 * SCENE AND PATH
 * *******************************************/

constexpr double SAMPLING_TIME = 0.002;  // of the control loop, in seconds (500 Hz)
constexpr double GRAVITY = 9.81;         // m/s^2
constexpr double BOX_MASS = 2.0;         // kg
constexpr double FLOOR_FRICTION = 0.4;
constexpr double PADDLE_MASS = 0.3;      // kg, with its rims
constexpr double CUTOFF = 10.0;          // of the filter of the push force, in Hz

/// The pose with the rotation r (a unit quaternion) and the position p (a pure quaternion)
static DQ pose(const DQ& r, const DQ& p)
{
    return r + 0.5*E_*p*r;
}

/// A position of the center of the paddle, seen from the robot, and the time to arrive there from the previous one
struct Waypoint
{
    DQ position;
    double duration;
};

/// The closed path of the paddle: a push from each side of the box, going over it in between
static std::vector<Waypoint> pushing_path()
{
    const DQ low = 0.5*i_ + 0.08*k_, high = 0.5*i_ + 0.30*k_;
    std::vector<Waypoint> path;
    for (const double side : {-1.0, 1.0})
    {
        path.push_back({high + side*0.30*j_, 2.0});  // over the floor, at a side of the box
        path.push_back({low + side*0.30*j_, 1.0});   // down
        path.push_back({low, 4.0});                  // push the box
        path.push_back({low + side*0.06*j_, 0.5});   // release it
        path.push_back({high + side*0.06*j_, 1.0});  // up
    }
    return path;
}


int main()
{
    std::signal(SIGINT, sig_int_handler);

    //--------------------------------------------------------------------------------------------
    // The scene: the robot, with the paddle, the sensor and the camera, and the box
    //--------------------------------------------------------------------------------------------
    SceneBuilder scene("force sensor example");
    scene.add_floor();
    scene.add_light("sun", 3*k_, DQ(0, 0.36, 0, -1), true);
    // The robot is turned 90 degrees to its right, to leave the right of the 3D view for the window of the camera
    const DQ x_base = std::cos(M_PI/4) - std::sin(M_PI/4)*k_;
    const RobotDescription arm = scene.add_robot(GenericManipulatorRobot::description(), "arm_", x_base);

    // The paddle is another body, fixed to the last link: the sensor measures the force between both
    const DQ paddle_position = 0.12*k_;  // seen from the last link
    scene.add_box("paddle", pose(DQ(1), paddle_position), {0.07, 0.01, 0.06}, BODY::FIXED,
                  {0.2, 0.5, 0.9, 1.0}, 0.8*PADDLE_MASS, "arm_link6");
    scene.set_friction("paddle", 0.02);  // smooth, so that it does not press the box against the floor
    // Its rims keep the box in front of it. Without them, the box moves a little to a side with each push
    for (const double side : {-1.0, 1.0})
    {
        const std::string rim = side < 0 ? "left_rim" : "right_rim";
        scene.add_box(rim, pose(DQ(1), side*0.075*i_), {0.005, 0.04, 0.06}, BODY::FIXED,
                      {0.2, 0.5, 0.9, 1.0}, 0.1*PADDLE_MASS, "paddle");
        scene.set_friction(rim, 0.02);
    }
    scene.add_force_torque_sensor("flange", pose(DQ(1), -0.06*k_), "paddle");
    // A camera on the last link too. It looks along the paddle, to see the box at both sides of it
    scene.add_camera("hand_camera", SceneBuilder::look_at(0.18*i_ - 0.03*k_, paddle_position, -1*k_),
                     "arm_link6", 75, 640, 480);

    scene.add_box("box", x_base*pose(DQ(1), 0.5*i_ + 0.06*k_), {0.06, 0.08, 0.06}, BODY::FREE,
                  {0.9, 0.6, 0.2, 1.0}, BOX_MASS);
    // Where the arrows and the texts of the forces are: in front of the box, and the friction next to the floor
    scene.add_site("box_middle", pose(DQ(1), 0.1*i_ + 0.02*k_), 0.001, {0, 0, 0, 0}, "box");
    scene.add_site("box_bottom", pose(DQ(1), 0.1*i_ - 0.04*k_), 0.001, {0, 0, 0, 0}, "box");
    scene.set_friction("floor", FLOOR_FRICTION);

    Simulator sim(Simulator::DISPLAY::WINDOW, "", 1920, 1080);
    sim.load_model(scene.build());
    sim.set_panel_visible(Simulator::PANEL::MESSAGES, false);  // this example has no messages
    sim.reset_simulation("home");
    sim.set_site_frame_view(false);
    sim.set_camera_window("hand_camera", true);  // a floating window with its images
    sim.add_arrow("push", "box_middle", TRAIL_SOURCE::SITE, DQ(0), 0.02, {0.9, 0.15, 0.1, 1.0});  // 0.02 m per N
    sim.add_arrow("friction", "box_bottom", TRAIL_SOURCE::SITE, DQ(0), 0.02, {0.2, 0.85, 0.3, 1.0});
    sim.add_text("push", "box_middle", TRAIL_SOURCE::SITE, "", 0.1*i_ + 0.03*k_, 0.02, {1.0, 0.6, 0.5, 1.0});  // over its arrow
    sim.add_text("friction", "box_bottom", TRAIL_SOURCE::SITE, "", 0.22*i_ - 0.03*k_, 0.02, {0.6, 1.0, 0.6, 1.0});  // in front of it
    sim.set_annotations_in_cameras(false);  // a real camera would not see the arrows, nor the texts
    // What a text says: nothing if there is almost no force
    auto newtons = [](const std::string& name, const DQ& force) {
        std::ostringstream text;
        text << std::fixed << std::setprecision(1) << name << ": " << force.q.norm() << " N";
        return force.q.norm() < 0.5 ? "" : text.str();
    };

    //--------------------------------------------------------------------------------------------
    // Run it in real time
    //--------------------------------------------------------------------------------------------
    DQ_SerialManipulatorDH kinematics = GenericManipulatorRobot::kinematics();  // seen from the base of the robot
    kinematics.set_effector(pose(DQ(1), paddle_position));  // the pose of the center of the paddle
    const DQ down = j_;  // 180 degrees about y: the z axis of the paddle points down

    const std::vector<Waypoint> path = pushing_path();
    const VectorXd q_home = sim.get_joint_positions(arm.joint_names);
    VectorXd q_target = q_home;
    DQ previous_position = kinematics.fkm(q_home).translation();
    std::size_t waypoint = 0;
    double waypoint_time = 0.0, previous_time = 0.0, next_print_time = 0.5;
    DQ push(0), friction(0);  // the filtered forces on the box, horizontal

    sim.start_simulation();
    Clock clock(SAMPLING_TIME);
    clock.init();
    std::cout << std::fixed << std::setprecision(2);
    while (!sim.should_close_window() && !kill_this_process)
    {
        const double t = sim.get_simulation_time();
        if (t < previous_time)  // the simulation was reset (e.g., in the GUI): the path also starts again
        {
            sim.reset_simulation("home");  // a reset without a keyframe leaves the joints at zero
            q_target = q_home;
            previous_position = kinematics.fkm(q_home).translation();
            waypoint = 0;
            waypoint_time = previous_time = 0.0;
            push = friction = DQ(0);
            next_print_time = 0.5;
            continue;
        }
        const double elapsed_time = t - previous_time;
        previous_time = t;

        // The desired pose: smoothly from a waypoint to the next one, with the paddle pointing down
        const Waypoint& goal = path.at(waypoint);
        const double s = std::min(1.0, (t - waypoint_time)/goal.duration);
        DQ x_desired = pose(down, previous_position + 0.5*(1 - std::cos(M_PI*s))*(goal.position - previous_position));
        if (s >= 1.0)
        {
            previous_position = goal.position;
            waypoint = (waypoint + 1) % path.size();
            waypoint_time = t;
        }

        // Kinematic control, J*q_dot = gain*(x_desired - x), with damped least squares
        const VectorXd q = sim.get_joint_positions(arm.joint_names);
        const DQ x = kinematics.fkm(q);
        if (vec8(x_desired).dot(vec8(x)) < 0)
            x_desired = -1*x_desired;  // x and -x are the same pose: the nearest one
        const MatrixXd J = kinematics.pose_jacobian(q);
        const MatrixXd A = J*J.transpose() + 1e-4*MatrixXd::Identity(8, 8);
        const VectorXd q_dot = J.transpose()*A.ldlt().solve(10.0*vec8(x_desired - x));
        // At most 0.3 rad from the joints, so that the targets do not run away if something blocks the robot
        q_target = (q_target + SAMPLING_TIME*q_dot.cwiseMax(-1.5).cwiseMin(1.5))
                       .cwiseMax((q.array() - 0.3).matrix()).cwiseMin((q.array() + 0.3).matrix());
        sim.set_joint_target_positions(arm.joint_names, q_target);

        // The sensor measures the force that the last link exerts on the paddle, in the frame of the sensor
        const DQ force = sim.get_wrench("flange").P();
        // In the world, that force holds the paddle and pushes the box (the inertia of the paddle is small)
        const DQ r = sim.get_site_pose("flange").P();
        const DQ box_force = r*force*conj(r) - PADDLE_MASS*GRAVITY*k_;
        DQ floor_force(0);
        for (const auto& contact : sim.get_contacts("box"))
            if (contact.other_body == "world")  // the floor
                floor_force = floor_force + contact.force;
        const double filter = 1 - std::exp(-2*M_PI*CUTOFF*elapsed_time);
        push = push + filter*(box_force.q(1)*i_ + box_force.q(2)*j_ - push);
        friction = friction + filter*(floor_force.q(1)*i_ + floor_force.q(2)*j_ - friction);
        sim.set_arrow("push", push);
        sim.set_arrow("friction", friction);
        sim.set_text("push", newtons("Push", push));
        sim.set_text("friction", newtons("Friction", friction));

        sim.plot("force sensor: x, y, z (N)", force.vec3());
        sim.plot("push force, friction of the box (N)", Vector2d(push.q.norm(), FLOOR_FRICTION*BOX_MASS*GRAVITY));

        if (t >= next_print_time)
        {
            const DQ box_position = (conj(x_base)*sim.get_body_pose("box")).translation();  // seen from the robot
            std::cout << "t = " << t << "  force sensor: (" << force.q(1) << ", " << force.q(2) << ", " << force.q(3)
                      << ") N  push force: " << push.q.norm() << " N  y of the box: "
                      << box_position.q(2) << " m" << std::endl;
            next_print_time += 0.5;
        }
        clock.update_and_sleep();
    }
    sim.stop_simulation();
    return 0;
}
