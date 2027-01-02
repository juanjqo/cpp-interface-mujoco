/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

/**
Dodge ball example.

A machine throws tennis balls at a humanoid, which bends backwards, waves its arms while the balls pass over it, and falls on
its back. One of them hits its leg, as in a famous movie. The balls leave rings in the
air, which bend what is behind them.

  1. record(): simulates it without a window, and records it in dodge_ball.mjrec. All of it is physics: the joints are
     driven by torques, nothing holds the humanoid, and the balls are free bodies that hit whatever they find. It says how
     close they pass.
  2. show(): replays the file. When the balls arrive, the replay is 20 times slower and the camera goes around the humanoid.
     At the end, it goes backwards to the beginning. The simulation does not know about it: any recording can be seen like
     this.

Then the replay is paused. Play shows it again, and the bar below the 3D view goes to any instant, to look at it from any
side with the mouse. `mujoco_stage_editor dodge_ball.mjrec` also opens the file.
*/

#include "mujoco_stage/Simulator.h"
#include "mujoco_stage/SceneBuilder.h"
#include "mujoco_stage/robots/GenericHumanoidRobot.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <exception>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

using DQ_robotics::DQ;
using DQ_robotics::i_;
using DQ_robotics::j_;
using DQ_robotics::k_;
using DQ_robotics::E_;
using Eigen::Vector4d;
using Eigen::VectorXd;
using mujoco_stage::Model;
using mujoco_stage::RobotDescription;
using mujoco_stage::SceneBuilder;
using mujoco_stage::Simulator;
using mujoco_stage::robots::GenericHumanoidRobot;
using BODY = SceneBuilder::BODY;
using PANEL = Simulator::PANEL;
using Scope = Simulator::BODY_SCOPE;

/*********************************************
 * SIGNAL HANDLER
 * *******************************************/

static std::atomic_bool kill_this_process(false);

static void sig_int_handler(int)
{
    kill_this_process = true;
}

/*********************************************
 * PARAMETERS
 * *******************************************/

constexpr double TIMESTEP = 0.001;      // in seconds
constexpr double DODGE_TIME = 1.0;      // when it starts to bend backwards
constexpr double LANDING_TIME = 1.95;   // when it stops waving its arms, and prepares to touch the floor
constexpr double DURATION = 3.5;
constexpr double MACHINE_DISTANCE = 7;  // in meters
constexpr double BALL_RADIUS = 0.033;   // of a tennis ball, in meters
constexpr double BALL_MASS = 0.058;     // in kg
constexpr double BALL_SPEED = 35;       // in m/s, as a good serve

constexpr double SLOW_MOTION = 20;          // how many times slower the replay is while the balls pass
constexpr double SLOW_MOTION_BACKWARDS = 5;

/// Where a ball passes, and when: where the humanoid would be if it did not move
struct Shot
{
    double time;  // in seconds
    double y, z;  // in meters
};
static const std::vector<Shot> SHOTS = {{1.32, 0.02, 1.02}, {1.38, -0.06, 0.86}, {1.44, 0.07, 0.72},
                                        {1.49, -0.03, 0.67}, {1.54, 0.09, 0.66}, {1.59, 0.00, 0.69},
                                        {1.64, -0.10, 0.68}, {1.66, -0.24, 0.25},  // this one hits its right leg
                                        {1.70, 0.04, 0.65}};

/*********************************************
 * 1. RECORD
 * *******************************************/

// The first joint of each limb in joint_names, and the joints from there
constexpr int LEGS[2] = {0, 6}, WAIST = 12, ARMS[2] = {15, 22};  // left, right
constexpr int HIP_PITCH = 0, HIP_ROLL = 1, KNEE = 3, ANKLE_PITCH = 4;
constexpr int SHOULDER_PITCH = 0, SHOULDER_ROLL = 1, ELBOW = 3;
constexpr int WAIST_PITCH = 2;

/// From 0 to 1, smoothly, since `start` and during `duration`
static double smooth(const double& t, const double& start, const double& duration)
{
    return 0.5*(1 - std::cos(M_PI*std::clamp((t - start)/duration, 0.0, 1.0)));
}

/// The pose with the rotation r (a unit quaternion) and the position p (a pure quaternion)
static DQ pose(const DQ& r, const DQ& p)
{
    return r + 0.5*E_*p*r;
}

/// The posture of the humanoid that dodges the balls
static VectorXd dodge(const VectorXd& q_home, const double& t)
{
    // Bend backwards: the shins go forward, and the trunk back until it is horizontal
    VectorXd q_bent = q_home;
    // On its back, with the knees up and the arms open
    VectorXd q_lying = q_home;
    for (const int side : {0, 1})
    {
        const double outwards = side == 0 ? 1 : -1;
        q_bent(LEGS[side] + HIP_PITCH) = 0.1;
        q_bent(LEGS[side] + HIP_ROLL) = 0.25*outwards;
        q_bent(LEGS[side] + KNEE) = 1.9;
        q_bent(LEGS[side] + ANKLE_PITCH) = -0.8;
        // The arms turn like a windmill
        q_bent(ARMS[side] + SHOULDER_PITCH) = -1.0 - 0.9*std::sin(9*(t - DODGE_TIME) + 1.5*side);
        q_bent(ARMS[side] + SHOULDER_ROLL) = 1.2*outwards;
        q_bent(ARMS[side] + ELBOW) = 1.2;

        q_lying(LEGS[side] + HIP_PITCH) = -0.6;
        q_lying(LEGS[side] + HIP_ROLL) = 0.2*outwards;
        q_lying(LEGS[side] + KNEE) = 1.2;
        q_lying(LEGS[side] + ANKLE_PITCH) = -0.4;
        q_lying(ARMS[side] + SHOULDER_PITCH) = 0.0;
        q_lying(ARMS[side] + SHOULDER_ROLL) = 1.3*outwards;
        q_lying(ARMS[side] + ELBOW) = 1.4;
    }
    q_bent(WAIST + WAIST_PITCH) = -0.45;

    const VectorXd q = q_home + smooth(t, DODGE_TIME, 0.4)*(q_bent - q_home);
    return q + smooth(t, LANDING_TIME, 0.5)*(q_lying - q);
}

/// The joint PD of a humanoid, computed by the motors
static void move(Simulator& sim, const RobotDescription& robot, const VectorXd& q, const double& stiffness = 1)
{
    VectorXd kp = VectorXd::Constant(29, 100.0), kd = VectorXd::Constant(29, 3.0);
    kp.head(15).setConstant(500.0);  // the legs and the waist
    kd.head(15).setConstant(8.0);
    const VectorXd zero = VectorXd::Zero(29);
    sim.set_joint_motor_commands(robot.joint_names, q, zero, zero, stiffness*kp, kd);
}

/// Adds the machine that throws the balls: a box on a stand, with a barrel that points to the humanoid and the balls on top
/// @return The names of the balls
static std::vector<std::string> add_machine(SceneBuilder& scene)
{
    const DQ place = MACHINE_DISTANCE*i_;
    const Vector4d green(0.10, 0.45, 0.35, 1.0), dark(0.12, 0.13, 0.15, 1.0);
    const DQ along_x = std::cos(M_PI/4) + std::sin(M_PI/4)*j_;  // the rotation of a cylinder that is along x
    scene.add_cylinder("machine_foot", pose(DQ(1), place + 0.02*k_), 0.28, 0.02, BODY::FIXED, dark);
    scene.add_cylinder("machine_stand", pose(DQ(1), place + 0.32*k_), 0.04, 0.30, BODY::FIXED, dark);
    scene.add_box("machine", pose(DQ(1), place + 0.80*k_), {0.24, 0.17, 0.19}, BODY::FIXED, green);
    scene.add_cylinder("machine_barrel", pose(along_x, place - 0.36*i_ + 0.82*k_), 0.055, 0.14, BODY::FIXED, dark);
    // The walls of the tray
    for (const int side : {-1, 1})
    {
        const std::string number = side < 0 ? "1" : "2";
        scene.add_box("machine_front_" + number, pose(DQ(1), place + 0.23*side*i_ + 1.02*k_), {0.01, 0.17, 0.03},
                      BODY::FIXED, green);
        scene.add_box("machine_side_" + number, pose(DQ(1), place + 0.16*side*j_ + 1.02*k_), {0.22, 0.01, 0.03},
                      BODY::FIXED, green);
    }
    std::vector<std::string> balls;
    for (std::size_t n = 0; n < SHOTS.size(); n++)
    {
        balls.push_back("ball_" + std::to_string(n + 1));
        const DQ in_the_tray = (0.085*static_cast<double>(n/2) - 0.17)*i_ + (n % 2 == 0 ? -0.07 : 0.07)*j_;
        scene.add_sphere(balls[n], pose(DQ(1), place + in_the_tray + (0.99 + BALL_RADIUS)*k_), BALL_RADIUS, BODY::FREE,
                         {0.80, 0.95, 0.20, 1.0}, BALL_MASS);
    }
    return balls;
}

static void record(const std::string& file)
{
    SceneBuilder scene("dodge ball");
    scene.set_timestep(TIMESTEP);
    scene.add_floor();
    scene.add_light("sun", 4*k_, DQ(0, 0.2, 0.1, -1), true);
    const auto humanoid = scene.add_robot(GenericHumanoidRobot::description(), "humanoid_");
    const std::vector<std::string> balls = add_machine(scene);

    Simulator sim(Simulator::DISPLAY::HEADLESS);
    Model model = scene.build();
    // The balls bounce. By default, a contact of MuJoCo is soft: it takes about 20 ms, and at this speed a ball goes through a leg
    for (const std::string& ball : balls)
    {
        const std::string geom = "<geom name=\"" + ball + "\"";
        model.xml.replace(model.xml.find(geom), geom.size(), geom + " priority=\"1\" solref=\"0.002 0.3\"");
    }
    sim.load_model(model);
    sim.reset_simulation("home");
    const VectorXd q_home = sim.get_joint_positions(humanoid.joint_names);
    const DQ muzzle = (MACHINE_DISTANCE - 0.55)*i_ + 0.82*k_;
    std::vector<bool> shot(SHOTS.size(), false);
    std::vector<double> closest(SHOTS.size(), 1e3);  // the distance of each ball to the humanoid
    sim.start_state_recording(file);
    while (sim.get_simulation_time() < DURATION && !kill_this_process)
    {
        const double t = sim.get_simulation_time();
        move(sim, humanoid, dodge(q_home, t), 1 - 0.8*smooth(t, LANDING_TIME, 0.5));  // it gets softer for the floor

        for (std::size_t n = 0; n < SHOTS.size(); n++)
        {
            if (!shot[n] && t >= SHOTS[n].time - muzzle.q(1)/BALL_SPEED)
            {
                // From the barrel, with the velocity that takes it there, falling on the way
                const double flight_time = SHOTS[n].time - t;
                const DQ v = (SHOTS[n].y*j_ + SHOTS[n].z*k_ - muzzle)*(1/flight_time) + 0.5*9.81*flight_time*k_;
                sim.set_base_pose(balls[n], pose(DQ(1), muzzle));
                sim.set_base_twist(balls[n], E_*v);  // w + E_*(p_dot + cross(p, w)), with w = 0
                // The air that it moves starts now: it is seen up to 12 m behind the ball, and vanishes in 0.35 s
                sim.add_trail_trajectory("trail " + std::to_string(n + 1), balls[n], Simulator::TRAIL_SOURCE::BODY,
                                         400, 0.03, {1, 1, 1, 0.9});
                sim.set_trail_style("trail " + std::to_string(n + 1), Simulator::TRAIL_STYLE::AIR, BALL_RADIUS, 0.35);
                shot[n] = true;
            }
            if (shot[n] && std::abs(t - SHOTS[n].time) < 0.05)
            {
                const auto gap = sim.get_distance(humanoid.floating_base, balls[n], Scope::BRANCH, Scope::BODY);
                closest[n] = std::min(closest[n], gap.distance);
            }
        }
        sim.trigger_next_simulation_step();
    }
    sim.stop_state_recording();

    std::cout << "Recorded in " << file << ". How close the balls pass:";
    for (const double& distance : closest)
        if (distance > 0)
            std::cout << " " << 100*distance << " cm";
        else
            std::cout << " hit";
    std::cout << std::endl;
}

/*********************************************
 * 2. SHOW
 * *******************************************/

/// The speed of the replay and the camera at an instant of the recording
static void direct(Simulator& sim, const double& t, const bool& backwards)
{
    const double first = SHOTS.front().time - 0.12, last = SHOTS.back().time + 0.06;
    // Slow while the balls pass, and in real time before and after. Backwards, the speed is negative
    const double slow = smooth(t, first - 0.15, 0.15)*(1 - smooth(t, last, 0.15));
    sim.set_replay_speed(backwards ? -std::pow(SLOW_MOTION_BACKWARDS, -slow) : std::pow(SLOW_MOTION, -slow));

    // The camera goes around once while the balls pass, and gets closer
    const double turn = std::clamp((t - first)/(last - first), 0.0, 1.0);
    const DQ target = -0.2*i_ + (0.8 - 0.25*smooth(t, first, last - first))*k_;
    sim.set_camera_view({target, 3.6 - 1.0*slow, 125 + 360*turn, -8});
}

static void show(const std::string& file)
{
    Simulator sim(Simulator::DISPLAY::WINDOW, "", 1600, 960);
    sim.load_state_recording(file);  // the file has the model and the trails
    sim.set_site_frame_view(false);
    for (const PANEL panel : {PANEL::SCENE, PANEL::PROPERTIES, PANEL::JOINTS, PANEL::SENSORS, PANEL::VISUALIZATION,
                              PANEL::PROFILER, PANEL::PLOTS, PANEL::MESSAGES})
        sim.set_panel_visible(panel, false);

    bool backwards = false;
    direct(sim, 0, backwards);
    sim.start_simulation();
    while (!sim.should_close_window() && !kill_this_process)
    {
        // When it is paused, the camera is free
        if (sim.is_replaying() && sim.is_simulation_running())
        {
            const double t = sim.get_replay_time();
            if (!backwards && t >= sim.get_replay_duration())
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(700));
                backwards = true;
            }
            else if (backwards && t <= 0)
            {
                sim.stop_simulation();  // Play shows it again
                backwards = false;
            }
            direct(sim, t, backwards);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
}


int main(int argc, char** argv)
{
    std::signal(SIGINT, sig_int_handler);
    std::cout << std::fixed << std::setprecision(1);
    try
    {
        const std::string file = "dodge_ball.mjrec";
        record(file);
        if (!kill_this_process && !(argc > 1 && std::string(argv[1]) == "headless"))
            show(file);
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << std::endl;
        return 1;
    }
    return 0;
}
