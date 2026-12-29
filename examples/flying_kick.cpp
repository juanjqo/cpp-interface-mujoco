/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

/**
Flying kick example.

A ball comes through the air. A humanoid jumps while it turns, opens its arms, and kicks the ball with a leg stretched to its side,
against a wall of cardboard boxes.

In the air nothing can change the angular momentum of the humanoid, so its posture decides how fast it turns: fast with the arms
close to the body, and slower when it opens them, as a skater.

  1. find_best_throw(): simulates the jump without the ball, to know when the foot is the fastest, and where. Then it goes back to the
     instant of the throw again and again (get_state() and set_state()), to try balls that pass at different sides of that point:
     a few centimeters change where the kick sends them. It chooses the fastest one that goes to the middle of the wall.
  2. record(): simulates that one from the beginning, and records it in flying_kick.mjrec. The joints are driven by torques. Only
     the jump is not made by the legs: a push gives the humanoid its velocity. From then on it is a free body. Another push throws
     the ball, and the boxes only move because of what hits them. When the ball reaches the wall, there is confetti, which is
     only drawn (emit_confetti()).
  3. show(): replays the file. In the air, time almost stops, and the camera goes around the humanoid.

Then the replay is paused. Play shows it again, and the bar below the 3D view goes to any instant.
`mujoco_stage_editor flying_kick.mjrec` also opens the file.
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
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <utility>

using DQ_robotics::DQ;
using DQ_robotics::i_;
using DQ_robotics::j_;
using DQ_robotics::k_;
using DQ_robotics::E_;
using Eigen::VectorXd;
using mujoco_stage::Model;
using mujoco_stage::RobotDescription;
using mujoco_stage::SceneBuilder;
using mujoco_stage::Simulator;
using mujoco_stage::robots::GenericHumanoidRobot;
using BODY = SceneBuilder::BODY;
using PANEL = Simulator::PANEL;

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

constexpr double TIMESTEP = 0.001;    // in seconds
constexpr double CROUCH_TIME = 0.5;   // when the humanoid bends its knees
constexpr double JUMP_TIME = 1.0;
constexpr double OPEN_TIME = 1.18;    // when it opens its arms, and raises the leg with the knee bent
constexpr double SNAP_TIME = 1.42;    // when it stretches the knee
constexpr double DURATION = 5.5;
constexpr double HEADING = 1.9;       // where it looks at first, from the boxes, in rad
constexpr double JUMP_FORWARD = 1.6;  // the velocity of the jump, in m/s
constexpr double JUMP_UP = 4.2;
constexpr double JUMP_TURN = 13;      // about the vertical, in rad/s

constexpr double BALL_RADIUS = 0.11;  // of a football, in meters
constexpr double BALL_MASS = 1.0;     // in kg: a training ball, heavier than a football
constexpr double THROW_TIME = 0.75;   // when the ball is thrown
constexpr double WALL_DISTANCE = 4;   // of the boxes, in meters
constexpr double BOX_MASS = 0.3;      // they are empty, in kg

constexpr double SLOW_MOTION = 40;    // how many times slower the replay is in the air
constexpr double SLOW_MOTION_BALL = 10;  // and while the ball flies to the wall

/*********************************************
 * 1. FIND THE BEST THROW
 * *******************************************/

// The first joint of each limb in joint_names, and the joints from there
constexpr int LEFT_LEG = 0, RIGHT_LEG = 6, WAIST = 12, ARMS[2] = {15, 22};  // left, right
constexpr int HIP_PITCH = 0, HIP_ROLL = 1, HIP_YAW = 2, KNEE = 3, ANKLE_PITCH = 4;
constexpr int SHOULDER_PITCH = 0, SHOULDER_ROLL = 1, ELBOW = 3;
constexpr int WAIST_ROLL = 1, WAIST_PITCH = 2;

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

/// The posture of a leg: hip pitch (negative: forward), hip roll (positive: outwards), knee, and ankle pitch
struct Leg
{
    double hip_pitch, hip_roll, knee, ankle_pitch;
};
/// The same for both arms: shoulder pitch (positive: backwards), shoulder roll (positive: outwards), and elbow (pi/2: straight)
struct Arms
{
    double shoulder_pitch, shoulder_roll, elbow;
};

static VectorXd posture(const Leg& left, const Leg& right, const Arms& arms, const double& waist_roll, const double& waist_pitch)
{
    VectorXd q = VectorXd::Zero(29);
    for (const auto& [first, leg, outwards] : {std::tuple(LEFT_LEG, left, 1), std::tuple(RIGHT_LEG, right, -1)})
    {
        q(first + HIP_PITCH) = leg.hip_pitch;
        q(first + HIP_ROLL) = leg.hip_roll*outwards;
        q(first + KNEE) = leg.knee;
        q(first + ANKLE_PITCH) = leg.ankle_pitch;
    }
    for (const int side : {0, 1})
    {
        q(ARMS[side] + SHOULDER_PITCH) = arms.shoulder_pitch;
        q(ARMS[side] + SHOULDER_ROLL) = arms.shoulder_roll*(side == 0 ? 1 : -1);
        q(ARMS[side] + ELBOW) = arms.elbow;
    }
    q(WAIST + WAIST_ROLL) = waist_roll;
    q(WAIST + WAIST_PITCH) = waist_pitch;
    return q;
}

/// What the humanoid does at each instant
static VectorXd jump_and_kick(const VectorXd& q_home, const double& t)
{
    static const Leg bent = {-0.95, 0.05, 1.60, -0.68}, together = {-0.35, 0.0, 0.70, 0.3}, behind = {0.35, 0.10, 1.75, 0.4},
                     raised = {0.0, 1.55, 1.90, 0.4}, stretched = {0.0, 1.60, 0.0, 0.4}, landing = {-0.6, 0.2, 0.9, -0.3};
    static const Arms back = {0.70, 0.25, 0.9}, closed = {-0.5, 0.05, -0.6}, open = {0.0, 1.62, 1.57}, ready = {-0.3, 0.9, 0.7};
    VectorXd q = q_home;
    const auto go_to = [&](const VectorXd& next, const double& start, const double& duration) {
        q += smooth(t, start, duration)*(next - q);
    };
    go_to(posture(bent, bent, back, 0, 0.25), CROUCH_TIME, 0.40);
    go_to(posture(together, together, closed, 0, 0), JUMP_TIME - 0.05, 0.15);
    go_to(posture(behind, raised, open, 0.2, 0), OPEN_TIME, 0.20);
    go_to(posture(behind, stretched, open, 0.2, 0), SNAP_TIME, 0.05);
    go_to(posture(landing, landing, ready, 0, 0.1), SNAP_TIME + 0.30, 0.25);
    return q;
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

static void insert_before(std::string& xml, const std::string& tag, const std::string& text)
{
    const std::size_t position = xml.rfind(tag);
    if (position == std::string::npos)
        throw std::runtime_error("The XML of the scene does not have " + tag);
    xml.insert(position, text);
}

/// Paints a small football pitch on the floor: grass in stripes, and the white lines. It is only drawn: what is touched is the floor
static void add_pitch(std::string& xml)
{
    constexpr double GOAL_LINE = 6.0, HALFWAY_LINE = -4.0, HALF_WIDTH = 8.0;  // in meters
    constexpr double AREA_LENGTH = 3.6, AREA_HALF_WIDTH = 4.5, CIRCLE = 2.2, SPOT = 1.4, ARC = 1.7;
    constexpr double LINE = 0.04;    // half of the width of the lines
    constexpr double STRIPE = 1.25;  // the width of the stripes
    // One over the other, with a gap that is enough to draw them well from far away
    constexpr double GRASS_TOP = 0.002, STRIPES_TOP = 0.006, LINES_TOP = 0.010;
    std::ostringstream geoms;
    const auto add = [&](const std::string& material, const double& x, const double& y, const double& half_x, const double& half_y,
                         const double& top, const double& angle = 0) {
        geoms << "<geom type=\"box\" contype=\"0\" conaffinity=\"0\" group=\"2\" mass=\"0\" material=\"" << material
              << "\" pos=\"" << x << " " << y << " " << top - 0.0005 << "\" size=\"" << half_x << " " << half_y
              << " 0.0005\" quat=\"" << std::cos(angle/2) << " 0 0 " << std::sin(angle/2) << "\"/>\n";
    };
    // The line of a circle, between two angles
    const auto add_arc = [&](const double& x, const double& radius, const double& start, const double& end) {
        const int n = static_cast<int>(std::ceil((end - start)/0.09));
        const double turn = (end - start)/n;
        for (int k = 0; k < n; k++)
        {
            const double angle = start + (k + 0.5)*turn;
            add("chalk", x + radius*std::cos(angle), radius*std::sin(angle), LINE, (radius + LINE)*std::tan(turn/2), LINES_TOP, angle);
        }
    };
    add("grass_dark", 0, 0, 40, 40, GRASS_TOP);  // around the pitch
    for (int k = 0; HALFWAY_LINE - 8*STRIPE + 2*k*STRIPE < GOAL_LINE; k++)
        add("grass_light", HALFWAY_LINE - 7.5*STRIPE + 2*k*STRIPE, 0, STRIPE/2, HALF_WIDTH, STRIPES_TOP);

    const double back = 2*HALFWAY_LINE - GOAL_LINE, middle = HALFWAY_LINE, half_length = GOAL_LINE - HALFWAY_LINE;
    for (const double x : {GOAL_LINE, HALFWAY_LINE, back})
        add("chalk", x, 0, LINE, HALF_WIDTH + LINE, LINES_TOP);
    for (const int side : {-1, 1})
        add("chalk", middle, side*HALF_WIDTH, half_length, LINE, LINES_TOP);
    add_arc(HALFWAY_LINE, CIRCLE, 0, 2*M_PI);
    // The penalty area, with its spot and its arc, which is only drawn outside
    const double area = GOAL_LINE - AREA_LENGTH, spot = area + SPOT, opening = std::acos(SPOT/ARC);
    add("chalk", area, 0, LINE, AREA_HALF_WIDTH + LINE, LINES_TOP);
    for (const int side : {-1, 1})
        add("chalk", GOAL_LINE - AREA_LENGTH/2, side*AREA_HALF_WIDTH, AREA_LENGTH/2, LINE, LINES_TOP);
    add("chalk", spot, 0, 0.08, 0.08, LINES_TOP);
    add_arc(spot, ARC, M_PI - opening, M_PI + opening);

    // The blades of grass are the random points of a texture made by MuJoCo, so it needs no files
    std::ostringstream assets;
    assets << "<texture name=\"grass\" type=\"2d\" builtin=\"flat\" rgb1=\"0.80 0.80 0.80\" mark=\"random\" markrgb=\"1 1 1\" "
              "random=\"0.35\" width=\"512\" height=\"512\"/>\n";
    for (const auto& [name, rgba] : {std::pair("grass_dark", "0.13 0.36 0.12 1"), std::pair("grass_light", "0.20 0.47 0.17 1")})
        assets << "<material name=\"" << name << "\" texture=\"grass\" texuniform=\"true\" texrepeat=\"0.5 0.5\" rgba=\"" << rgba
               << "\" specular=\"0\" shininess=\"0\" reflectance=\"0\"/>\n";
    assets << "<material name=\"chalk\" rgba=\"0.92 0.94 0.92 1\" specular=\"0\" reflectance=\"0\"/>\n";
    insert_before(xml, "</asset>", assets.str());
    // The shadows have more detail in a small scene: its size is that of what moves, without the grass
    insert_before(xml, "</mujoco>", "<statistic center=\"2 0 1\" extent=\"4\"/>\n");
    insert_before(xml, "</worldbody>", "<body name=\"pitch\">\n" + geoms.str() + "</body>\n");
}

/// The scene: a football pitch, the humanoid, the ball on a stand, and the wall of boxes
struct Scene
{
    Model model;
    RobotDescription humanoid;
    DQ ball_position;  // where it waits
};

static Scene build_scene()
{
    Scene result;
    SceneBuilder scene("flying kick");
    scene.set_timestep(TIMESTEP);
    scene.add_floor();
    scene.add_light("sun", 4*k_, DQ(0, 0.25, 0.15, -1), true);
    result.humanoid = scene.add_robot(GenericHumanoidRobot::description(), "humanoid_",
                                      pose(std::cos(HEADING/2) + std::sin(HEADING/2)*k_, DQ(0)));
    const DQ stand = 3.0*i_ - 1.9*j_;
    scene.add_cylinder("stand", pose(DQ(1), stand + 0.2*k_), 0.07, 0.2, BODY::FIXED, {0.16, 0.18, 0.24, 1});
    result.ball_position = stand + (0.4 + BALL_RADIUS)*k_;
    scene.add_sphere("ball", pose(DQ(1), result.ball_position), BALL_RADIUS, BODY::FREE, {0.95, 0.45, 0.10, 1}, BALL_MASS);
    // The wall, with the boxes of each row over the joints of the one below
    for (int row = 0; row < 6; row++)
        for (int column = 0; column < 5 - row % 2; column++)
        {
            const std::string name = "box_" + std::to_string(row + 1) + "_" + std::to_string(column + 1);
            const double y = 0.41*(column - 0.5*(4 - row % 2));
            const DQ turned = std::cos(M_PI/4) + std::sin(M_PI/4)*k_;
            scene.add_asset(name, "cardboard_box_medium", pose(turned, WALL_DISTANCE*i_ + y*j_ + 0.2505*row*k_));
        }
    result.model = scene.build();
    add_pitch(result.model.xml);
    // The boxes of the library are full
    const std::string full = " mass=\"1.5\"", empty = " mass=\"" + std::to_string(BOX_MASS) + "\"";
    int boxes = 0;
    for (std::size_t at = 0; (at = result.model.xml.find(full, at)) != std::string::npos; at += empty.size(), boxes++)
        result.model.xml.replace(at, full.size(), empty);
    if (boxes == 0)
        throw std::runtime_error("The scene does not have the mass of the boxes.");
    // The ball bounces. By default, a contact of MuJoCo is soft: at this speed, the ball would go through the foot
    const std::string geom = "<geom name=\"ball\"";
    result.model.xml.replace(result.model.xml.find(geom), geom.size(), geom + " priority=\"1\" solref=\"0.003 0.25\"");
    return result;
}

static bool is_now(const Simulator& sim, const double& time)
{
    return std::abs(sim.get_simulation_time() - time) < 0.5*TIMESTEP;
}

/// Simulates a step: the humanoid does what it has to do at that instant, and the ball is thrown with that velocity
static void step(Simulator& sim, const Scene& scene, const VectorXd& q_home, const DQ& ball_velocity)
{
    const double t = sim.get_simulation_time();
    // The twists are w + E_*(p_dot + cross(p, w))
    if (is_now(sim, THROW_TIME))
        sim.set_base_twist("ball", E_*ball_velocity);
    if (is_now(sim, JUMP_TIME))
    {
        const DQ p = sim.get_base_pose(scene.humanoid.floating_base).translation();
        const DQ w = JUMP_TURN*k_, v = JUMP_FORWARD*i_ + JUMP_UP*k_;
        sim.set_base_twist(scene.humanoid.floating_base, w + E_*(v + DQ_robotics::cross(p, w)));
    }
    move(sim, scene.humanoid, jump_and_kick(q_home, t), 1 - 0.7*smooth(t, SNAP_TIME + 0.4, 0.3));  // it gets softer to fall
    sim.trigger_next_simulation_step();
}

/// @return The velocity of the ball with which the kick sends it to the middle of the wall
static DQ find_best_throw(const Scene& scene)
{
    Simulator sim(Simulator::DISPLAY::HEADLESS);
    sim.load_model(scene.model);
    sim.reset_simulation("home");
    const VectorXd q_home = sim.get_joint_positions(scene.humanoid.joint_names);
    while (!is_now(sim, THROW_TIME))
        step(sim, scene, q_home, DQ(0));
    const Simulator::SimulationState start = sim.get_state();

    // Without the ball: the instant at which the foot goes towards the wall the fastest
    const std::string foot_site = "humanoid_right_foot";
    double kick_time = 0, foot_speed = 0;
    DQ foot(0), last = sim.get_site_pose(foot_site).translation();
    while (sim.get_simulation_time() < SNAP_TIME + 0.25)
    {
        step(sim, scene, q_home, DQ(0));
        const DQ p = sim.get_site_pose(foot_site).translation();
        const double speed = (p - last).q(1)/TIMESTEP;
        if (sim.get_simulation_time() > SNAP_TIME && speed > foot_speed)
        {
            foot_speed = speed;
            foot = p;
            kick_time = sim.get_simulation_time();
        }
        last = p;
    }

    DQ best(0);
    double best_speed = 0;
    int tries = 0, good = 0;
    for (double y = -0.10; y < 0.11; y += 0.025)
        for (double z = -0.05; z < 0.11 && !kill_this_process; z += 0.025)
        {
            // The velocity that takes the ball there, falling on the way
            const DQ target = foot + (BALL_RADIUS + 0.01)*i_ + y*j_ + z*k_;
            const double flight_time = kick_time - THROW_TIME;
            const DQ velocity = (target - scene.ball_position)*(1/flight_time) + 0.5*9.81*flight_time*k_;
            sim.set_state(start);
            // Until it arrives at the wall
            DQ p = scene.ball_position, before = p;
            while (sim.get_simulation_time() < kick_time + 0.6
                   && (sim.get_simulation_time() < kick_time || p.q(1) < WALL_DISTANCE - 0.4))
            {
                step(sim, scene, q_home, velocity);
                before = p;
                p = sim.get_base_pose("ball").translation();
            }
            const double speed = (p - before).q(1)/TIMESTEP;
            tries++;
            if (p.q(1) < WALL_DISTANCE - 0.4 || std::abs(p.q(2)) > 0.35 || p.q(3) < 0.5 || p.q(3) > 1.3)
                continue;
            good++;
            if (speed > best_speed)
            {
                best_speed = speed;
                best = velocity;
            }
        }
    if (kill_this_process)
        return DQ(0);
    if (good == 0)
        throw std::runtime_error("No kick sends the ball to the middle of the wall.");
    std::cout << good << " of " << tries << " kicks send the ball to the middle of the wall. The fastest one: " << best_speed << " m/s."
              << std::endl;
    return best;
}

/*********************************************
 * 2. RECORD
 * *******************************************/

/// @return When the foot hits the ball
static double record(const std::string& file)
{
    const Scene scene = build_scene();
    std::cout << "Looking for the best throw, which takes some seconds..." << std::endl;
    const DQ ball_velocity = find_best_throw(scene);
    if (kill_this_process)
        return 0;

    Simulator sim(Simulator::DISPLAY::HEADLESS);
    sim.load_model(scene.model);
    sim.reset_simulation("home");
    const VectorXd q_home = sim.get_joint_positions(scene.humanoid.joint_names);
    sim.add_trail_trajectory("trail of the foot", "humanoid_right_foot", Simulator::TRAIL_SOURCE::SITE, 400, 0.02,
                             {0.30, 0.65, 1.0, 0.7}, 4);
    sim.add_trail_trajectory("trail of the ball", "ball", Simulator::TRAIL_SOURCE::BODY, 1000, 0.03, {1.0, 0.6, 0.2, 0.7}, 4);

    double kick_time = 0;
    bool celebrated = false;
    sim.start_state_recording(file);
    while (sim.get_simulation_time() < DURATION && !kill_this_process)
    {
        step(sim, scene, q_home, ball_velocity);
        if (kick_time == 0)
            for (const Simulator::Contact& contact : sim.get_contacts("ball"))
                if (contact.other_body.rfind("humanoid_", 0) == 0)
                    kick_time = sim.get_simulation_time();
        if (kick_time > 0 && !celebrated)
            for (const Simulator::Contact& contact : sim.get_contacts("ball"))
                if (!celebrated && contact.other_body.rfind("box_", 0) == 0)
                {
                    // From both sides of the wall, towards its middle
                    for (const int side : {-1, 1})
                        sim.emit_confetti((WALL_DISTANCE - 0.6)*i_ + 1.5*side*j_ + 0.1*k_, 2.2*k_ - 1.0*side*j_ - 0.3*i_, 1, 9, 0.06);
                    celebrated = true;
                }
    }
    sim.stop_state_recording();
    if (kick_time == 0 && !kill_this_process)
        throw std::runtime_error("The foot did not reach the ball.");
    std::cout << "Recorded in " << file << "." << std::endl;
    return kick_time;
}

/*********************************************
 * 3. SHOW
 * *******************************************/

/// The speed of the replay and the camera at an instant of the recording
static void direct(Simulator& sim, const double& t, const double& kick_time)
{
    const double first = OPEN_TIME + 0.06, last = kick_time + 0.01;
    const double wall_time = kick_time + 0.28;  // about when the ball arrives
    // Slow in the air, less slow when the ball flies and hits the wall, and in real time before and after
    const double in_the_air = smooth(t, first - 0.12, 0.12)*(1 - smooth(t, last, 0.03));
    const double flying = smooth(t, last, 0.03)*(1 - smooth(t, wall_time + 0.35, 0.4));
    sim.set_replay_speed(std::pow(SLOW_MOTION, -in_the_air)*std::pow(SLOW_MOTION_BALL, -flying));

    // Meanwhile, the camera goes around the humanoid once, and then it follows the ball to the wall
    const double turn = smooth(t, first, last - first);
    const double close = smooth(t, first - 0.25, 0.25)*(1 - smooth(t, last, 0.25));
    const double wall = smooth(t, last, 0.25);
    const DQ target = (1.0 - 0.6*close + 1.4*wall)*i_ + (1.0 + 0.35*close)*k_;
    sim.set_camera_view({target, 5.2 - 1.9*close - 0.2*wall, 65 + 360*turn - 25*wall, -8 - 5*std::sin(M_PI*turn)});
}

static void show(const std::string& file, const double& kick_time)
{
    Simulator sim(Simulator::DISPLAY::WINDOW, "", 1600, 960);
    sim.load_state_recording(file);  // the file has the model and the trails
    sim.set_site_frame_view(false);
    for (const PANEL panel : {PANEL::SCENE, PANEL::PROPERTIES, PANEL::JOINTS, PANEL::SENSORS, PANEL::VISUALIZATION,
                              PANEL::PROFILER, PANEL::PLOTS, PANEL::MESSAGES})
        sim.set_panel_visible(panel, false);

    direct(sim, 0, kick_time);
    sim.start_simulation();
    while (!sim.should_close_window() && !kill_this_process)
    {
        // When it is paused, the camera is free
        if (sim.is_replaying() && sim.is_simulation_running())
        {
            const double t = sim.get_replay_time();
            if (t >= sim.get_replay_duration())
                sim.stop_simulation();  // Play shows it again
            else
                direct(sim, t, kick_time);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
}


int main(int argc, char** argv)
{
    std::signal(SIGINT, sig_int_handler);
    std::cout << std::fixed << std::setprecision(2);
    try
    {
        const std::string file = "flying_kick.mjrec";
        const double kick_time = record(file);
        if (!kill_this_process && !(argc > 1 && std::string(argv[1]) == "headless"))
            show(file, kick_time);
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << std::endl;
        return 1;
    }
    return 0;
}
