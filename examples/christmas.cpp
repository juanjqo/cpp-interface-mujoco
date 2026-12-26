/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

/**
Christmas example.

A humanoid with a Christmas hat rides a sled, pulled by nine quadrupeds with antlers. The first one, Rudolph, has a red nose
that shines. They go around a Christmas tree while it snows.

Nothing moves the sled but the reindeer: they are tied to it, and to each other, with ropes that only pull (tendons of
MuJoCo), and they push the floor with their feet. The sled slides on its runners, which have little friction. The humanoid
is held to its seat by a weld (its seat belt), and its joints are driven by torques.

The parts of the reindeer, the hat and the sled are objects added to a body of a robot (or of the sled) with
DQ_MujocoSceneBuilder. What the builder does not have (the ropes, the trees and the colors of the materials) is added to the
XML of the scene before it is loaded.
*/

#include "dqrobotics_extensions/interfaces/mujoco/DQ_MujocoInterface.h"
#include "dqrobotics_extensions/interfaces/mujoco/DQ_MujocoSceneBuilder.h"
#include "dqrobotics_extensions/interfaces/mujoco/robots/GenericHumanoidRobot.h"
#include "dqrobotics_extensions/interfaces/mujoco/robots/GenericQuadrupedRobot.h"
#include <marinholab/sas/core/sas_clock.hpp>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <csignal>
#include <exception>
#include <iostream>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace DQ_robotics;
using namespace DQ_robotics_extensions;
using namespace Eigen;
using marinholab::sas::core::Clock;
using BODY = DQ_MujocoSceneBuilder::BODY;
using PANEL = DQ_MujocoInterface::PANEL;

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

constexpr double SAMPLING_TIME = 0.01;  // of the control loop, in seconds
constexpr double RADIUS = 6;            // of the path, around the tree, in meters
constexpr int SNOWFLAKES = 200;

const Vector4d RED(0.75, 0.05, 0.07, 1), WHITE(0.95, 0.95, 0.97, 1), GOLD(0.90, 0.68, 0.20, 1), GREEN(0.05, 0.40, 0.15, 1);
const Vector4d FUR(0.45, 0.28, 0.16, 1), ANTLER(0.80, 0.68, 0.50, 1), BLACK(0.05, 0.04, 0.04, 1), WOOD(0.35, 0.20, 0.10, 1);

/// The pose with the rotation r (a unit quaternion) and the position p (a pure quaternion)
static DQ pose(const DQ& r, const DQ& p)
{
    return r + 0.5*E_*p*r;
}

static DQ rotation(const double& angle, const DQ& axis)
{
    return std::cos(angle/2) + std::sin(angle/2)*axis;
}

/// A pose on the path, after some meters, and at some distance to its left. Its x axis points forward
static DQ on_the_path(const double& meters, const double& left, const double& height)
{
    const double angle = meters/RADIUS;
    return pose(rotation(angle + M_PI/2, k_),
                (RADIUS - left)*(std::cos(angle)*i_ + std::sin(angle)*j_) + height*k_);
}

/*********************************************
 * THE SCENE
 * *******************************************/

/// Adds objects that are only seen, fixed to a body
class Decorator
{
public:
    Decorator(DQ_MujocoSceneBuilder& scene, const std::string& body): scene_(scene), body_(body) {}

    void sphere(const std::string& name, const DQ& p, const double& radius, const Vector4d& color)
    {
        scene_.add_sphere(full_name(name), pose(DQ(1), p), radius, BODY::FIXED, color, MASS, body_);
        scene_.set_collisions(full_name(name), false);
    }

    /// A bar with round ends, from a point to another one
    void bar(const std::string& name, const DQ& from, const DQ& to, const double& radius, const Vector4d& color)
    {
        const DQ line = to - from;
        const DQ direction = line.normalize();
        const DQ r = (1 - direction*k_).normalize();  // from z to the direction (which is never -z here)
        scene_.add_capsule(full_name(name), pose(r, 0.5*(from + to)), radius, line.vec4().norm()/2, BODY::FIXED, color, MASS,
                           body_);
        scene_.set_collisions(full_name(name), false);
    }

    void box(const std::string& name, const DQ& x, const Vector3d& half_sizes, const Vector4d& color)
    {
        scene_.add_box(full_name(name), x, half_sizes, BODY::FIXED, color, MASS, body_);
        scene_.set_collisions(full_name(name), false);
    }

    std::string full_name(const std::string& name) const { return body_ + "_" + name; }

private:
    static constexpr double MASS = 0.01;  // in kg
    DQ_MujocoSceneBuilder& scene_;
    std::string body_;
};

struct Reindeer
{
    std::string name;
    double meters, left;  // where it starts, on the path: ahead of the sled, and at the left
    DQ_MujocoRobotDescription robot;
};

/// A quadruped with a neck, a head, antlers and a tail
static void add_reindeer(DQ_MujocoSceneBuilder& scene, Reindeer& reindeer)
{
    const std::string prefix = reindeer.name + "_";
    reindeer.robot = scene.add_robot(GenericQuadrupedRobot::description(), prefix,
                                     on_the_path(reindeer.meters, reindeer.left, 0));
    const std::string trunk = reindeer.robot.floating_base;
    const bool is_rudolph = reindeer.name == "Rudolph";

    Decorator parts(scene, trunk);
    parts.bar("neck", 0.17*i_ + 0.02*k_, 0.27*i_ + 0.17*k_, 0.035, FUR);
    parts.bar("head", 0.27*i_ + 0.19*k_, 0.37*i_ + 0.165*k_, 0.036, FUR);
    parts.sphere("nose", 0.41*i_ + 0.165*k_, is_rudolph ? 0.024 : 0.015, is_rudolph ? Vector4d(1, 0.05, 0.05, 1) : BLACK);
    parts.bar("tail", -0.20*i_ + 0.03*k_, -0.235*i_ + 0.055*k_, 0.018, WHITE);
    parts.bar("collar", 0.195*i_ - 0.03*j_ + 0.07*k_, 0.195*i_ + 0.03*j_ + 0.07*k_, 0.030, RED);
    for (const int side : {1, -1})
    {
        const std::string s = side > 0 ? "left_" : "right_";
        const DQ y = side*j_;
        parts.sphere(s + "eye", 0.335*i_ + 0.030*y + 0.195*k_, 0.008, BLACK);
        parts.bar(s + "ear", 0.262*i_ + 0.030*y + 0.205*k_, 0.250*i_ + 0.065*y + 0.215*k_, 0.010, FUR);
        // The antlers: a beam with two parts, and three tines
        const DQ base = 0.275*i_ + 0.018*y + 0.215*k_, middle = 0.235*i_ + 0.085*y + 0.300*k_, tip = 0.275*i_ + 0.120*y + 0.400*k_;
        parts.bar(s + "beam_1", base, middle, 0.008, ANTLER);
        parts.bar(s + "beam_2", middle, tip, 0.007, ANTLER);
        parts.bar(s + "tine_1", 0.5*(base + middle), 0.310*i_ + 0.060*y + 0.300*k_, 0.006, ANTLER);
        parts.bar(s + "tine_2", middle, 0.190*i_ + 0.115*y + 0.350*k_, 0.006, ANTLER);
        parts.bar(s + "tine_3", 0.5*(middle + tip), 0.310*i_ + 0.090*y + 0.385*k_, 0.006, ANTLER);
    }

    // Where the ropes are tied
    scene.add_site(prefix + "front", pose(DQ(1), 0.20*i_), 0.008, RED, trunk);
    scene.add_site(prefix + "back", pose(DQ(1), -0.20*i_), 0.008, RED, trunk);
    if (is_rudolph)
    {
        parts.sphere("nose_glow_1", 0.41*i_ + 0.165*k_, 0.040, {1, 0.1, 0.1, 0.35});
        parts.sphere("nose_glow_2", 0.41*i_ + 0.165*k_, 0.065, {1, 0.1, 0.1, 0.20});
    }
}

/// A curved hat, from the point of view of the head: a white brim, a red cone that falls to one side, and a white ball
static void add_hat(DQ_MujocoSceneBuilder& scene, const std::string& body, const DQ& head)
{
    Decorator hat(scene, body);
    constexpr int BRIM = 14, CONE = 9;
    for (int n = 0; n < BRIM; n++)
    {
        const double a = 2*M_PI*n/BRIM;
        hat.sphere("hat_brim_" + std::to_string(n + 1), head + 0.064*std::cos(a)*i_ + 0.064*std::sin(a)*j_ + 0.045*k_,
                   0.022, WHITE);
    }
    DQ p;
    for (int n = 0; n < CONE; n++)
    {
        const double s = static_cast<double>(n)/(CONE - 1);
        p = head - (0.10*s*s)*i_ + (0.07*s*s)*j_ + (0.055 + 0.20*s - 0.07*s*s)*k_;
        hat.sphere("hat_" + std::to_string(n + 1), p, 0.066 - 0.048*s, RED);
    }
    hat.sphere("hat_ball", p - 0.02*i_ + 0.012*j_ - 0.012*k_, 0.030, WHITE);
}

constexpr double DECK_HEIGHT = 0.22;     // of the sled, in meters
constexpr double RUNNER_RADIUS = 0.02;

static void add_sled(DQ_MujocoSceneBuilder& scene)
{
    scene.add_box("sled", on_the_path(0, 0, DECK_HEIGHT), {0.68, 0.28, 0.015}, BODY::FREE, WOOD, 6);
    scene.set_collisions("sled", false);
    Decorator parts(scene, "sled");
    const double floor = -DECK_HEIGHT + RUNNER_RADIUS;
    for (const int side : {1, -1})
    {
        const std::string s = side > 0 ? "left_" : "right_";
        const DQ y = 0.24*side*j_;
        // The only part that touches the floor
        scene.add_capsule("sled_" + s + "runner", pose(rotation(M_PI/2, j_), y + floor*k_), RUNNER_RADIUS, 0.66, BODY::FIXED,
                          GOLD, 1.5, "sled");
        scene.set_friction("sled_" + s + "runner", 0.03);
        // Its curved front
        DQ from = 0.66*i_ + y + floor*k_;
        for (int n = 1; n <= 7; n++)
        {
            const double a = n*M_PI/6;
            const DQ to = (0.66 + 0.15*std::sin(a))*i_ + y + (floor + 0.15*(1 - std::cos(a)))*k_;
            if (n < 7)
                parts.bar(s + "curl_" + std::to_string(n), from, to, RUNNER_RADIUS, GOLD);
            else
                parts.sphere(s + "curl_7", from, 0.03, GOLD);
            from = to;
        }
        for (const double x : {-0.5, 0.0, 0.5})
            parts.bar(s + "post_" + std::to_string(static_cast<int>(10*x + 6)), x*i_ + y + floor*k_, x*i_ + y, 0.014, GOLD);
        parts.box(s + "side", pose(DQ(1), -0.05*i_ + 0.28*side*j_ + 0.11*k_), {0.60, 0.015, 0.11}, RED);
        parts.bar(s + "side_edge", -0.65*i_ + 0.28*side*j_ + 0.22*k_, 0.55*i_ + 0.28*side*j_ + 0.22*k_, 0.018, GOLD);
        scene.add_site("sled_" + s + "front", pose(DQ(1), 0.68*i_ + 0.15*side*j_), 0.01, RED, "sled");
    }
    parts.box("front", pose(rotation(0.35, j_), 0.60*i_ + 0.13*k_), {0.015, 0.28, 0.15}, RED);
    parts.box("seat", pose(DQ(1), 0.05*i_ + 0.15*k_), {0.17, 0.26, 0.135}, WOOD);
    parts.box("back", pose(rotation(-0.12, j_), -0.17*i_ + 0.32*k_), {0.02, 0.27, 0.32}, RED);
    parts.bar("back_edge", -0.21*i_ - 0.27*j_ + 0.64*k_, -0.21*i_ + 0.27*j_ + 0.64*k_, 0.022, GOLD);

    // The presents, with their ribbons
    struct Present { DQ p; double half_size; Vector4d color, ribbon; };
    const std::vector<Present> presents = {{-0.36*i_ + 0.13*j_ + 0.115*k_, 0.10, GREEN, GOLD},
                                           {-0.36*i_ - 0.13*j_ + 0.125*k_, 0.11, {0.10, 0.25, 0.65, 1}, WHITE},
                                           {-0.56*i_ + 0.13*j_ + 0.105*k_, 0.09, WHITE, RED},
                                           {-0.56*i_ - 0.12*j_ + 0.105*k_, 0.09, {0.55, 0.15, 0.55, 1}, GOLD},
                                           {-0.42*i_ + 0.02*j_ + 0.325*k_, 0.09, RED, WHITE}};
    for (std::size_t n = 0; n < presents.size(); n++)
    {
        const auto& [p, h, color, ribbon] = presents[n];
        const std::string name = "present_" + std::to_string(n + 1);
        parts.box(name, pose(DQ(1), p), Vector3d::Constant(h), color);
        parts.box(name + "_ribbon_1", pose(DQ(1), p), {0.015, h + 0.003, h + 0.003}, ribbon);
        parts.box(name + "_ribbon_2", pose(DQ(1), p), {h + 0.003, 0.015, h + 0.003}, ribbon);
        parts.sphere(name + "_bow_1", p + 0.022*i_ + (h + 0.015)*k_, 0.02, ribbon);
        parts.sphere(name + "_bow_2", p - 0.022*i_ + (h + 0.015)*k_, 0.02, ribbon);
    }
}

/*********************************************
 * WHAT IS ADDED TO THE XML
 * *******************************************/

static void replace(std::string& xml, const std::string& text, const std::string& new_text)
{
    const std::size_t position = xml.find(text);
    if (position == std::string::npos)
        throw std::runtime_error("The XML of the scene does not have: " + text);
    xml.replace(position, text.size(), new_text);
}

/// Changes an attribute of a material (the text between its quotes)
static void set_material_attribute(std::string& xml, const std::string& material, const std::string& attribute,
                                   const std::string& value)
{
    const std::size_t start = xml.find("<material name=\"" + material + "\"");
    const std::size_t found = xml.find(" " + attribute + "=\"", start);
    if (start == std::string::npos || found == std::string::npos || found > xml.find('>', start))
        throw std::runtime_error("The scene does not have the " + attribute + " of the material " + material);
    const std::size_t text = found + attribute.size() + 3;
    xml.replace(text, xml.find('"', text) - text, value);
}

/// Gives a material the color of some fur, which does not shine
static void set_fur(std::string& xml, const std::string& material, const std::string& rgba)
{
    set_material_attribute(xml, material, "rgba", rgba);
    set_material_attribute(xml, material, "metallic", "0");
    set_material_attribute(xml, material, "roughness", "0.9");
}

/// Adds the cones of a tree to the assets, and returns the tree: a trunk and three cones with snow
static std::string tree(std::string& assets, const std::string& name, const double& x, const double& y, const double& height)
{
    std::ostringstream body, cones;
    body << "<body name=\"" << name << "\" pos=\"" << x << " " << y << " 0\">\n"
         << "<geom type=\"cylinder\" size=\"" << 0.05*height << " " << 0.1*height << "\" pos=\"0 0 " << 0.1*height
         << "\" rgba=\"0.3 0.18 0.1 1\" contype=\"0\" conaffinity=\"0\"/>\n";
    for (int n = 0; n < 3; n++)
        for (const bool snow : {false, true})
        {
            const double size = height*(1 - 0.24*n)*(snow ? 0.62 : 1);  // the snow covers the top of each cone
            const std::string cone = name + (snow ? "_snow_" : "_cone_") + std::to_string(n + 1);
            const double top = height*(0.60 + 0.20*n) + (snow ? 0.012*height : 0);
            cones << "<mesh name=\"" << cone << "\" builtin=\"cone\" params=\"24 0\" scale=\"" << 0.30*size << " " << 0.30*size
                  << " " << 0.22*size << "\"/>\n";
            body << "<geom type=\"mesh\" mesh=\"" << cone << "\" pos=\"0 0 " << top - 0.22*size << "\" rgba=\""
                 << (snow ? "0.93 0.95 1 1" : "0.04 0.30 0.13 1") << "\" contype=\"0\" conaffinity=\"0\"/>\n";
        }
    assets += cones.str();
    return body.str();  // still open, to decorate it
}

static std::string trees(std::string& assets)
{
    // The Christmas tree, with its balls and its star
    const double height = 3.6;
    std::ostringstream xml;
    xml << tree(assets, "christmas_tree", 0, 0, height);
    const std::vector<std::string> colors = {"0.9 0.1 0.1 1", "0.95 0.75 0.2 1", "0.2 0.45 0.95 1", "0.85 0.3 0.8 1"};
    int number = 0;
    for (int n = 0; n < 3; n++)
        for (int k = 0; k < 14 - 3*n; k++)
        {
            const double a = 2*M_PI*k/(14 - 3*n) + 0.4*n, size = height*(1 - 0.24*n);
            xml << "<geom type=\"sphere\" size=\"0.06\" pos=\"" << 0.29*size*std::cos(a) << " " << 0.29*size*std::sin(a) << " "
                << height*(0.60 + 0.20*n) - 0.43*size << "\" material=\"shining\" rgba=\"" << colors[number++ % colors.size()]
                << "\" contype=\"0\" conaffinity=\"0\"/>\n";
        }
    for (int k = 0; k < 5; k++)
    {
        const double a = 2*M_PI*k/5;
        xml << "<geom type=\"capsule\" size=\"0.03\" fromto=\"0 0 " << height + 0.1 << " 0 " << 0.2*std::sin(a) << " "
            << height + 0.1 + 0.2*std::cos(a) << "\" material=\"shining\" rgba=\"1 0.85 0.2 1\" contype=\"0\" conaffinity=\"0\"/>\n";
    }
    xml << "</body>\n";

    // The forest
    std::mt19937 generator(24);
    std::uniform_real_distribution<double> random(0, 1);
    for (int k = 0; k < 26; k++)
    {
        const double a = 2*M_PI*(k + 0.6*random(generator))/26, distance = RADIUS + 7 + 5*random(generator);
        xml << tree(assets, "tree_" + std::to_string(k + 1), distance*std::cos(a), distance*std::sin(a),
                    2 + 2*random(generator)) << "</body>\n";
    }
    return xml.str();
}

/// A rope between two sites: it only pulls. Without a length, it does nothing (the reins)
static std::string rope(const std::string& name, const std::string& site, const std::string& other_site, const double& length = 0)
{
    std::ostringstream xml;
    xml << "<spatial name=\"" << name << "\" width=\"0.006\" rgba=\"0.55 0.05 0.05 1\"";
    if (length > 0)
        xml << " limited=\"true\" range=\"0 " << length << "\"";
    xml << "><site site=\"" << site << "\"/><site site=\"" << other_site << "\"/></spatial>\n";
    return xml.str();
}

/*********************************************
 * THE CONTROLLERS
 * *******************************************/

/// A trot along the path, at a distance from the sled that keeps the ropes tight (see also demo.cpp)
class Trot
{
public:
    Trot(DQ_MujocoInterface& mi, const Reindeer& reindeer, const double& phase): mi_(mi), reindeer_(reindeer), phase_(phase) {}

    void update(const double& t, const DQ& sled)
    {
        const DQ x = mi_.get_base_pose(reindeer_.robot.floating_base);
        const VectorXd p = x.translation().vec3(), p_sled = sled.translation().vec3();
        const VectorXd forward = (x.P()*i_*conj(x.P())).vec3();
        const double angle = std::atan2(p(1), p(0));

        // Steer towards the path, and back to it if the reindeer is inside or outside
        const double left = RADIUS - std::hypot(p(0), p(1)) - reindeer_.left;
        const double heading = angle + M_PI/2 - std::clamp(1.5*left, -0.6, 0.6);
        const double error = std::remainder(heading - std::atan2(forward(1), forward(0)), 2*M_PI);
        const double turn = std::clamp(0.015 + 0.25*error, -0.08, 0.08);

        // Longer steps if it is behind its place, and shorter if it is ahead
        const double ahead = RADIUS*std::remainder(angle - std::atan2(p_sled(1), p_sled(0)), 2*M_PI);
        const double length = std::min(1.0, t/2)*std::clamp(STEP + 0.4*(reindeer_.meters + 0.05 - ahead), 0.5*STEP, 1.25*STEP);

        VectorXd q(8);
        for (int leg = 0; leg < 4; leg++)  // FL, FR, RL, RR: the diagonal pairs move out of phase
        {
            const bool is_left = leg % 2 == 0;
            const bool is_first_pair = leg == 0 || leg == 3;
            const double step = length + std::min(1.0, t/2)*(is_left ? -turn : turn);
            const double phase = std::fmod(t/PERIOD + phase_ + (is_first_pair ? 0.0 : 0.5), 1.0);
            double foot_x, foot_z = -HEIGHT;
            if (phase < STANCE)  // on the ground: it moves backwards, which pushes the robot forwards
                foot_x = step*(0.5 - phase/STANCE);
            else                 // in the air
            {
                const double s = (phase - STANCE)/(1 - STANCE);
                foot_x = step*(-0.5*std::cos(M_PI*s));
                foot_z += std::min(1.0, t)*LIFT*std::sin(M_PI*s);
            }
            // Inverse kinematics of the leg: two links of 0.15 m
            const double distance = std::min(std::hypot(foot_x, foot_z), 0.299);
            const double knee = -2*std::acos(distance/0.3);
            q(2*leg) = -knee/2 + std::atan2(-foot_x, -foot_z);
            q(2*leg + 1) = knee;
        }
        mi_.set_joint_target_positions(reindeer_.robot.joint_names, q);
    }

private:
    static constexpr double STEP = 0.14, LIFT = 0.05, HEIGHT = 0.24;  // in meters
    static constexpr double PERIOD = 0.36, STANCE = 0.55;             // in seconds, and a fraction of the period

    DQ_MujocoInterface& mi_;
    Reindeer reindeer_;
    double phase_;
};

/// The humanoid: seated, with the reins in its left hand, it waves with the right one
class Rider
{
public:
    Rider(DQ_MujocoInterface& mi, const DQ_MujocoRobotDescription& robot): mi_(mi), robot_(robot) {}

    /// Seats it, and fastens its belt
    void sit(const DQ& sled)
    {
        mi_.set_base_pose(robot_.floating_base, sled*pose(DQ(1), -0.02*i_ + 0.45*k_));
        mi_.set_joint_positions(robot_.joint_names, posture(0));
        mi_.set_weld_enabled("seat_belt", true);
    }

    void update(const double& t)
    {
        VectorXd kp = VectorXd::Constant(29, 60.0), kd = VectorXd::Constant(29, 2.0);
        kp.head(15).setConstant(200.0);  // the legs and the waist
        kd.head(15).setConstant(5.0);
        const VectorXd zero = VectorXd::Zero(29);
        mi_.set_joint_motor_commands(robot_.joint_names, posture(t), zero, zero, kp, kd);
    }

private:
    static VectorXd posture(const double& t)
    {
        VectorXd q = VectorXd::Zero(29);
        for (const int side : {0, 1})
        {
            const int leg = 6*side;
            q(leg) = -1.45;                            // hip pitch
            q(leg + 1) = side == 0 ? 0.12 : -0.12;     // hip roll
            q(leg + 3) = 1.45;                         // knee
        }
        q(12) = 0.25*std::sin(0.7*t);  // it looks around
        // Left arm: shoulder pitch, roll, yaw, elbow
        q(15) = -0.55;
        q(16) = 0.15;
        q(18) = 0.6 + 0.08*std::sin(2*M_PI*t/0.72);
        // Right arm: raised, and the forearm goes from side to side
        q(22) = -0.2;
        q(23) = -1.5;
        q(24) = -1.5;
        q(25) = -0.1 + 0.4*std::sin(6*t);
        return q;
    }

    DQ_MujocoInterface& mi_;
    DQ_MujocoRobotDescription robot_;
};

/// Snowflakes around the sled. They are only moved, without physics
class Snow
{
public:
    static void add(DQ_MujocoSceneBuilder& scene)
    {
        for (int n = 0; n < SNOWFLAKES; n++)
        {
            scene.add_sphere(name(n), pose(DQ(1), -1*k_), 0.012, BODY::KINEMATIC, WHITE);
            scene.set_collisions(name(n), false);
        }
    }

    explicit Snow(DQ_MujocoInterface& mi): mi_(mi)
    {
        std::mt19937 generator(12);
        std::uniform_real_distribution<double> random(0, 1);
        for (int n = 0; n < SNOWFLAKES; n++)
            flakes_.push_back({SIZE*random(generator), SIZE*random(generator), HEIGHT*random(generator),
                               0.5 + 0.4*random(generator), 2*M_PI*random(generator)});
    }

    void update(const double& t, const DQ& center)
    {
        const VectorXd c = center.vec3();
        // A flake that leaves the box around the center comes in at the other side
        auto inside = [](const double& x, const double& middle) {
            return middle + std::remainder(x - middle, SIZE);
        };
        for (int n = 0; n < SNOWFLAKES; n++)
        {
            const Flake& f = flakes_[n];
            const double x = inside(f.x + 0.15*std::sin(t + f.phase), c(0));
            const double y = inside(f.y + 0.15*std::cos(0.8*t + f.phase), c(1));
            const double z = HEIGHT - std::fmod(HEIGHT - f.z + f.speed*t, HEIGHT);
            mi_.set_body_pose(name(n), pose(DQ(1), x*i_ + y*j_ + z*k_));
        }
    }

private:
    static constexpr double SIZE = 9, HEIGHT = 3.5;  // of the box, in meters
    struct Flake { double x, y, z, speed, phase; };
    static std::string name(const int& n) { return "snowflake_" + std::to_string(n + 1); }

    DQ_MujocoInterface& mi_;
    std::vector<Flake> flakes_;
};


/// The view goes with the sled, from the outside of the path, until it is moved with the mouse
class Cameraman
{
public:
    explicit Cameraman(DQ_MujocoInterface& mi): mi_(mi) {}

    void update(const double& t, const DQ& center)
    {
        if (!following_)
            return;
        const auto view = mi_.get_camera_view();
        if (shown_ && (view.target != view_.target || view.distance != view_.distance || view.azimuth != view_.azimuth
                       || view.elevation != view_.elevation))
        {
            following_ = false;
            mi_.set_camera_tracking("Comet_trunk");  // from here on, only its position
            return;
        }
        const VectorXd c = center.vec3();
        const double angle = 180/M_PI*std::atan2(c(1), c(0));
        // Towards the tree and the sled, sometimes more from the front, and sometimes more from the side
        mi_.set_camera_view({c(0)*i_ + c(1)*j_ + 0.70*k_, 5.0, angle + 180 + 30 + 25*std::sin(0.25*t), -10});
        view_ = mi_.get_camera_view();
        shown_ = true;
    }

private:
    DQ_MujocoInterface& mi_;
    DQ_MujocoInterface::CameraView view_;
    bool following_ = true, shown_ = false;
};


int main()
{
    std::signal(SIGINT, sig_int_handler);
    try
    {
        //----------------------------------------------------------------------------------------
        // The scene
        //----------------------------------------------------------------------------------------
        DQ_MujocoSceneBuilder scene("christmas");
        scene.add_floor();
        scene.add_light("moon", 6*k_, DQ(0, 0.4, 0.3, -1), true);
        add_sled(scene);
        const auto humanoid = scene.add_robot(GenericHumanoidRobot::description(), "humanoid_", on_the_path(-2, 0, 0));
        add_hat(scene, "humanoid_torso_link", 0.006*i_ + 0.385*k_);
        scene.add_weld("seat_belt", humanoid.floating_base, "sled");

        // Four pairs and Rudolph, from the sled to the front
        std::vector<Reindeer> reindeer;
        const std::vector<std::string> names = {"Donner", "Blitzen", "Comet", "Cupid", "Prancer", "Vixen", "Dasher", "Dancer"};
        for (std::size_t n = 0; n < names.size(); n++)
            reindeer.push_back({names[n], 1.45 + 0.85*static_cast<double>(n/2), n % 2 == 0 ? 0.30 : -0.30, {}});
        reindeer.push_back({"Rudolph", 1.45 + 0.85*4, 0, {}});
        for (Reindeer& r : reindeer)
            add_reindeer(scene, r);
        Snow::add(scene);

        DQ_MujocoModel model = scene.build();
        std::string assets, ropes = "<tendon>\n";
        const std::string forest = trees(assets);
        auto tie = [&](const std::string& site, const DQ& p, const std::string& other_site, const DQ& other_p) {
            ropes += rope("rope_" + site, site, other_site, (p - other_p).vec4().norm() + 0.01);
        };
        // Where the ropes of a reindeer are tied at the start, seen from its trunk
        auto tied = [](const Reindeer& r, const double& x) {
            return (on_the_path(r.meters, r.left, 0.27)*pose(DQ(1), x*i_)).translation();
        };
        for (std::size_t n = 0; n < reindeer.size(); n++)
        {
            const Reindeer& r = reindeer[n];
            if (n < 2)
                tie("sled_" + std::string(n == 0 ? "left_" : "right_") + "front",
                    (on_the_path(0, 0, DECK_HEIGHT)*pose(DQ(1), 0.68*i_ + (n == 0 ? 0.15 : -0.15)*j_)).translation(),
                    r.name + "_back", tied(r, -0.20));
            if (n < 8)
            {
                const Reindeer& next = reindeer[std::min<std::size_t>(n + 2, 8)];
                tie(r.name + "_front", tied(r, 0.20), next.name + "_back", tied(next, -0.20));
            }
        }
        ropes += rope("left_rein", "humanoid_left_hand", "Donner_front") + rope("right_rein", "humanoid_left_hand", "Blitzen_front");
        assets += "<material name=\"shining\" emission=\"1\"/>\n";
        for (const std::string part : {"nose", "nose_glow_1", "nose_glow_2"})
        {
            const std::string geom = "<geom name=\"Rudolph_trunk_" + part + "\"";
            replace(model.xml, geom, geom + " material=\"shining\"");
        }
        replace(model.xml, "</asset>", assets + "</asset>");
        replace(model.xml, "</worldbody>", forest + "</worldbody>");
        replace(model.xml, "</mujoco>", ropes + "</tendon>\n</mujoco>");

        // Snow on the floor, and the night
        replace(model.xml, "rgb1=\"0.2 0.3 0.4\" rgb2=\"0.1 0.2 0.3\" markrgb=\"0.8 0.8 0.8\"",
                "rgb1=\"0.80 0.84 0.92\" rgb2=\"0.77 0.81 0.90\" markrgb=\"0.74 0.78 0.88\"");
        replace(model.xml, "rgb1=\"0.3 0.5 0.7\" rgb2=\"0 0 0\"", "rgb1=\"0.10 0.14 0.30\" rgb2=\"0.01 0.01 0.05\"");
        replace(model.xml, "reflectance=\"0.2\"", "reflectance=\"0\"");
        replace(model.xml, "ambient=\"0.3 0.3 0.3\" diffuse=\"0.6 0.6 0.6\"", "ambient=\"0.25 0.25 0.30\" diffuse=\"0.25 0.25 0.25\"");
        // The colors of the reindeer
        for (const Reindeer& r : reindeer)
        {
            set_fur(model.xml, r.name + "_trunk", "0.45 0.28 0.16 1");
            set_fur(model.xml, r.name + "_link", "0.52 0.34 0.20 1");
            set_fur(model.xml, r.name + "_joint", "0.28 0.16 0.09 1");
        }

        DQ_MujocoInterface mi(DQ_MujocoInterface::RENDERING::WINDOW, "", 1600, 960);
        mi.load_model(model);
        mi.set_site_frame_view(false);
        for (const PANEL panel : {PANEL::SCENE, PANEL::PROPERTIES, PANEL::JOINTS, PANEL::SENSORS, PANEL::VISUALIZATION,
                                  PANEL::PROFILER, PANEL::PLOTS, PANEL::MESSAGES})
            mi.set_panel_visible(panel, false);
        auto moon = mi.get_light_properties("moon");
        moon.color = {0.45, 0.48, 0.60};
        mi.set_light_properties("moon", moon);

        //----------------------------------------------------------------------------------------
        // The controllers
        //----------------------------------------------------------------------------------------
        Rider rider(mi, humanoid);
        Snow snow(mi);
        Cameraman cameraman(mi);
        std::vector<Trot> trots;
        for (std::size_t n = 0; n < reindeer.size(); n++)
            trots.emplace_back(mi, reindeer[n], 0.37*static_cast<double>(n));
        auto start = [&]() {
            mi.reset_simulation("home");
            rider.sit(mi.get_base_pose("sled"));
        };
        start();

        mi.start_simulation();
        double previous_time = 0;
        Clock clock(SAMPLING_TIME);
        clock.init();
        while (!mi.should_close_window() && !kill_this_process)
        {
            const double t = mi.get_simulation_time();
            if (t < previous_time)  // the simulation was reset (e.g., in the GUI)
                start();
            previous_time = t;
            const DQ sled = mi.get_base_pose("sled");
            for (Trot& trot : trots)
                trot.update(t, sled);
            rider.update(t);
            const DQ center = 0.5*(sled.translation() + mi.get_base_pose("Rudolph_trunk").translation());
            snow.update(t, center);
            cameraman.update(t, center);
            clock.update_and_sleep();
        }
        mi.stop_simulation();
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << std::endl;
        return 1;
    }
    return 0;
}
