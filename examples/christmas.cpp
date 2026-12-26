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

The bodies of the reindeer, the hat and the sled are meshes added to the bodies of the robots (or to the sled) with
DQ_MujocoSceneBuilder, which also sets their materials. The forest is a model, christmas_scene/forest.xml. What the builder does
not have (the ropes, the sky, the glow of the lights and the colors of the materials of the robots) is added to the XML of the
scene before it is loaded. The files of christmas_scene were made with the scripts of tools/christmas.

The window is drawn with the realistic images (Filament), if they are available. Without a GPU they are slow:
./christmas classic uses the renderer of MuJoCo.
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
#include <fstream>
#include <iostream>
#include <iterator>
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
using MATERIAL = DQ_MujocoSceneBuilder::MATERIAL;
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
constexpr int SNOWFLAKES = 350;

const std::string SCENE = "christmas_scene/";  // the folder of its files, next to the executable

const Vector4d RED(0.50, 0.015, 0.025, 1), WHITE(0.90, 0.90, 0.93, 1), GOLD(1, 0.77, 0.34, 1), CREAM(0.75, 0.66, 0.54, 1);
const Vector4d FUR(0.19, 0.088, 0.040, 1), ANTLER(0.42, 0.29, 0.17, 1), BLACK(0.012, 0.010, 0.010, 1);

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

/// Adds meshes that are only seen, fixed to a body, from the folder christmas_scene
class Decorator
{
public:
    Decorator(DQ_MujocoSceneBuilder& scene, const std::string& body, const DQ& x = DQ(1)): scene_(scene), body_(body), x_(x) {}

    void add(const std::string& mesh, const Vector4d& color, const double& metallic, const double& roughness)
    {
        add_mesh(mesh, color);
        scene_.set_material(full_name(mesh), metallic, roughness);
    }

    void add(const std::string& mesh, const Vector4d& color, const DQ_MujocoSceneBuilder::MATERIAL& material)
    {
        add_mesh(mesh, color);
        scene_.set_material(full_name(mesh), material);
    }

    std::string full_name(const std::string& mesh) const { return body_ + "_" + mesh; }

private:
    static constexpr double MASS = 0.005;  // in kg

    void add_mesh(const std::string& mesh, const Vector4d& color)
    {
        scene_.add_mesh(full_name(mesh), x_, SCENE + mesh + ".msh", BODY::FIXED, color, MASS, 1, body_);
        scene_.set_collisions(full_name(mesh), false);
    }

    DQ_MujocoSceneBuilder& scene_;
    std::string body_;
    DQ x_;
};

struct Reindeer
{
    std::string name;
    double meters, left;  // where it starts, on the path: ahead of the sled, and at the left
    DQ_MujocoRobotDescription robot;
};

/// A quadruped with the body of a reindeer over its trunk
static void add_reindeer(DQ_MujocoSceneBuilder& scene, Reindeer& reindeer)
{
    const std::string prefix = reindeer.name + "_";
    reindeer.robot = scene.add_robot(GenericQuadrupedRobot::description(), prefix,
                                     on_the_path(reindeer.meters, reindeer.left, 0));
    const std::string trunk = reindeer.robot.floating_base;

    Decorator parts(scene, trunk);
    parts.add("reindeer_fur", FUR, 0, 0.85);
    scene.set_normal_map(parts.full_name("reindeer_fur"), SCENE + "fur_normal.png");
    parts.add("reindeer_ruff", CREAM, 0, 0.9);
    parts.add("reindeer_antlers", ANTLER, 0, 0.55);
    parts.add("reindeer_harness", RED, 0, 0.45);
    parts.add("reindeer_bells", GOLD, MATERIAL::GOLD);
    parts.add("reindeer_dark", BLACK, 0, 0.08);
    if (reindeer.name == "Rudolph")
        parts.add("rudolph_nose", {0.8, 0.004, 0.004, 1}, 0, 0.2);
    else
        parts.add("reindeer_nose", BLACK, 0, 0.3);

    for (const std::string leg : {"FL", "FR", "RL", "RR"})
    {
        Decorator thigh(scene, prefix + leg + "_thigh"), calf(scene, prefix + leg + "_calf");
        thigh.add("leg_thigh", FUR, 0, 0.85);
        calf.add("leg_calf", FUR, 0, 0.85);
        calf.add("leg_hoof", BLACK, 0, 0.35);
    }

    // Where the ropes are tied
    scene.add_site(prefix + "front", pose(DQ(1), 0.20*i_), 0.004, RED, trunk);
    scene.add_site(prefix + "back", pose(DQ(1), -0.20*i_), 0.004, RED, trunk);
}

/// A hat of cloth, from the point of view of the head
static void add_hat(DQ_MujocoSceneBuilder& scene, const std::string& body, const DQ& head)
{
    Decorator hat(scene, body, pose(DQ(1), head));
    hat.add("hat_cloth", RED, 0, 0.9);
    scene.set_normal_map(hat.full_name("hat_cloth"), SCENE + "cloth_normal.png");
    hat.add("hat_fluff", WHITE, 0, 0.95);
}

constexpr double DECK_HEIGHT = 0.22;     // of the sled, in meters
constexpr double RUNNER_RADIUS = 0.02;

static void add_sled(DQ_MujocoSceneBuilder& scene)
{
    scene.add_box("sled", on_the_path(0, 0, DECK_HEIGHT), {0.60, 0.27, 0.015}, BODY::FREE, {0.05, 0.03, 0.02, 1}, 6);
    scene.set_collisions("sled", false);
    for (const int side : {1, -1})
    {
        const std::string name = side > 0 ? "sled_left_" : "sled_right_";
        // The only part that touches the floor
        scene.add_capsule(name + "runner", pose(rotation(M_PI/2, j_), 0.24*side*j_ + (RUNNER_RADIUS - DECK_HEIGHT)*k_),
                          RUNNER_RADIUS, 0.66, BODY::FIXED, GOLD, 1.5, "sled");
        scene.set_material(name + "runner", MATERIAL::GOLD);
        scene.set_friction(name + "runner", 0.03);
        scene.add_site(name + "front", pose(DQ(1), 0.68*i_ + 0.15*side*j_), 0.005, RED, "sled");
    }

    Decorator parts(scene, "sled");
    parts.add("sled_paint", {0.42, 0.012, 0.018, 1}, 0.25, 0.16);  // lacquered
    parts.add("sled_back", {0.42, 0.012, 0.018, 1}, 0.25, 0.16);
    parts.add("sled_gold", GOLD, MATERIAL::GOLD);
    parts.add("sled_trim", GOLD, MATERIAL::GOLD);
    parts.add("sled_wood", WHITE, 0, 1);
    scene.set_texture(parts.full_name("sled_wood"), "laboratory_scene/oak_color.png");
    scene.set_normal_map(parts.full_name("sled_wood"), "laboratory_scene/oak_normal.png");
    scene.set_roughness_map(parts.full_name("sled_wood"), "laboratory_scene/oak_roughness.png");
    parts.add("sled_leather", {0.16, 0.035, 0.025, 1}, 0, 0.45);
    scene.set_normal_map(parts.full_name("sled_leather"), "laboratory_scene/leather_normal.png");
    parts.add("lantern_metal", {0.10, 0.08, 0.06, 1}, 1, 0.45);
    parts.add("lantern_flame", {1, 0.50, 0.14, 1}, 0, 1);

    // The presents
    parts.add("paper_green", {0.02, 0.19, 0.07, 1}, 0.2, 0.32);
    parts.add("paper_blue", {0.03, 0.08, 0.34, 1}, 0.2, 0.32);
    parts.add("paper_white", {0.80, 0.80, 0.84, 1}, 0, 0.4);
    parts.add("paper_red", {0.50, 0.02, 0.03, 1}, 0.2, 0.32);
    parts.add("ribbon_gold", GOLD, MATERIAL::GOLD);
    parts.add("ribbon_silver", {0.85, 0.87, 0.92, 1}, 1, 0.3);
    parts.add("ribbon_red", {0.60, 0.02, 0.03, 1}, 0, 0.3);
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

/// Gives a geometry a material that emits light, with the color that it has
static void set_shining(std::string& xml, const std::string& geometry, const std::string& emission)
{
    const std::size_t start = xml.find("<geom name=\"" + geometry + "\"");
    const std::size_t found = xml.find(" material=\"", start);
    if (start == std::string::npos || found == std::string::npos || found > xml.find('>', start))
        throw std::runtime_error("The scene does not have the material of " + geometry);
    const std::size_t text = found + 11;
    xml.replace(text, xml.find('"', text) - text, "shining_" + geometry);
    replace(xml, "</asset>", "<material name=\"shining_" + geometry + "\" emission=\"" + emission
                             + "\" metallic=\"0\" roughness=\"0.4\"/>\n</asset>");
}

/// The sky, whose images are in the folder christmas_scene, and are added to the files of the model
static std::string sky(DQ_MujocoModel& model)
{
    std::string xml = "<texture name=\"night_sky\" type=\"skybox\" colorspace=\"sRGB\"";
    for (const std::string side : {"right", "left", "up", "down", "front", "back"})
    {
        const std::string name = "sky_" + side + ".png";
        std::ifstream file(SCENE + name, std::ios::binary);
        if (!file)
            throw std::runtime_error("The file " + SCENE + name + " was not found.");
        model.assets[name] = std::vector<unsigned char>(std::istreambuf_iterator<char>(file), {});
        xml += " file" + side + "=\"" + name + "\"";
    }
    return xml + "/>\n";
}

/// Adds something to a body, at its start
static void add_to_body(std::string& xml, const std::string& body, const std::string& text)
{
    const std::size_t start = xml.find("<body name=\"" + body + "\"");
    if (start == std::string::npos)
        throw std::runtime_error("The scene does not have the body " + body);
    xml.insert(xml.find('>', start) + 1, text);
}

/// What the camera does with the light, with Filament
constexpr const char* CAMERA = R"(<custom>
    <text name="filament.ao.type" data="ground_truth"/>
    <text name="filament.ao.quality" data="high"/>
    <numeric name="filament.ao.radius" data="0.25"/>
    <numeric name="filament.bloom.enabled" data="1"/>
    <numeric name="filament.bloom.strength" data="0.12"/>
    <text name="filament.bloom.quality" data="high"/>
    <numeric name="filament.cg.exposure" data="0.45"/>
</custom>
)";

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
            scene.add_sphere(name(n), pose(DQ(1), -1*k_), 0.006, BODY::KINEMATIC, WHITE);
            scene.set_material(name(n), 0, 1);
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
        mi_.set_camera_view({c(0)*i_ + c(1)*j_ + 0.95*k_, 5.5, angle + 180 + 30 + 25*std::sin(0.25*t), -8});
        view_ = mi_.get_camera_view();
        shown_ = true;
    }

private:
    DQ_MujocoInterface& mi_;
    DQ_MujocoInterface::CameraView view_;
    bool following_ = true, shown_ = false;
};


int main(int argc, char** argv)
{
    std::signal(SIGINT, sig_int_handler);
    const bool classic = argc > 1 && std::string(argv[1]) == "classic";
    if (argc > 1 && !classic)
    {
        std::cerr << "Usage: ./christmas [classic]" << std::endl;
        return 1;
    }
    try
    {
        //----------------------------------------------------------------------------------------
        // The scene
        //----------------------------------------------------------------------------------------
        DQ_MujocoSceneBuilder scene("christmas");
        scene.add_floor("floor");  // flat: the sled and the reindeer touch it, just under the snow
        scene.set_texture("floor", "");
        scene.set_color("floor", {0.86, 0.89, 0.95, 1});
        scene.set_material("floor", 0, 0.62);
        scene.add_model_from_file(SCENE + "forest.xml", "forest_");  // with the Christmas tree, the moon and the other lights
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
        std::string ropes = "<tendon>\n";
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
        replace(model.xml, "</mujoco>", ropes + "</tendon>\n" + CAMERA + "</mujoco>");

        // What shines: the nose of Rudolph and the flames of the lanterns. Each one also has a light
        set_shining(model.xml, "Rudolph_trunk_rudolph_nose", "0.12");
        set_shining(model.xml, "sled_lantern_flame", "0.4");
        // The snowflakes, a little, so that they are not dark over the snow
        replace(model.xml, "<material name=\" metallic=0 roughness=1\"", "<material name=\" metallic=0 roughness=1\" emission=\"0.04\"");
        add_to_body(model.xml, "Rudolph_trunk", "<light name=\"nose\" type=\"point\" pos=\"0.60 0 0.06\" diffuse=\"1 0.04 0.02\" "
                                                "intensity=\"5000\" range=\"4\" castshadow=\"false\"/>\n");
        for (const std::string y : {"0.36", "-0.36"})
            add_to_body(model.xml, "sled", "<light type=\"point\" pos=\"0.60 " + y + " 0.45\" diffuse=\"1 0.60 0.25\" "
                                           "intensity=\"4000\" range=\"5\" castshadow=\"false\"/>\n");
        // The sky, instead of that of the builder
        const std::size_t builder_sky = model.xml.find("<texture type=\"skybox\"");
        if (builder_sky == std::string::npos)
            throw std::runtime_error("The scene does not have a sky.");
        model.xml.erase(builder_sky, model.xml.find("/>", builder_sky) + 2 - builder_sky);
        replace(model.xml, "<asset>", "<asset>\n" + sky(model));
        // The size of what is around the sled, and not of all the hills: the shadows of MuJoCo's renderer are finer
        replace(model.xml, "<asset>", "<statistic extent=\"7\" center=\"0 0 1\"/>\n<asset>");
        replace(model.xml, "<visual>", "<visual>\n<quality shadowsize=\"8192\"/>");
        // Without Filament there is no light from the sky: only that of the headlight
        replace(model.xml, "ambient=\"0.3 0.3 0.3\" diffuse=\"0.6 0.6 0.6\"", "ambient=\"0.25 0.27 0.35\" diffuse=\"0.25 0.25 0.25\"");
        // The colors of the reindeer
        for (const Reindeer& r : reindeer)
        {
            set_fur(model.xml, r.name + "_trunk", "0.19 0.088 0.040 1");
            set_fur(model.xml, r.name + "_link", "0.19 0.088 0.040 1");
            set_fur(model.xml, r.name + "_joint", "0.13 0.06 0.028 1");
        }

        DQ_MujocoInterface mi(DQ_MujocoInterface::DISPLAY::WINDOW, "", 1600, 960);
        mi.load_model(model);
        mi.set_site_frame_view(false);
        for (const PANEL panel : {PANEL::SCENE, PANEL::PROPERTIES, PANEL::JOINTS, PANEL::SENSORS, PANEL::VISUALIZATION,
                                  PANEL::PROFILER, PANEL::PLOTS, PANEL::MESSAGES})
            mi.set_panel_visible(panel, false);
        if (!classic && DQ_MujocoInterface::is_renderer_available(DQ_MujocoInterface::RENDERER::FILAMENT))
        {
            mi.set_view_mode(DQ_MujocoInterface::VIEW_MODE::REALISTIC);
            mi.set_image_renderer(DQ_MujocoInterface::RENDERER::FILAMENT);
        }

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
        auto update = [&](const double& t) {
            const DQ sled = mi.get_base_pose("sled");
            for (Trot& trot : trots)
                trot.update(t, sled);
            rider.update(t);
            const DQ center = 0.5*(sled.translation() + mi.get_base_pose("Rudolph_trunk").translation());
            snow.update(t, center);
            cameraman.update(t, center);
        };
        start();
        update(0);  // the first commands, before the start: the first image can take a while (Filament)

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
            update(t);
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
