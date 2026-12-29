/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

/**
Tennis racket example: the Dzhanibekov effect, also called tennis racket theorem or intermediate axis theorem.

Three equal rackets float without gravity, and nothing touches them. Each one starts turning about a different axis of inertia, always
the vertical one, and the stick with a ball shows that axis:

- the long axis, with the smallest moment of inertia: it keeps turning in the same way
- the axis across the head, with the intermediate one: it turns over again and again, with no force or torque
- the axis perpendicular to the head, with the largest one: it keeps turning in the same way

It looks as if it broke the laws of mechanics, but it is what they say: the equations of Euler for a rigid body, I*w' = (I*w) x w.
A rotation about the intermediate axis is unstable, so the smallest deviation from it (here, 0.2 degrees) grows until the racket turns
over. The angular momentum does not change: it is the racket that turns around it. The program measures the time between two turns, and
compares it with the exact solution of those equations. Cappy, the capybara of the GUI, tells what happens, dressed as Newton.

The integrator matters here: RK4, with set_integrator(). The other ones are better for robots with contacts, but the angular momentum of a body that turns
freely slowly changes with them (17% in one minute, in a similar case).
*/

#include "mujoco_stage/Simulator.h"
#include <marinholab/sas/core/sas_clock.hpp>
#include <atomic>
#include <cmath>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

using DQ_robotics::DQ;
using DQ_robotics::i_;
using DQ_robotics::j_;
using DQ_robotics::k_;
using DQ_robotics::E_;
using Eigen::Vector3d;
using Eigen::VectorXd;
using marinholab::sas::core::Clock;
using mujoco_stage::Model;
using mujoco_stage::SceneBuilder;
using mujoco_stage::Simulator;
using RF = Simulator::REFERENCE_FRAME;

/*********************************************
 * SIGNAL HANDLER
 * *******************************************/

static std::atomic_bool kill_this_process(false);

static void sig_int_handler(int)
{
    kill_this_process = true;
}

/*********************************************
 * THE RACKETS
 * *******************************************/

// About the center of mass of a typical racket, in kg*m^2: x along it, y across the head, and z perpendicular to the head
const Vector3d INERTIA(0.0014, 0.0155, 0.0169);
constexpr double MASS = 0.3;                     // kg
constexpr double SPEED = 2*M_PI;                 // rad/s: a turn per second
constexpr double DEVIATION = 0.2*M_PI/180;       // of the angular velocity from the axis, at the start
constexpr double TIMESTEP = 0.002;               // s

struct Racket
{
    std::string name;
    Vector3d axis;  // about which it turns, in its frame
    DQ p;           // where it is
    DQ r;           // turns that axis to the vertical
};

static const std::vector<Racket> RACKETS = {
    {"smallest", {1, 0, 0}, -0.85*i_, std::cos(M_PI/4) - std::sin(M_PI/4)*j_},
    {"intermediate", {0, 1, 0}, DQ(0), std::cos(M_PI/4) + std::sin(M_PI/4)*i_},
    {"largest", {0, 0, 1}, 0.85*i_, DQ(1)},
};

static std::string numbers(const VectorXd& v)
{
    std::ostringstream text;
    text << std::setprecision(17) << v.transpose();
    return text.str();
}

/// The MJCF of a racket. Its shapes are only what is seen: its mass and its inertia are given
static std::string body(const Racket& racket)
{
    std::ostringstream xml;
    auto capsule = [&](const Vector3d& from, const Vector3d& to, const double& radius, const std::string& color) {
        xml << "<geom type=\"capsule\" fromto=\"" << numbers(from) << " " << numbers(to) << "\" size=\"" << radius
            << "\" contype=\"0\" conaffinity=\"0\" material=\"" << color << "\"/>\n";
    };
    xml << "<body name=\"" << racket.name << "\" pos=\"" << numbers(racket.p.vec3()) << "\" quat=\"" << numbers(racket.r.vec4())
        << "\">\n<freejoint/>\n<inertial pos=\"0 0 0\" mass=\"" << MASS << "\" diaginertia=\"" << numbers(INERTIA) << "\"/>\n";

    // The head: an ellipse, with a color at each side, and its strings
    const double x = 0.18, a = 0.165, b = 0.125;
    auto head = [&](const double& angle) { return Vector3d(x + a*std::cos(angle), b*std::sin(angle), 0); };
    const int sides = 40;
    for (int k = 0; k < sides; k++)
        capsule(head(2*M_PI*k/sides), head(2*M_PI*(k + 1)/sides), 0.009, k < sides/2 ? "orange" : "blue");
    for (int k = -6; k <= 6; k++)
    {
        const double u = k/7.0, half = std::sqrt(1 - u*u);
        capsule({x - a*half, b*u, 0}, {x + a*half, b*u, 0}, 0.0012, "strings");
        capsule({x + a*u, -b*half, 0}, {x + a*u, b*half, 0}, 0.0012, "strings");
    }
    // The throat and the handle
    capsule(head(2.55), {-0.09, 0.008, 0}, 0.008, "orange");
    capsule(head(-2.55), {-0.09, -0.008, 0}, 0.008, "blue");
    capsule({-0.10, 0, 0}, {-0.32, 0, 0}, 0.016, "grip");

    // The axis about which it turns at the start
    const Vector3d tip = (racket.axis(0) > 0 ? 0.46 : 0.24)*racket.axis;
    capsule(Vector3d::Zero(), tip, 0.004, "axis");
    xml << "<geom type=\"sphere\" pos=\"" << numbers(tip) << "\" size=\"0.02\" contype=\"0\" conaffinity=\"0\" material=\"axis\"/>\n"
        << "</body>\n";
    return xml.str();
}

static Model build_scene()
{
    std::ostringstream xml;
    xml << "<mujoco model=\"tennis_racket\">\n<compiler angle=\"radian\"/>\n"
        << "<option timestep=\"" << TIMESTEP << "\" gravity=\"0 0 0\"/>\n" << R"(
        <visual>
          <global offwidth="1920" offheight="1080"/>
          <headlight ambient="0.35 0.35 0.35" diffuse="0.4 0.4 0.4" specular="0.1 0.1 0.1"/>
        </visual>
        <asset>
          <texture type="skybox" builtin="gradient" rgb1="0.10 0.13 0.20" rgb2="0.02 0.02 0.04" width="256" height="1536"/>
          <material name="orange" rgba="0.95 0.35 0.05 1" metallic="0" roughness="0.35"/>
          <material name="blue" rgba="0.05 0.25 0.85 1" metallic="0" roughness="0.35"/>
          <material name="strings" rgba="0.85 0.85 0.75 1" metallic="0" roughness="0.6"/>
          <material name="grip" rgba="0.12 0.12 0.13 1" metallic="0" roughness="0.9"/>
          <material name="axis" rgba="0.95 0.80 0.15 1" metallic="0" roughness="0.4"/>
        </asset>
        <worldbody>
          <light pos="-1 -2 3" dir="0.3 0.6 -1" type="directional" diffuse="0.6 0.6 0.6"/>
        )";
    for (const Racket& racket : RACKETS)
        xml << body(racket);
    xml << "</worldbody>\n</mujoco>\n";
    Model model;
    model.name = "tennis_racket.xml";
    model.xml = xml.str();
    return model;
}

/*********************************************
 * THE THEORY
 * *******************************************/

/// The angular velocity at the start, in the frame of the racket: nearly about its axis
static Vector3d initial_velocity(const Racket& racket)
{
    const Vector3d deviation = (Vector3d::Ones() - racket.axis).normalized();
    return SPEED*(std::cos(DEVIATION)*racket.axis + std::sin(DEVIATION)*deviation);
}

/// The time between two turns over of a body that starts with that angular velocity: half of the period of the solution of the
/// equations of Euler, with the elliptic functions of Jacobi
static double time_between_flips(const Vector3d& w)
{
    double smallest = INERTIA(0), largest = INERTIA(2);
    const double middle = INERTIA(1);
    const double energy = w.dot(INERTIA.cwiseProduct(w));  // twice
    const double momentum = INERTIA.cwiseProduct(w).squaredNorm();
    if (momentum < energy*middle)
        std::swap(smallest, largest);
    const double rate = std::sqrt((largest - middle)*(momentum - energy*smallest)/(smallest*middle*largest));
    const double modulus = (middle - smallest)*(energy*largest - momentum)/((largest - middle)*(momentum - energy*smallest));

    // The complete elliptic integral of the first kind, with the arithmetic-geometric mean
    double a = 1, b = std::sqrt(1 - modulus);
    for (int k = 0; k < 20; k++)
    {
        const double mean = (a + b)/2;
        b = std::sqrt(a*b);
        a = mean;
    }
    return 2*(M_PI/2/a)/rate;
}

int main()
{
    std::signal(SIGINT, sig_int_handler);
    try
    {
        Simulator sim(Simulator::DISPLAY::WINDOW, "", 1600, 960);
        sim.load_model(build_scene());
        sim.set_integrator(SceneBuilder::INTEGRATOR::RK4);
        using PANEL = Simulator::PANEL;
        for (const PANEL panel : {PANEL::SCENE, PANEL::PROPERTIES, PANEL::JOINTS, PANEL::SENSORS, PANEL::VISUALIZATION, PANEL::PROFILER,
                                  PANEL::MESSAGES})
            sim.set_panel_visible(panel, false);
        sim.set_panel_visible(PANEL::ASSISTANT, true);
        if (Simulator::is_renderer_available(Simulator::RENDERER::FILAMENT))
        {
            sim.set_view_mode(Simulator::VIEW_MODE::REALISTIC);
            sim.set_image_renderer(Simulator::RENDERER::FILAMENT);
        }
        Simulator::CameraView view;
        view.target = -0.30*i_ + 0.10*k_;  // the rackets are a bit to the right: Cappy is at the left
        view.distance = 1.55;
        view.azimuth = 90;
        view.elevation = -12;
        sim.set_camera_view(view);

        // The names, over the rackets
        for (const Racket& racket : RACKETS)
        {
            const std::string name = racket.name + " inertia";
            sim.add_reference_frame(name, 0.001, 0.001);  // too small to be seen
            sim.set_reference_frame_pose(name, 1 + 0.5*E_*(racket.p + 0.52*k_));
        }

        auto start = [&]() {
            for (const Racket& racket : RACKETS)
            {
                const Vector3d w = initial_velocity(racket);
                sim.set_base_twist(racket.name, w(0)*i_ + w(1)*j_ + w(2)*k_, RF::BODY_FRAME);
            }
        };
        auto log = [&](const std::string& text) {
            std::cout << text << std::endl;
            sim.log_message(text);
        };
        auto say = [&](const std::string& text) {  // Cappy, the capybara of the GUI
            sim.show_assistant_message(text, Simulator::MESSAGE::INFO, Simulator::CAPPY::NEWTON);
        };
        auto seconds = [](const double& t) {
            std::ostringstream text;
            text << std::fixed << std::setprecision(3) << t << " s";
            return text.str();
        };
        start();
        log("There is no gravity, and nothing touches the rackets. They only differ in the axis about which they started to turn");
        say("Watch the racket in the middle!");
        const double theory = time_between_flips(initial_velocity(RACKETS.at(1)));

        // The speed about the axis of each racket changes its sign when the racket turns over
        std::vector<int> flips(RACKETS.size(), 0);
        std::vector<double> first(RACKETS.size(), 0);
        VectorXd previous = VectorXd::Constant(static_cast<int>(RACKETS.size()), SPEED);
        double previous_time = 0;
        Clock clock(TIMESTEP);
        clock.init();
        while (!sim.should_close_window() && !kill_this_process)
        {
            if (sim.get_simulation_time() < previous_time)  // it was reset in the GUI
            {
                start();
                flips.assign(RACKETS.size(), 0);
                previous.setConstant(SPEED);
            }
            sim.trigger_next_simulation_step();
            const double t = previous_time = sim.get_simulation_time();

            VectorXd speeds(static_cast<int>(RACKETS.size()));
            for (std::size_t k = 0; k < RACKETS.size(); k++)
            {
                const int n = static_cast<int>(k);
                speeds(n) = sim.get_base_twist(RACKETS[k].name, RF::BODY_FRAME).P().vec3().dot(RACKETS[k].axis);
                if (speeds(n)*previous(n) >= 0)
                    continue;
                const double when = t - TIMESTEP*speeds(n)/(speeds(n) - previous(n));  // between the last two steps
                if (flips[k]++ == 0)
                {
                    first[k] = when;
                    log("The racket that turns about the axis with the " + RACKETS[k].name
                        + " inertia turned over! It is the Dzhanibekov effect, or tennis racket theorem");
                    say("It turned over! Nothing touched it");
                }
                else
                {
                    const std::string average = seconds((when - first[k])/(flips[k] - 1));
                    log("It turned over " + std::to_string(flips[k]) + " times, once every " + average + " (the equations of Euler: "
                        + seconds(theory) + ")");
                    if (flips[k] == 3)
                        say("Once every " + average + ". Euler says " + seconds(theory));
                }
            }
            previous = speeds;
            sim.plot("speed about the axis (rad/s). Inertia: 0 smallest, 1 intermediate, 2 largest", speeds);
            clock.update_and_sleep();
        }
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << std::endl;
        return 1;
    }
    return 0;
}
