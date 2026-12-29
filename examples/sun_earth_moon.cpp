/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

/**
Sun, Earth and Moon example: is Newton's law of universal gravitation right?

The Sun, the Earth and the Moon are free bodies in a scene without gravity. Each one starts with the twist that it has at one
instant, and from then on, only a wrench acts on it: the attraction of the other two,

    F = G*m1*m2/d^2

with the real G, masses, distances and speeds. Nothing in this program says how long a year or a month are: they are measured in the
simulation, and written in the Messages panel next to the real ones. Cappy, the capybara of the GUI, tells some of them, dressed as
Newton. The month is not exact because the Sun deforms the orbit of the Moon all the time: with these average values for its start, it
is from 27.0 to 27.9 days, depending on where the Moon starts.

- set_base_twist() sets the initial velocities, and makes the Earth turn once per day about its tilted axis.
- set_external_wrench() applies the forces before each step. The wrenches are expressed in the body frame, and the Earth turns, so
  the forces are expressed in the frame of each body first.
- The torque of the wrench of the Moon keeps the same side of it looking at the Earth. The Moon is not a perfect sphere: its moments of
  inertia are a bit different, and the attraction of the Earth turns its longest axis towards the Earth. Without this torque, the Moon
  would show all its sides, unless it turned exactly once per month.

What is NOT real is how it is drawn, since otherwise nothing would be seen: the Earth would be smaller than a pixel, and the Moon
less than 2 pixels away from it.

- The Sun, the Earth and the Moon are drawn larger (SUN_RADIUS, EARTH_RADIUS and MOON_RADIUS). Their masses are the real ones, and
  the attraction only depends on them and on the distances.
- The Moon that is seen is another body, a KINEMATIC one, in the direction of the real one but MOON_DISTANCE_SCALE times farther from
  the Earth. The real one is inside the drawing of the Earth.

Its time is faster too: DAYS_PER_SECOND.

    ./sun_earth_moon           with the realistic images (Filament), if they are available
    ./sun_earth_moon classic   with the renderer of MuJoCo

Run it from the directory that contains the folder solar_system_scene (the build copies it next to the executable).
*/

#include "mujoco_stage/Simulator.h"
#include "mujoco_stage/SceneBuilder.h"
#include <marinholab/sas/core/sas_clock.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using DQ_robotics::DQ;
using DQ_robotics::i_;
using DQ_robotics::j_;
using DQ_robotics::k_;
using DQ_robotics::E_;
using Eigen::Vector3d;
using Eigen::Vector4d;
using marinholab::sas::core::Clock;
using mujoco_stage::Model;
using mujoco_stage::SceneBuilder;
using mujoco_stage::Simulator;
using BODY = SceneBuilder::BODY;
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
 * UNITS
 * *******************************************/

// The numbers of the solar system are too large for a simulator in meters, kilograms and seconds. These are the values, in SI units,
// of the units of the scene
constexpr double DAYS_PER_SECOND = 3;  // of the simulation: a year lasts two minutes
constexpr double LENGTH = 1e10;        // 10 million km
constexpr double MASS = 1e24;
constexpr double DAY = 86400;
constexpr double TIME = DAYS_PER_SECOND*DAY;

constexpr double METERS = 1/LENGTH, KG = 1/MASS, METERS_PER_SECOND = TIME/LENGTH;

/*********************************************
 * THE REAL VALUES
 * *******************************************/

constexpr double G = 6.6743e-11*(MASS*TIME*TIME)/(LENGTH*LENGTH*LENGTH);

constexpr double SUN_MASS = 1.98841e30*KG;
constexpr double EARTH_MASS = 5.9722e24*KG;
constexpr double MOON_MASS = 7.346e22*KG;

// Where they are closest to each other, and their speeds there, which are the highest ones
constexpr double EARTH_PERIHELION = 1.47098e11*METERS, EARTH_SPEED = 30290*METERS_PER_SECOND;
constexpr double MOON_PERIGEE = 3.633e8*METERS, MOON_SPEED = 1082*METERS_PER_SECOND;
constexpr double MOON_SIZE = 1.7374e6*METERS;        // its radius
constexpr double MOON_INCLINATION = 5.145*M_PI/180;  // of its orbit
constexpr double EARTH_TILT = 23.44*M_PI/180;        // of its axis
constexpr double EARTH_TURN = 0.99727, SUN_TURN = 25.4;  // about their axes, in days
// That of the Moon, at the start: the month of this simulation. In the real one, the tides made them equal long ago. With another one,
// it oscillates more: up to 27 degrees with 27.32 days, instead of 6
constexpr double MOON_TURN = 27.05;

// Only to compare them with the results
constexpr double REAL_YEAR = 365.256, REAL_MONTH = 27.322;  // in days, with respect to the stars

/*********************************************
 * HOW IT IS DRAWN
 * *******************************************/

constexpr double SUN_RADIUS = 2.3;      // the real one: 0.07
constexpr double EARTH_RADIUS = 1.0;    // the real one: 0.0006
constexpr double MOON_RADIUS = 0.2727;  // with the real size, compared with the Earth
constexpr double MOON_DISTANCE_SCALE = 60;

const std::string IMAGES = "solar_system_scene/";  // next to the executable

/*********************************************
 * THE SCENE
 * *******************************************/

static void replace(std::string& xml, const std::string& text, const std::string& new_text)
{
    const std::size_t position = xml.find(text);
    if (position == std::string::npos)
        throw std::runtime_error("The XML of the scene does not have: " + text);
    xml.replace(position, text.size(), new_text);
}

/// The value of an attribute of the first element with that text
static std::string attribute(const std::string& xml, const std::string& element, const std::string& name)
{
    const std::size_t start = xml.find(element);
    const std::size_t found = xml.find(" " + name + "=\"", start);
    if (start == std::string::npos || found == std::string::npos || found > xml.find('>', start))
        throw std::runtime_error("The XML of the scene does not have the " + name + " of: " + element);
    const std::size_t value = found + name.size() + 3;
    return xml.substr(value, xml.find('"', value) - value);
}

/// What the scene builder does not have. The Sun shines: its surface, and a light in its center, which lights the sides of the Earth
/// and the Moon that look at it. There is nearly no other light
static void light_the_scene(std::string& xml)
{
    const std::string material = "<material name=\"" + attribute(xml, "<geom name=\"sun\"", "material") + "\"";
    const std::string texture = attribute(xml, material, "texture");
    const std::size_t start = xml.find(material);
    xml.replace(start, xml.find("/>", start) + 2 - start,
                material + " emission=\"1\" metallic=\"0\" roughness=\"1\"><layer role=\"rgb\" texture=\"" + texture + "\"/>"
                "<layer role=\"emissive\" texture=\"" + texture + "\"/></material>");

    // The first light is for Filament, and the second one is for the renderer of MuJoCo, which has no point lights
    replace(xml, "<body name=\"sun\">", R"(<light name="sky" type="image" intensity="30000"/>
    <body name="sun">
      <light name="sunlight" type="point" diffuse="1 0.97 0.92" intensity="2.5e7" range="100" castshadow="false"/>
      <light name="sunlight_classic" type="spot" cutoff="180" exponent="0" diffuse="1 0.97 0.92" castshadow="false"/>)");
    // The light "sky" has no image, so it lights nothing, but its intensity is that of the stars with Filament
    replace(xml, "ambient=\"0.3 0.3 0.3\" diffuse=\"0.6 0.6 0.6\"", "ambient=\"0.05 0.05 0.06\" diffuse=\"0.02 0.02 0.02\"");

    // The glow of the Sun with Filament
    replace(xml, "</mujoco>", R"(<custom>
    <numeric name="filament.phong.emissive_multiplier" data="3.5"/>
    <numeric name="filament.bloom.enabled" data="1"/>
    <numeric name="filament.bloom.strength" data="0.25"/>
    <text name="filament.bloom.quality" data="high"/>
  </custom>
</mujoco>)");
}

/// The moments of inertia of the Moon, about its axes: x, which looks at the Earth, y, and z, about which it turns. They are nearly
/// those of a sphere, but the small differences are what keeps the same side towards the Earth
static Vector3d moon_inertia()
{
    const double z = 0.3930*MOON_MASS*MOON_SIZE*MOON_SIZE;
    const double x = z*(1 - 6.31e-4);
    return {x, x + 2.28e-4*z, z};
}

static void set_moon_inertia(std::string& xml)
{
    const std::size_t start = xml.find("diaginertia=\"", xml.find("<body name=\"moon\">"));
    if (start == std::string::npos)
        throw std::runtime_error("The XML of the scene does not have the inertia of the Moon");
    const std::size_t value = start + 13;
    std::ostringstream text;
    text << std::setprecision(17) << moon_inertia().transpose();
    xml.replace(value, xml.find('"', value) - value, text.str());
}

static Model build_scene()
{
    SceneBuilder scene("sun_earth_moon");
    scene.set_gravity(DQ(0));  // that of the surface of the Earth: here, the attraction is computed

    SceneBuilder::SkyImages sky;
    sky.right = IMAGES + "sky_right.png";
    sky.left = IMAGES + "sky_left.png";
    sky.up = IMAGES + "sky_up.png";
    sky.down = IMAGES + "sky_down.png";
    sky.front = IMAGES + "sky_front.png";
    sky.back = IMAGES + "sky_back.png";
    scene.set_sky(sky);

    // Where they start is set in start()
    const Vector4d white(1, 1, 1, 1);
    scene.add_sphere("sun", DQ(1), SUN_RADIUS, BODY::FREE, white, SUN_MASS);
    scene.add_sphere("earth", DQ(1), EARTH_RADIUS, BODY::FREE, white, EARTH_MASS);
    scene.add_sphere("moon", DQ(1), MOON_SIZE, BODY::FREE, white, MOON_MASS);
    scene.add_sphere("moon_drawn", DQ(1), MOON_RADIUS, BODY::KINEMATIC, white);
    for (const std::string body : {"sun", "earth", "moon", "moon_drawn"})
        scene.set_collisions(body, false);
    scene.set_texture("sun", IMAGES + "sun.png");
    scene.set_texture("earth", IMAGES + "earth.png");
    scene.set_texture("moon_drawn", IMAGES + "moon.png");
    scene.set_material("sun", 0, 1);
    scene.set_material("earth", 0, 0.55);
    scene.set_material("moon_drawn", 0, 0.95);
    return scene.build();
}

/*********************************************
 * THE PHYSICS
 * *******************************************/

class Gravitation
{
public:
    explicit Gravitation(Simulator& sim): sim_(sim) {}

    /// Puts the bodies in their places, with their velocities
    void start()
    {
        // From the Sun to the center of mass of the Earth and the Moon, and from the Earth to the Moon
        const DQ p = EARTH_PERIHELION*i_, v = EARTH_SPEED*j_;
        const DQ p_moon = MOON_PERIGEE*i_, v_moon = MOON_SPEED*(std::cos(MOON_INCLINATION)*j_ + std::sin(MOON_INCLINATION)*k_);
        const double moon = MOON_MASS/(EARTH_MASS + MOON_MASS), planets = (EARTH_MASS + MOON_MASS)/(SUN_MASS + EARTH_MASS + MOON_MASS);

        // About the center of mass of the three, which does not move. In January, the north pole looks away from the Sun
        const DQ r_earth = std::cos(EARTH_TILT/2) + std::sin(EARTH_TILT/2)*j_;
        set_state("sun", DQ(1), -planets*p, -planets*v, 2*M_PI*DAYS_PER_SECOND/SUN_TURN);
        set_state("earth", r_earth, (1 - planets)*p - moon*p_moon, (1 - planets)*v - moon*v_moon, 2*M_PI*DAYS_PER_SECOND/EARTH_TURN);
        set_state("moon", DQ(1), (1 - planets)*p + (1 - moon)*p_moon, (1 - planets)*v + (1 - moon)*v_moon, 2*M_PI*DAYS_PER_SECOND/MOON_TURN);
        draw_moon();
    }

    /// The attraction between each pair of bodies, and what it does to the rotation of the Moon, for the next step
    void apply()
    {
        std::array<DQ, 3> x, forces = {DQ(0), DQ(0), DQ(0)};
        for (std::size_t a = 0; a < x.size(); a++)
            x[a] = sim_.get_base_pose(NAMES[a]);
        for (std::size_t a = 0; a < x.size(); a++)
            for (std::size_t b = 0; b < a; b++)
            {
                const DQ from_a_to_b = x[b].translation() - x[a].translation();
                const double d = from_a_to_b.vec3().norm();
                const DQ force = (G*MASSES[a]*MASSES[b]/(d*d))*(from_a_to_b*(1/d));
                forces[a] = forces[a] + force;  // action and reaction
                forces[b] = forces[b] - force;
            }
        for (std::size_t a = 0; a < x.size(); a++)
        {
            const DQ r = x[a].P();
            const DQ torque = NAMES[a] == "moon" ? torque_of_the_moon() : DQ(0);
            sim_.set_external_wrench(NAMES[a], conj(r)*forces[a]*r + E_*torque);
        }
    }

    /// The Moon that is seen, turned as the real one
    void draw_moon()
    {
        const DQ p_earth = position("earth"), p = position("moon") - p_earth, r = sim_.get_base_pose("moon").P();
        sim_.set_body_pose("moon_drawn", r + 0.5*E_*(p_earth + MOON_DISTANCE_SCALE*p)*r);
    }

    /// How far the Moon is from looking exactly at the Earth, in degrees, about its axis. The side that looks at it is -x, where
    /// MuJoCo puts the center of the image of a sphere: that of the dark seas
    double libration() const
    {
        const Vector3d p = earth_from_moon();
        return std::atan2(-p(1), -p(0))*180/M_PI;
    }

    /// The position of the center of mass of the Earth and the Moon, from the Sun
    DQ earth_and_moon() const
    {
        return (EARTH_MASS*position("earth") + MOON_MASS*position("moon"))*(1/(EARTH_MASS + MOON_MASS)) - position("sun");
    }

    DQ moon_from_earth() const { return position("moon") - position("earth"); }

private:
    inline static const std::array<std::string, 3> NAMES = {"sun", "earth", "moon"};
    static constexpr std::array<double, 3> MASSES = {SUN_MASS, EARTH_MASS, MOON_MASS};

    /// The position of the Earth, in the frame of the Moon
    Vector3d earth_from_moon() const
    {
        const DQ r = sim_.get_base_pose("moon").P();
        return (conj(r)*(position("earth") - position("moon"))*r).vec3();
    }

    /// What the attraction of the Earth does to a body that is not a perfect sphere, in its frame: 3*G*M/d^3 * u x (I*u)
    DQ torque_of_the_moon() const
    {
        const Vector3d p = earth_from_moon(), u = p.normalized();
        const Vector3d torque = 3*G*EARTH_MASS/std::pow(p.norm(), 3)*u.cross(moon_inertia().cwiseProduct(u));
        return torque(0)*i_ + torque(1)*j_ + torque(2)*k_;
    }

    DQ position(const std::string& body) const { return sim_.get_base_pose(body).translation(); }

    /// The velocity v is given in the world. The body turns about its z axis
    void set_state(const std::string& body, const DQ& r, const DQ& p, const DQ& v, const double& angular_speed)
    {
        sim_.set_base_pose(body, r + 0.5*E_*p*r);
        sim_.set_base_twist(body, angular_speed*k_ + E_*(conj(r)*v*r), RF::BODY_FRAME);
    }

    Simulator& sim_;
};

/// Measures how long a body takes to go around another one, with respect to the stars
class Period
{
public:
    /// p is the position from the other body. Returns true if a turn was completed now
    bool update(const double& days, const DQ& p)
    {
        const double angle = std::atan2(p.q(2), p.q(1));
        if (!started_)
        {
            started_ = true;
            start_ = days;
            previous_ = angle;
            return false;
        }
        const double turned = turned_ + std::remainder(angle - previous_, 2*M_PI);
        const bool completed = turned >= 2*M_PI*(turns_ + 1);
        if (completed)
        {
            // Between the last two steps
            const double part = (2*M_PI*(turns_ + 1) - turned_)/(turned - turned_);
            turns_++;
            average_ = (previous_days_ + part*(days - previous_days_) - start_)/turns_;
        }
        turned_ = turned;
        previous_ = angle;
        previous_days_ = days;
        return completed;
    }

    int turns() const { return turns_; }
    double average() const { return average_; }  // in days

private:
    bool started_ = false;
    double start_ = 0, previous_ = 0, previous_days_ = 0, turned_ = 0, average_ = 0;
    int turns_ = 0;
};

int main(int argc, char** argv)
{
    std::signal(SIGINT, sig_int_handler);
    const bool classic = argc > 1 && std::string(argv[1]) == "classic";
    if (argc > 1 && !classic)
    {
        std::cerr << "Usage: ./sun_earth_moon [classic]" << std::endl;
        return 1;
    }
    try
    {
        Model model = build_scene();
        light_the_scene(model.xml);
        set_moon_inertia(model.xml);

        Simulator sim(Simulator::DISPLAY::WINDOW, "", 1600, 960);
        sim.load_model(model);
        using PANEL = Simulator::PANEL;
        for (const PANEL panel : {PANEL::SCENE, PANEL::PROPERTIES, PANEL::JOINTS, PANEL::SENSORS, PANEL::VISUALIZATION,
                                  PANEL::PROFILER, PANEL::PLOTS})
            sim.set_panel_visible(panel, false);
        sim.set_panel_visible(PANEL::ASSISTANT, true);
        if (!classic && Simulator::is_renderer_available(Simulator::RENDERER::FILAMENT))
        {
            sim.set_view_mode(Simulator::VIEW_MODE::REALISTIC);
            sim.set_image_renderer(Simulator::RENDERER::FILAMENT);
        }
        sim.set_view_option(Simulator::VIEW_OPTION::HAZE, false);
        Simulator::CameraView view;
        view.target = -5*j_;  // the near side of the orbit looks larger
        view.distance = 29;
        view.azimuth = 90;
        view.elevation = -32;
        sim.set_camera_view(view);

        Gravitation gravitation(sim);
        gravitation.start();

        // A bit less than a turn of the Earth, and some turns of the Moon
        sim.add_trail_trajectory("orbit_of_the_earth", "earth", Simulator::TRAIL_SOURCE::BODY, 900);
        sim.set_trajectory_style("orbit_of_the_earth", {0.25, 0.55, 1.0, 1}, 2);
        sim.set_trail_length("orbit_of_the_earth", 900, 0.1);
        sim.add_trail_trajectory("orbit_of_the_moon", "moon_drawn", Simulator::TRAIL_SOURCE::BODY, 700);
        sim.set_trajectory_style("orbit_of_the_moon", {0.75, 0.75, 0.70, 1}, 1);
        sim.set_trail_length("orbit_of_the_moon", 700, 0.05);

        auto log = [&](const std::string& text) {
            std::cout << text << std::endl;
            sim.log_message(text);
        };
        auto say = [&](const std::string& text) {  // Cappy, the capybara of the GUI, says it too
            std::cout << text << std::endl;
            sim.show_assistant_message(text, Simulator::MESSAGE::INFO, Simulator::CAPPY::NEWTON);
        };
        auto days_text = [](const double& days) {
            std::ostringstream text;
            text << std::fixed << std::setprecision(1) << days << " days";
            return text.str();
        };
        log("Real: G, the masses, the distances and the speeds at the start. One second is " + days_text(DAYS_PER_SECOND));
        log("Not real: the sizes, and the distance from the Earth to the Moon, drawn " +
            std::to_string(static_cast<int>(MOON_DISTANCE_SCALE)) + " times longer");
        say("Is Newton's law of gravitation right? Only that attraction acts on the Sun, the Earth and the Moon. "
            "Let us measure a month and a year");

        // Stepped mode: the forces are those of the positions of each step
        Period year, month;
        double previous_time = 0, libration = 0;
        const double timestep = 0.002;
        Clock clock(timestep);
        clock.init();
        while (!sim.should_close_window() && !kill_this_process)
        {
            const double t = sim.get_simulation_time();
            if (t < previous_time)  // it was reset in the GUI
            {
                gravitation.start();
                sim.clear_trails();
                year = month = Period();
                libration = 0;
            }
            previous_time = t;

            gravitation.apply();
            sim.trigger_next_simulation_step();
            gravitation.draw_moon();
            libration = std::max(libration, std::abs(gravitation.libration()));

            const double days = DAYS_PER_SECOND*sim.get_simulation_time();
            if (month.update(days, gravitation.moon_from_earth()))
            {
                const std::string text = "Turn " + std::to_string(month.turns()) + " of the Moon. A month: " + days_text(month.average())
                                         + " (real: " + days_text(REAL_MONTH) + ")";
                if (month.turns() == 1)
                    say(text);
                else
                    log(text);  // only in the Messages panel
            }
            if (year.update(days, gravitation.earth_and_moon()))
            {
                say("Turn " + std::to_string(year.turns()) + " of the Earth. A YEAR: " + days_text(year.average()) + " (real: "
                    + days_text(REAL_YEAR) + ")");
                log("The Moon always showed the same side to the Earth, within "
                    + std::to_string(static_cast<int>(std::ceil(libration))) + " degrees (real: 8)");
            }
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
