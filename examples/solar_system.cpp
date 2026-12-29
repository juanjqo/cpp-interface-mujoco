/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

/**
Solar system example: the Sun and its eight planets, with Newton's law of universal gravitation.

They are free bodies in a scene without gravity. set_base_twist() gives each planet the speed that it has where it is closest to the
Sun, and from then on, only the attraction of all the others acts on it: F = G*m1*m2/d^2, with set_external_wrench(). The masses, the
distances and the speeds are the real ones. The program measures the year of each planet, and compares it with the real one.
Cappy, the capybara of the GUI, tells them, dressed as Newton.

The lines are the ellipses of Kepler, drawn before the simulation starts. Nothing makes the planets follow them, but they do.

See sun_earth_moon.cpp first: it is the same, explained in detail, with fewer bodies.

What is not real:

- The drawing. Each planet has two bodies: the real one, which is too small to be seen, and another one that is drawn larger, in the
  same direction from the Sun but closer. Neptune is 78 times farther than Mercury: the square roots of the distances are drawn, and it
  is 9 times farther. The sizes are drawn in the same way.
- All the orbits are in the same plane. The real ones are tilted 7 degrees or less.
- Each planet starts where it is closest to the Sun. They are not all there on the same day.
- They turn about their axes TURNS_SLOWER times slower. Otherwise, the Earth would turn 20 times per second.

    ./solar_system           with the realistic images (Filament), if they are available
    ./solar_system classic   with the renderer of MuJoCo

Run it from the directory that contains the folder solar_system_scene (the build copies it next to the executable).
*/

#include "mujoco_stage/Simulator.h"
#include "mujoco_stage/SceneBuilder.h"
#include <marinholab/sas/core/sas_clock.hpp>
#include <atomic>
#include <cctype>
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

// The values, in SI units, of the units of the scene
constexpr double DAYS_PER_SECOND = 20;  // of the simulation
constexpr double LENGTH = 1e10;
constexpr double MASS = 1e24;
constexpr double TIME = DAYS_PER_SECOND*86400;
constexpr double TIMESTEP = 0.001;  // 29 minutes. Mercury needs small steps

constexpr double G = 6.6743e-11*(MASS*TIME*TIME)/(LENGTH*LENGTH*LENGTH);

/*********************************************
 * THE REAL VALUES
 * *******************************************/

struct Planet
{
    std::string name;
    double mass;        // kg
    double radius;      // km
    double distance;    // km, where it is closest to the Sun (the perihelion)
    double speed;       // km/s, there
    double direction;   // degrees, from the Sun, there
    double tilt;        // degrees, of its axis. With more than 90, it turns backwards
    double turn;        // days, about its axis
    double year;        // days. Only to compare it with the result
    Vector4d color;     // of its ellipse
};

static const std::vector<Planet> PLANETS = {
    {"Mercury", 3.301e23,   2440,   46.000e6, 58.97,  77.5,   0.0,  58.646,    87.969, {0.60, 0.56, 0.52, 1}},
    {"Venus",   4.8673e24,  6052,  107.480e6, 35.26, 131.6, 177.4, 243.02,    224.701, {0.93, 0.80, 0.50, 1}},
    {"Earth",   5.9722e24,  6371,  147.095e6, 30.29, 102.9,  23.4,   0.99727, 365.256, {0.25, 0.55, 1.00, 1}},
    {"Mars",    6.4169e23,  3390,  206.650e6, 26.50, 336.1,  25.2,   1.02596, 686.980, {0.90, 0.42, 0.22, 1}},
    {"Jupiter", 1.89813e27, 69911, 740.595e6, 13.72,  14.7,   3.1,   0.41354, 4332.589, {0.85, 0.68, 0.50, 1}},
    {"Saturn",  5.6832e26,  58232, 1357.554e6, 10.14, 92.6,  26.7,   0.44401, 10759.22, {0.92, 0.82, 0.58, 1}},
    {"Uranus",  8.6811e25,  25362, 2732.696e6, 7.13, 170.9,  97.8,   0.71833, 30685.4,  {0.60, 0.88, 0.92, 1}},
    {"Neptune", 1.02409e26, 24622, 4471.050e6, 5.47,  44.9,  28.3,   0.67125, 60189.0,  {0.30, 0.48, 1.00, 1}},
};

constexpr double SUN_MASS = 1.98841e30/MASS, SUN_TURN = 25.4;

/*********************************************
 * HOW IT IS DRAWN
 * *******************************************/

constexpr double SUN_RADIUS = 1.0;
constexpr double TURNS_SLOWER = 50;

/// How far from the Sun a planet is drawn: 3 for the Earth
static double drawn_distance(const double& distance) { return 3*std::sqrt(distance*LENGTH/1.496e11); }
static double drawn_radius(const Planet& planet) { return 0.2*std::sqrt(planet.radius/6371); }

const std::string IMAGES = "solar_system_scene/";  // next to the executable

/// The bodies that the physics moves. The others, with the name of the planet, are the ones that are seen
static std::string real(const std::string& planet) { return "real_" + planet; }

/// Each planet has its own light, since the light of the Sun is too weak for Neptune if it is right for Mercury. It is between both,
/// at this distance from the planet, in radii
constexpr double LIGHT_DISTANCE = 4;
static std::string light(const std::string& planet) { return "light_of_" + planet; }

/// The ellipse that Kepler found, with the Sun in one of its foci, for the distance and the speed where they are closest. The physics
/// does not use it
static std::vector<DQ> ellipse_of_kepler(const Planet& planet)
{
    const double closest = planet.distance*1000/LENGTH, h = closest*planet.speed*1000*TIME/LENGTH;
    const double p = h*h/(G*(SUN_MASS + planet.mass/MASS)), eccentricity = p/closest - 1;
    std::vector<DQ> points;
    for (int k = 0; k <= 360; k++)
    {
        const double angle = k*M_PI/180, direction = angle + planet.direction*M_PI/180;
        points.push_back(drawn_distance(p/(1 + eccentricity*std::cos(angle)))*(std::cos(direction)*i_ + std::sin(direction)*j_));
    }
    return points;
}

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

/// What the scene builder does not have: the lights, and the surface of the Sun, which shines
static void light_the_scene(std::string& xml)
{
    const std::string material = "<material name=\"" + attribute(xml, "<geom name=\"Sun\"", "material") + "\"";
    const std::string texture = attribute(xml, material, "texture");
    const std::size_t start = xml.find(material);
    xml.replace(start, xml.find("/>", start) + 2 - start,
                material + " emission=\"1\" metallic=\"0\" roughness=\"1\"><layer role=\"rgb\" texture=\"" + texture + "\"/>"
                "<layer role=\"emissive\" texture=\"" + texture + "\"/></material>");

    // The renderer of MuJoCo has few lights, but they reach any distance: only one, in the Sun. The others are for Filament, and
    // nearly black for that renderer. "sky" has no image, so it lights nothing, but its intensity is that of the stars
    replace(xml, "<body name=\"Sun\">", R"(<body name="Sun">
      <light name="sunlight_classic" type="spot" cutoff="180" exponent="0" diffuse="1 0.97 0.92" castshadow="false"/>)");
    std::ostringstream lights;
    for (const Planet& planet : PLANETS)
    {
        const double distance = LIGHT_DISTANCE*drawn_radius(planet);
        lights << "<body name=\"" << light(planet.name) << "\" mocap=\"true\"><light name=\"" << light(planet.name) << "\" type=\"spot\" "
               << "dir=\"1 0 0\" cutoff=\"40\" diffuse=\"0.01 0.0097 0.0092\" intensity=\"" << 8e6*distance*distance << "\" range=\""
               << 2.2*distance << "\" castshadow=\"false\"/></body>\n";
    }
    replace(xml, "</worldbody>", lights.str() + "<light name=\"sky\" type=\"image\" intensity=\"30000\"/>\n</worldbody>");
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

static Model build_scene()
{
    SceneBuilder scene("solar_system");
    scene.set_gravity(DQ(0));  // that of the surface of the Earth: here, the attraction is computed
    scene.set_timestep(TIMESTEP);

    SceneBuilder::SkyImages sky;
    sky.right = IMAGES + "sky_right.png";
    sky.left = IMAGES + "sky_left.png";
    sky.up = IMAGES + "sky_up.png";
    sky.down = IMAGES + "sky_down.png";
    sky.front = IMAGES + "sky_front.png";
    sky.back = IMAGES + "sky_back.png";
    scene.set_sky(sky);

    // Where they start is set in SolarSystem::start()
    const Vector4d white(1, 1, 1, 1);
    auto set_look = [&](const std::string& name, const std::string& image) {
        scene.set_collisions(name, false);
        scene.set_texture(name, IMAGES + image);
        scene.set_material(name, 0, 0.9);
    };
    scene.add_sphere("Sun", DQ(1), SUN_RADIUS, BODY::FREE, white, SUN_MASS);
    set_look("Sun", "sun.png");
    for (const Planet& planet : PLANETS)
    {
        scene.add_sphere(real(planet.name), DQ(1), planet.radius*1000/LENGTH, BODY::FREE, white, planet.mass/MASS);
        scene.set_collisions(real(planet.name), false);
        scene.add_sphere(planet.name, DQ(1), drawn_radius(planet), BODY::KINEMATIC, white);
        std::string image = planet.name + ".png";
        image[0] = static_cast<char>(std::tolower(image[0]));
        set_look(planet.name, image);
        if (planet.name == "Saturn")
        {
            scene.add_mesh("rings", DQ(1), IMAGES + "rings.obj", BODY::FIXED, white, 1.0, drawn_radius(planet), "Saturn");
            set_look("rings", "rings.png");
        }
    }
    return scene.build();
}

/*********************************************
 * THE PHYSICS
 * *******************************************/

class SolarSystem
{
public:
    explicit SolarSystem(Simulator& sim): sim_(sim)
    {
        names_ = {"Sun"};
        masses_ = {SUN_MASS};
        for (const Planet& planet : PLANETS)
        {
            names_.push_back(real(planet.name));
            masses_.push_back(planet.mass/MASS);
        }
    }

    /// Puts the bodies in their places, with their velocities
    void start()
    {
        DQ momentum(0);
        for (const Planet& planet : PLANETS)
        {
            const double angle = planet.direction*M_PI/180, tilt = planet.tilt*M_PI/180;
            const DQ p = (planet.distance*1000/LENGTH)*(std::cos(angle)*i_ + std::sin(angle)*j_);
            const DQ v = (planet.speed*1000*TIME/LENGTH)*(-std::sin(angle)*i_ + std::cos(angle)*j_);
            set_state(real(planet.name), std::cos(tilt/2) + std::sin(tilt/2)*j_, p, v, planet.turn);
            momentum = momentum + (planet.mass/MASS)*v;
        }
        // The Sun moves too, so that all together stay in the same place
        set_state("Sun", DQ(1), DQ(0), -(1/SUN_MASS)*momentum, SUN_TURN);
        draw();
    }

    /// The attraction between each pair of bodies, for the next step
    void apply()
    {
        std::vector<DQ> x, forces(names_.size(), DQ(0));
        for (const std::string& name : names_)
            x.push_back(sim_.get_base_pose(name));
        for (std::size_t a = 0; a < x.size(); a++)
            for (std::size_t b = 0; b < a; b++)
            {
                const DQ from_a_to_b = x[b].translation() - x[a].translation();
                const double d = from_a_to_b.vec3().norm();
                const DQ force = (G*masses_[a]*masses_[b]/(d*d))*(from_a_to_b*(1/d));
                forces[a] = forces[a] + force;  // action and reaction
                forces[b] = forces[b] - force;
            }
        for (std::size_t a = 0; a < x.size(); a++)
        {
            const DQ r = x[a].P();
            sim_.set_external_wrench(names_[a], conj(r)*forces[a]*r);  // it is expressed in the body frame
        }
    }

    /// Puts the planets that are seen, and their lights, in the directions of the real ones
    void draw()
    {
        const DQ sun = sim_.get_base_pose("Sun").translation();
        for (const Planet& planet : PLANETS)
        {
            const DQ p = from_sun(planet), r = sim_.get_base_pose(real(planet.name)).P();
            const double d = p.vec3().norm(), angle = std::atan2(p.q(2), p.q(1));
            const DQ direction = p*(1/d);
            const DQ p_drawn = sun + drawn_distance(d)*direction;
            const DQ p_light = p_drawn - LIGHT_DISTANCE*drawn_radius(planet)*direction;
            const DQ r_light = std::cos(angle/2) + std::sin(angle/2)*k_;
            sim_.set_body_pose(planet.name, r + 0.5*E_*p_drawn*r);
            sim_.set_body_pose(light(planet.name), r_light + 0.5*E_*p_light*r_light);
        }
    }

    DQ from_sun(const Planet& planet) const
    {
        return sim_.get_base_pose(real(planet.name)).translation() - sim_.get_base_pose("Sun").translation();
    }

private:
    /// The velocity v is given in the world. The body turns about its z axis once in those days
    void set_state(const std::string& body, const DQ& r, const DQ& p, const DQ& v, const double& turn)
    {
        sim_.set_base_pose(body, r + 0.5*E_*p*r);
        sim_.set_base_twist(body, (2*M_PI*DAYS_PER_SECOND/turn/TURNS_SLOWER)*k_ + E_*(conj(r)*v*r), RF::BODY_FRAME);
    }

    Simulator& sim_;
    std::vector<std::string> names_;
    std::vector<double> masses_;
};

int main(int argc, char** argv)
{
    std::signal(SIGINT, sig_int_handler);
    const bool classic = argc > 1 && std::string(argv[1]) == "classic";
    if (argc > 1 && !classic)
    {
        std::cerr << "Usage: ./solar_system [classic]" << std::endl;
        return 1;
    }
    try
    {
        Model model = build_scene();
        light_the_scene(model.xml);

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
        view.target = -5*j_;  // the near side of the orbits looks larger
        view.distance = 27;
        view.azimuth = 90;
        view.elevation = -35;
        sim.set_camera_view(view);

        SolarSystem solar_system(sim);
        solar_system.start();
        for (const Planet& planet : PLANETS)
        {
            const std::string ellipse = "ellipse_of_" + planet.name;
            sim.add_trajectory(ellipse, ellipse_of_kepler(planet));
            sim.set_trajectory_style(ellipse, planet.color, 1.5);
            sim.add_reference_frame(planet.name, 0.001, 0.001);  // too small to be seen: only its name
        }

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
        log("Not real: the drawing. It shows the square roots of the distances and of the sizes");
        say("Only Newton's law of gravitation moves the planets. The lines are the ellipses of Kepler: nothing makes the planets "
            "follow them, but they do");

        // How much each planet has turned around the Sun, to measure its year: until it completes the first turn
        std::vector<double> turned, previous;
        auto restart = [&]() {
            turned.assign(PLANETS.size(), 0);
            previous.clear();
            for (const Planet& planet : PLANETS)
                previous.push_back(planet.direction*M_PI/180);
        };
        restart();

        // Stepped mode: the forces are those of the positions of each step
        double previous_time = 0;
        Clock clock(TIMESTEP);
        clock.init();
        while (!sim.should_close_window() && !kill_this_process)
        {
            if (sim.get_simulation_time() < previous_time)  // it was reset in the GUI
            {
                solar_system.start();
                restart();
            }

            solar_system.apply();
            sim.trigger_next_simulation_step();
            solar_system.draw();
            for (const Planet& planet : PLANETS)  // the names, on top of the planets
                sim.set_reference_frame_pose(planet.name, 1 + 0.5*E_*(sim.get_body_pose(planet.name).translation()
                                                                      + 1.3*drawn_radius(planet)*k_));
            previous_time = sim.get_simulation_time();

            for (std::size_t k = 0; k < PLANETS.size(); k++)
            {
                if (turned[k] >= 2*M_PI)
                    continue;
                const DQ p = solar_system.from_sun(PLANETS[k]);
                const double angle = std::atan2(p.q(2), p.q(1));
                turned[k] += std::remainder(angle - previous[k], 2*M_PI);
                previous[k] = angle;
                if (turned[k] >= 2*M_PI)
                    say("A year of " + PLANETS[k].name + ": " + days_text(DAYS_PER_SECOND*previous_time) + " (real: "
                        + days_text(PLANETS[k].year) + ")");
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
