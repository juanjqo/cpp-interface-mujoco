/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

/**
Free-flying robot example.

A cup of coffee flies to a desired pose, between ten spheres, without touching them or the floor. It is the example of DQ
Robotics for CoppeliaSim of https://github.com/dqrobotics/cpp-examples/pull/17, in mujoco_stage.

The cup is a free-flying robot: its configuration is its pose x, a unit dual quaternion, and the control input is its twist xi
(x_dot = 0.5*xi*x). In each step, a quadratic program gives the twist that reduces the error of the pose, subject to the
vector field inequalities (VFIs) that keep the cup away from the spheres and above the floor:

    min  ||M*xi + 2*lambda*log(x_error)||^2   subject to   A*xi <= b

The twist has limits too, which are in the same inequalities.

It is solved with qpOASES, through marinholab::solvers::qpoases (https://github.com/MarinhoLab/solver-qpoases).

A transparent sphere shows the safe distance of each obstacle: the center of the cup cannot be inside. It turns red while its
inequality is active, that is, while it changes the way of the cup.

The motion is kinematic: the program moves the cup with set_body_pose(). The poses of the spheres and of the target are read in
each step, so they can be moved in the window (select one, and press W), and the cup reacts. The constraints take the spheres as
still: one that is moved fast can get closer than the safe distance.

The cup is in the folder coffee_cup, which the build copies next to the executable: run it from there.
*/

#include "mujoco_stage/Simulator.h"
#include "mujoco_stage/SceneBuilder.h"
#include <dqrobotics/robot_modeling/DQ_Kinematics.h>
#include <dqrobotics/utils/DQ_Geometry.h>
#include <dqrobotics/utils/DQ_LinearAlgebra.h>
#include <marinholab/sas/core/sas_clock.hpp>
#include <marinholab/solvers/qpoases.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <csignal>
#include <exception>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

using DQ_robotics::C8;
using DQ_robotics::DQ;
using DQ_robotics::DQ_Geometry;
using DQ_robotics::DQ_Kinematics;
using DQ_robotics::E_;
using DQ_robotics::haminus8;
using DQ_robotics::i_;
using DQ_robotics::j_;
using DQ_robotics::k_;
using DQ_robotics::pinv;
using DQ_robotics::Q8;
using DQ_robotics::vec6;
using Eigen::MatrixXd;
using Eigen::Vector4d;
using Eigen::VectorXd;
using marinholab::sas::core::Clock;
using mujoco_stage::Model;
using mujoco_stage::SceneBuilder;
using mujoco_stage::Simulator;
using BODY = SceneBuilder::BODY;

/*********************************************
 * SIGNAL HANDLER
 * *******************************************/

static std::atomic_bool kill_this_process(false);

static void sig_int_handler(int)
{
    kill_this_process = true;
}

/*********************************************
 * THE SCENE
 * *******************************************/

constexpr double T = 0.01;  // sampling time, in seconds
constexpr double OBSTACLE_RADIUS = 0.15;
constexpr double MAX_TWIST = 5;  // of each coefficient, in rad/s or m/s
constexpr double SAFE_DISTANCE = 0.25;  // from the center of the cup to that of each sphere
constexpr double SAFE_HEIGHT = 0.08;  // of the center of the cup
static const Vector4d FREE(0.4, 0.8, 1.0, 0.10), ACTIVE(1.0, 0.15, 0.1, 0.22);  // the colors of the zones

struct Obstacle
{
    std::string name;
    DQ position;
    Vector4d color;
};

static const std::vector<Obstacle> OBSTACLES = {
    {"obstacle1",  -0.60*i_ + 0.25*j_ + 0.25*k_, {0.10, 0.85, 0.10, 1}},
    {"obstacle2",  -0.10*i_ + 0.30*j_ + 0.25*k_, {0.90, 0.85, 0.05, 1}},
    {"obstacle3",  -0.50*i_ - 0.30*j_ + 0.40*k_, {0.05, 0.05, 0.80, 1}},
    {"obstacle4",   0.55*i_ + 0.35*j_ + 0.20*k_, {0.85, 0.05, 0.05, 1}},
    {"obstacle5",   0.45*i_ - 0.35*j_ + 0.45*k_, {0.90, 0.45, 0.05, 1}},
    {"obstacle6",  -0.10*i_ - 0.30*j_ + 0.60*k_, {0.80, 0.05, 0.50, 1}},
    {"obstacle7",   0.12*i_ + 0.02*j_ + 0.62*k_, {0.05, 0.80, 0.85, 1}},
    {"obstacle8",   0.10*i_ + 0.50*j_ + 0.60*k_, {0.65, 0.05, 0.80, 1}},
    {"obstacle9",   0.45*i_ + 0.40*j_ + 0.95*k_, {0.90, 0.45, 0.05, 1}},
    {"obstacle10",  0.70*i_ + 0.05*j_ + 0.65*k_, {0.05, 0.45, 0.10, 1}},
};

/// The pose with the rotation r (a unit quaternion) and the position p (a pure quaternion)
static DQ pose(const DQ& r, const DQ& p)
{
    return r + 0.5*E_*p*r;
}

static DQ rotation(const double& angle, const DQ& axis)
{
    return std::cos(angle/2) + std::sin(angle/2)*axis;
}

static Model build_scene()
{
    SceneBuilder scene("free_flying_robot");
    scene.set_timestep(T);
    scene.add_floor();
    scene.add_light("sun", 3*k_, DQ(0, 0.3, 0.4, -1), true);

    for (const Obstacle& obstacle : OBSTACLES)
        scene.add_sphere(obstacle.name, 1 + 0.5*E_*obstacle.position, OBSTACLE_RADIUS, BODY::KINEMATIC, obstacle.color);

    // The cup: its sleeve of cardboard and its lid are fixed to it
    const std::string cup = "coffee_cup/";  // the folder of its files
    const Vector4d red(0.50, 0.01, 0.03, 1), white(1, 1, 1, 1);
    const DQ x_start = pose(rotation(-M_PI/3, k_), -1.0*i_ + 0.55*j_ + 0.10*k_);
    scene.add_mesh("coffee_drone", x_start, cup + "cup.obj", BODY::KINEMATIC, red);
    scene.add_mesh("sleeve", DQ(1), cup + "sleeve.obj", BODY::FIXED, white, 0.01, 1, "coffee_drone");
    scene.set_texture("sleeve", cup + "sleeve.png");
    scene.add_mesh("lid", DQ(1), cup + "lid.obj", BODY::FIXED, white, 0.01, 1, "coffee_drone");
    scene.set_texture("lid", cup + "lid.png");

    // The target, and two cameras: one flies behind the cup, and the other one looks at the target
    const DQ target = 1.25*i_ - 0.10*j_ + 0.70*k_;
    scene.add_site("xdesired", pose(rotation(0.3, k_)*rotation(0.2, j_), target));
    scene.add_camera("behind_the_cup", SceneBuilder::look_at(-0.42*i_ + 0.20*k_, 0.02*k_), "coffee_drone");
    scene.add_camera("target", SceneBuilder::look_at(target + 0.45*i_ + 0.10*j_ + 0.18*k_, target));
    return scene.build();
}

/*********************************************
 * THE CONSTRAINTS
 * *******************************************/

/**
 * @brief This function computes the VFI constraints required to prevent collisions between the robot and
 *        the environment, and the limits of the twist.
 * @param sim The simulator.
 * @param obstacle_names The names of the spherical obstacles in the scene.
 * @param safe_distances The vector containing the safe distances.
 * @param robot_pose The unit dual quaternion that represents
 *                   the free-flying robot configuration.
 * @param robot_jacobian The pose Jacobian of the free-flying robot.
 * @return The desired constraints.
 */
static std::tuple<MatrixXd, VectorXd> compute_constraints(const Simulator& sim,
                                                          const std::vector<std::string>& obstacle_names,
                                                          const std::vector<double>& safe_distances,
                                                          const DQ& robot_pose, const MatrixXd& robot_jacobian)
{
    const DQ t = robot_pose.translation();
    const MatrixXd J_t = DQ_Kinematics::translation_jacobian(robot_jacobian, robot_pose);
    const int n = static_cast<int>(obstacle_names.size());
    MatrixXd A = MatrixXd::Zero(n+1+12, 6);
    VectorXd b = VectorXd::Zero(n+1+12);

    for (int i = 0; i < n; i++)
    {
        const DQ obstacle_translation = sim.get_body_pose(obstacle_names[i]).translation();
        A.row(i) = -1*DQ_Kinematics::point_to_point_distance_jacobian(J_t, t, obstacle_translation);
        b(i)     = DQ_Geometry::point_to_point_squared_distance(t, obstacle_translation)
                   - std::pow(safe_distances[i], 2);
    }
    const DQ floor = k_ + E_*SAFE_HEIGHT;
    A.row(n) = -1*DQ_Kinematics::point_to_plane_distance_jacobian(J_t, t, floor);
    b(n)     = DQ_Geometry::point_to_plane_distance(t, floor);

    // The limits of the twist: -MAX_TWIST <= xi <= MAX_TWIST
    A.bottomRows(12) << MatrixXd::Identity(6, 6), -MatrixXd::Identity(6, 6);
    b.tail(12).setConstant(MAX_TWIST);
    return {A, b};
}


int main()
{
    std::signal(SIGINT, sig_int_handler);
    try
    {
        Simulator sim(Simulator::DISPLAY::WINDOW, "", 1600, 960);
        sim.load_model(build_scene());
        using PANEL = Simulator::PANEL;
        for (const PANEL panel : {PANEL::SCENE, PANEL::PROPERTIES, PANEL::JOINTS, PANEL::SENSORS, PANEL::VISUALIZATION,
                                  PANEL::PROFILER, PANEL::PLOTS, PANEL::MESSAGES})
            sim.set_panel_visible(panel, false);
        // Cappy, the capybara of the GUI, tells what happens
        sim.set_panel_visible(PANEL::ASSISTANT, true);
        sim.show_assistant_message("The cup flies to the target without touching the spheres. Move one: select it, press W and drag "
                                   "its arrows", Simulator::MESSAGE::INFO, Simulator::CAPPY::TIPS);
        sim.set_camera_view({0.85*i_ + 0.05*j_ + 0.25*k_, 3.5, 100, -20});
        sim.add_trail_trajectory("path", "coffee_drone", Simulator::TRAIL_SOURCE::BODY, 5000, 0.002, {0.8, 0.1, 0.7, 1});
        sim.set_camera_window("behind_the_cup", true);  // that of "target" is in View > Camera windows

        const double lambda = 1;
        DQ x = sim.get_body_pose("coffee_drone");

        // The twist has no real parts, so its 8 coefficients come from 6
        MatrixXd IM = MatrixXd::Zero(8, 6);
        for (int i = 0; i < 3; i++)
        {
            IM(i+1, i) = 1.0;
            IM(i+5, i+3) = 1.0;
        }

        marinholab::solvers::qpoases::Solver solver;

        std::vector<std::string> obstacle_names;
        for (const Obstacle& obstacle : OBSTACLES)
            obstacle_names.push_back(obstacle.name);
        const std::vector<double> safe_distances(obstacle_names.size(), SAFE_DISTANCE);

        // The zones where the center of the cup cannot be: they are only drawn, and move with the spheres
        using TRAIL_SOURCE = Simulator::TRAIL_SOURCE;
        using ZONE = Simulator::ZONE;
        for (const std::string& obstacle : obstacle_names)
            sim.add_zone(obstacle, obstacle, TRAIL_SOURCE::BODY, ZONE::SPHERE, {SAFE_DISTANCE, 0, 0}, FREE);

        const MatrixXd Aeq;
        const VectorXd beq;
        bool at_the_target = false;
        int step = 0;
        double closest = std::numeric_limits<double>::max();

        Clock clock(T);
        clock.init();
        while (!sim.should_close_window() && !kill_this_process)
        {
            DQ xd = sim.get_site_pose("xdesired");
            if ((x.conj()*xd).q(0) < 0)
                xd = -1*xd;  // the same pose, by the shortest way
            const DQ xerror = x.conj()*xd;

            const MatrixXd J = haminus8(0.5*x)*IM;  // the pose Jacobian: vec8(x_dot) = J*vec6(xi)
            const MatrixXd M = pinv(Q8(xerror))*haminus8(xd)*C8()*J;
            const MatrixXd H = M.transpose()*M;
            const VectorXd yerror = vec6(log(xerror));
            const VectorXd f = 2*lambda*yerror.transpose()*M;

            const auto [A, b] = compute_constraints(sim, obstacle_names, safe_distances, x, J);
            VectorXd uvec = VectorXd::Zero(6);
            try
            {
                uvec = solver.solve_quadratic_program(H, f, A, b, Aeq, beq);
            }
            catch (const std::runtime_error&)
            {
                // No twist satisfies all the constraints, e.g., with the cup between two spheres that were moved: it waits
                solver = marinholab::solvers::qpoases::Solver();
                sim.show_assistant_message("The cup has no way to keep its distance from the spheres, so it waits. Move one away",
                                           Simulator::MESSAGE::WARNING);  // in each step, but Cappy says it once
            }

            const VectorXd margin = b - A*uvec;  // 0 if the inequality is active
            for (std::size_t i = 0; i < obstacle_names.size(); i++)
                sim.set_zone_color(obstacle_names[i], margin(i) < 1e-6 ? ACTIVE : FREE);

            x = exp(T/2*DQ(uvec))*x;
            sim.set_body_pose("coffee_drone", x);
            sim.trigger_next_simulation_step();

            if (!at_the_target && step++ % 50 == 0)
                std::cout << "error: " << yerror.norm() << std::endl;
            for (const std::string& obstacle : obstacle_names)
                closest = std::min(closest, (sim.get_body_pose(obstacle).translation() - x.translation()).vec3().norm());
            if (yerror.norm() < 0.0001 && !at_the_target)
            {
                std::cout << "The cup is at the target after " << sim.get_simulation_time() << " s. Its center was never closer than "
                          << closest << " m to that of a sphere (safe distance: " << safe_distances[0] << " m)" << std::endl;
                sim.show_assistant_message("The coffee is served! The center of the cup was never closer than "
                                           + std::to_string(static_cast<int>(100*closest)) + " cm to that of a sphere",
                                           Simulator::MESSAGE::INFO, Simulator::CAPPY::COFFEE);
            }
            at_the_target = yerror.norm() < 0.0001;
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
