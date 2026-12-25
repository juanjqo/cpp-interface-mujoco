/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

/**
Stress demo.

How many humanoids can this computer simulate in real time, with a timestep of 1 ms? Each one has 29 joints driven
by torques and stands on its feet, while a wave of bending knees goes through the crowd.

    ./stress_demo                 finds the number, and then keeps that crowd running
    ./stress_demo 40              only runs 40 humanoids, and prints how fast they are simulated
    ./stress_demo headless        the same, without the window (also: ./stress_demo 40 headless)

It starts with 10 humanoids, and measures the simulated time per second of the clock. While it is real time it adds 10
more, and when it is not, it tries the numbers in between, until it finds the limit. The simulation goes on meanwhile. The
window also takes time from the physics, so without it the result can be higher.

The result depends on the computer, and on what else it is doing. A control loop, cameras, etc. need their own time.
*/

#include "dqrobotics_extensions/interfaces/mujoco/DQ_MujocoInterface.h"
#include "dqrobotics_extensions/interfaces/mujoco/DQ_MujocoSceneBuilder.h"
#include "dqrobotics_extensions/interfaces/mujoco/robots/GenericHumanoidRobot.h"
#include <marinholab/sas/core/sas_clock.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

using namespace DQ_robotics;
using namespace DQ_robotics_extensions;
using namespace Eigen;
using marinholab::sas::core::Clock;
using WallClock = std::chrono::steady_clock;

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

constexpr double TIMESTEP = 0.001;       // of the simulation, in seconds
constexpr double SAMPLING_TIME = 0.02;   // of the control loop: the motors keep their commands in between
constexpr double SPACING = 1.0;          // between the humanoids, in meters
constexpr double REAL_TIME = 0.995;      // the least real-time factor that is real time
constexpr double SETTLING_TIME = 1.0;    // after a change of the crowd, in seconds
constexpr double MEASURING_TIME = 2.0;   // in seconds
constexpr int GROUP = 10;                // the humanoids at the start, and those added each time
constexpr int TOLERANCE = 2;             // of the result, in humanoids

static double seconds_since(const WallClock::time_point& start)
{
    return std::chrono::duration<double>(WallClock::now() - start).count();
}

/*********************************************
 * THE CROWD
 * *******************************************/

class Crowd
{
public:
    explicit Crowd(DQ_MujocoInterface& mi): mi_(mi) {}

    int size() const { return static_cast<int>(humanoids_.size()); }

    /// Adds or removes humanoids, without stopping the simulation
    void resize(const int& size)
    {
        const std::size_t old_size = humanoids_.size();
        mi_.edit_scene([&](DQ_MujocoSceneBuilder& scene) {
            for (int k = this->size(); k > size; k--)
                scene.remove(humanoids_[k - 1].robot.floating_base);
            humanoids_.resize(std::min(this->size(), size));
            for (int k = this->size(); k < size; k++)
                humanoids_.push_back({scene.add_robot(GenericHumanoidRobot::description(),
                                                      "humanoid" + std::to_string(k + 1) + "_", 1 + E_*0.5*place(k)),
                                      VectorXd(), place(k)});
        });
        for (std::size_t k = old_size; k < humanoids_.size(); k++)
            humanoids_[k].q_home = mi_.get_joint_positions(humanoids_[k].robot.joint_names);
        update();  // the new ones fall without commands
    }

    /// Bends the knees of all of them, one after the other. The hips and the ankles keep the trunk upright
    void update()
    {
        // The time of the motion. It goes on without a jump after a change of the crowd, or if the simulation is reset
        const double t = mi_.get_simulation_time();
        const double step = std::clamp(t - previous_time_, 0.0, 2*SAMPLING_TIME);
        previous_time_ = t;
        time_ += step;
        VectorXd kp = VectorXd::Constant(29, 100.0), kd = VectorXd::Constant(29, 3.0);
        kp.head(15).setConstant(500.0);  // the legs and the waist
        kd.head(15).setConstant(8.0);
        const VectorXd zero = VectorXd::Zero(29);
        for (Humanoid& humanoid : humanoids_)
        {
            humanoid.start = std::min(1.0, humanoid.start + step/2.0);  // the motion starts smoothly
            const double bend = 0.2*humanoid.start*(1 - std::cos(1.5*time_ - 0.6*humanoid.place.q(1)));
            VectorXd q = humanoid.q_home;
            for (const int leg : {0, 6})
            {
                q(leg + HIP_PITCH)   -= bend;
                q(leg + KNEE)        += 2*bend;
                q(leg + ANKLE_PITCH) -= bend;
            }
            mi_.set_joint_motor_commands(humanoid.robot.joint_names, q, zero, zero, kp, kd);
        }
    }

    /// The humanoids that are not on their feet
    int fallen() const
    {
        return static_cast<int>(std::count_if(humanoids_.begin(), humanoids_.end(), [this](const Humanoid& humanoid) {
            return mi_.get_base_pose(humanoid.robot.floating_base).translation().q(3) < 0.4;
        }));
    }

    /// Looks at all of them, with the light over them. If the view was moved with the mouse, it stays where it is
    void show()
    {
        const double side = SPACING*std::sqrt(size());
        const DQ center = 0.5*(side - SPACING)*(i_ + j_);
        const auto view = mi_.get_camera_view();
        if (!shown_ || (view.target == view_.target && view.distance == view_.distance && view.azimuth == view_.azimuth
                        && view.elevation == view_.elevation))
        {
            mi_.set_camera_view({center + 0.7*k_, 2.5 + 1.3*side, 215, -25});
            view_ = mi_.get_camera_view();
            shown_ = true;
        }
        DQ_MujocoInterface::LightProperties light = mi_.get_light_properties("sun");
        light.position = center + (4 + side)*k_;
        mi_.set_light_properties("sun", light);
    }

private:
    // In joint_names (from the first joint of each leg)
    static constexpr int HIP_PITCH = 0, KNEE = 3, ANKLE_PITCH = 4;

    struct Humanoid
    {
        DQ_MujocoRobotDescription robot;
        VectorXd q_home;
        DQ place;
        double start = 0;  // from 0, still, to 1
    };

    /// The place of the humanoid k: they fill a square, which grows by a row and a column at a time
    static DQ place(const int& k)
    {
        const int side = static_cast<int>(std::sqrt(k));
        const int rest = k - side*side;
        return SPACING*(rest <= side ? side*i_ + rest*j_ : (rest - side - 1)*i_ + side*j_);
    }

    DQ_MujocoInterface& mi_;
    std::vector<Humanoid> humanoids_;
    double time_ = 0, previous_time_ = 0;
    DQ_MujocoInterface::CameraView view_;  // the last one of show()
    bool shown_ = false;
};

/*********************************************
 * THE MEASUREMENT
 * *******************************************/

/// Measures the simulated time per second of the clock, when the crowd has settled
class RealTimeMeter
{
public:
    explicit RealTimeMeter(DQ_MujocoInterface& mi): mi_(mi) { restart(); }

    void restart()
    {
        start_ = WallClock::now();
        measuring_ = false;
        previous_simulation_time_ = mi_.get_simulation_time();
    }

    /// To call in each iteration of the control loop. True when there is a new measurement
    bool update()
    {
        const double t = mi_.get_simulation_time();
        // It was paused or reset in the GUI: measure again
        if (!mi_.is_simulation_running() || t < previous_simulation_time_)
        {
            restart();
            return false;
        }
        previous_simulation_time_ = t;
        const double elapsed = seconds_since(start_);
        if (!measuring_ && elapsed >= SETTLING_TIME)
        {
            measuring_ = true;
            start_ = WallClock::now();
            start_simulation_time_ = t;
        }
        else if (measuring_ && elapsed >= MEASURING_TIME)
        {
            real_time_factor_ = (t - start_simulation_time_)/elapsed;
            measuring_ = false;
            start_ = WallClock::now();
            return true;
        }
        return false;
    }

    double real_time_factor() const { return real_time_factor_; }

private:
    DQ_MujocoInterface& mi_;
    WallClock::time_point start_;
    bool measuring_ = false;
    double start_simulation_time_ = 0, previous_simulation_time_ = 0, real_time_factor_ = 0;
};


int main(int argc, char** argv)
{
    std::signal(SIGINT, sig_int_handler);
    bool headless = false;
    int humanoids = 0;  // 0: find how many
    for (int k = 1; k < argc; k++)
    {
        const std::string argument = argv[k];
        if (argument == "headless")
            headless = true;
        else if ((humanoids = std::atoi(argv[k])) <= 0)
        {
            std::cerr << "Usage: " << argv[0] << " [number of humanoids] [headless]" << std::endl;
            return 1;
        }
    }
    const bool find = humanoids == 0;

    //--------------------------------------------------------------------------------------------
    // The scene
    //--------------------------------------------------------------------------------------------
    DQ_MujocoSceneBuilder scene("stress demo");
    scene.set_timestep(TIMESTEP);
    scene.add_floor();
    scene.add_light("sun", 4*k_, DQ(0, 0.2, 0.1, -1), true);

    DQ_MujocoInterface mi(headless ? DQ_MujocoInterface::RENDERING::HEADLESS : DQ_MujocoInterface::RENDERING::WINDOW,
                          "", 1600, 960);
    mi.load_model(scene.build());
    mi.set_site_frame_view(false);

    std::cout << std::fixed << std::setprecision(3);
    Crowd crowd(mi);

    //--------------------------------------------------------------------------------------------
    // Run it in real time
    //--------------------------------------------------------------------------------------------
    auto resize = [&](const int& size) {
        std::cout << "Placing " << size << " humanoids..." << std::endl;
        mi.log_message("Placing " + std::to_string(size) + " humanoids");  // in the Messages panel
        crowd.resize(size);
        crowd.show();
    };
    resize(find ? GROUP : std::min(GROUP, humanoids));
    mi.start_simulation();

    int most = 0;        // the largest crowd that ran in real time
    int too_many = 0;    // the smallest one that did not (0: none yet)
    bool finished = !find;
    RealTimeMeter meter(mi);
    Clock clock(SAMPLING_TIME);
    clock.init();
    while (!mi.should_close_window() && !kill_this_process)
    {
        crowd.update();
        mi.plot("real-time factor", mi.get_real_time_factor());
        mi.plot("humanoids", crowd.size());
        if (!find && crowd.size() < humanoids)
        {
            resize(std::min(crowd.size() + GROUP, humanoids));
            meter.restart();
        }
        else if (meter.update())
        {
            const double factor = meter.real_time_factor();
            const int fallen = crowd.fallen();
            std::cout << crowd.size() << " humanoids: real-time factor " << factor;
            if (fallen > 0)
                std::cout << " (" << fallen << " fell)";
            std::cout << std::endl;
            if (factor < REAL_TIME)
                mi.log_message(std::to_string(crowd.size()) + " humanoids are not simulated in real time",
                               DQ_MujocoInterface::MESSAGE::WARNING);

            if (finished && headless)
                break;
            if (!finished)
            {
                (factor >= REAL_TIME ? most : too_many) = crowd.size();
                int next = too_many == 0 ? most + GROUP : (most + too_many)/2;
                finished = next == 0 || (too_many > 0 && most > 0 && too_many - most <= TOLERANCE);
                if (finished)
                {
                    next = most;
                    std::cout << "\nThis computer simulates " << most << " humanoids (" << 29*most
                              << " joints) in real time, with a timestep of " << 1e3*TIMESTEP << " ms\n" << std::endl;
                    mi.log_message("This computer simulates " + std::to_string(most) + " humanoids in real time");
                    if (headless || most == 0)
                        break;
                }
                if (next != crowd.size())
                    resize(next);
                meter.restart();
            }
        }
        clock.update_and_sleep();
    }
    mi.stop_simulation();
    return 0;
}
