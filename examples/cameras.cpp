/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

/**
Cameras example.

Builds a scene with two cameras, and renders them while the simulation runs in real time:
  - "head": on the trunk of the generic quadruped, looking forward (RGB and depth, 30 Hz). The
    quadruped rocks its trunk with its legs, so the camera moves with it.
  - "overview": fixed in the world, looking at the scene (RGB, 10 Hz, FAST quality).

The cameras are rendered offscreen by a camera thread, also in HEADLESS mode (run it with the
argument "headless"). Once per second, the latest image of each camera is written to <camera>.ppm
(open it with any image viewer), and the number of images rendered so far is printed.

What "head" sees is drawn in the window as a point cloud, with colors that show the distance.

The images have the layout of a ROS sensor_msgs/Image ("rgb8", and "32FC1" for the depth): a ROS
driver can publish them as they are, when their count changes, stamped with their simulation time.
*/

#include "mujoco_stage/Simulator.h"
#include "mujoco_stage/SceneBuilder.h"
#include "mujoco_stage/robots/GenericQuadrupedRobot.h"
#include <marinholab/sas/core/sas_clock.hpp>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <csignal>
#include <cstring>
#include <fstream>
#include <iostream>

using DQ_robotics::DQ;
using DQ_robotics::i_;
using DQ_robotics::j_;
using DQ_robotics::k_;
using DQ_robotics::E_;
using Eigen::VectorXd;
using marinholab::sas::core::Clock;
using mujoco_stage::RobotDescription;
using mujoco_stage::SceneBuilder;
using mujoco_stage::Simulator;
using mujoco_stage::robots::GenericQuadrupedRobot;
using BODY = SceneBuilder::BODY;

/*********************************************
 * SIGNAL HANDLER
 * *******************************************/

static std::atomic_bool kill_this_process(false);

static void sig_int_handler(int)
{
    kill_this_process = true;
}

// Writes the RGB image as a binary PPM file
static void write_ppm(const std::string& file, const Simulator::CameraImage& image)
{
    std::ofstream out(file, std::ios::binary);
    out << "P6\n" << image.width << " " << image.height << "\n255\n";
    out.write(reinterpret_cast<const char*>(image.rgb.data()), static_cast<std::streamsize>(image.rgb.size()));
}


int main(int argc, char** argv)
{
    std::signal(SIGINT, sig_int_handler);
    const bool headless = argc > 1 && std::strcmp(argv[1], "headless") == 0;

    //--------------------------------------------------------------------------------------------
    // The scene, with the cameras
    //--------------------------------------------------------------------------------------------
    SceneBuilder scene("cameras example");
    scene.add_floor();
    scene.add_light("sun", 3*k_, DQ(0, 0.36, 0, -1), true);
    const RobotDescription dog = scene.add_robot(GenericQuadrupedRobot::description(), "dog_");
    scene.add_box("red", 1 + 0.5*E_*(1.0*i_ + 0.15*k_), {0.15, 0.15, 0.15}, BODY::FIXED, {0.9, 0.1, 0.1, 1});
    scene.add_sphere("blue", 1 + 0.5*E_*(1.2*i_ + 0.4*j_ + 0.1*k_), 0.1, BODY::FIXED, {0.1, 0.3, 0.9, 1});
    // On the front of the trunk, looking forward (along x) and a bit down
    scene.add_camera("head", SceneBuilder::look_at(0.2*i_ + 0.05*k_, 1.0*i_ - 0.1*k_),
                     dog.floating_base, 60, 640, 480);
    // In the world, looking at the scene
    scene.add_camera("overview", SceneBuilder::look_at(-1.0*i_ - 1.5*j_ + 1.2*k_, 0.4*i_ + 0.2*k_),
                     "", 45, 640, 480);

    Simulator sim(headless ? Simulator::DISPLAY::HEADLESS : Simulator::DISPLAY::WINDOW);
    sim.load_model(scene.build());
    sim.set_panel_visible(Simulator::PANEL::MESSAGES, false);  // this example has no messages
    sim.reset_simulation("home");

    //--------------------------------------------------------------------------------------------
    // Run it in real time, with the cameras
    //--------------------------------------------------------------------------------------------
    sim.start_simulation();
    sim.start_camera("head", 30.0, true);
    sim.start_camera("overview", 10.0, false, Simulator::CAMERA_QUALITY::FAST);

    // What "head" sees, as points in the world: from yellow (near) to cyan (3 m or more). The cameras must not see the points
    sim.add_point_cloud("seen by head", "world", Simulator::TRAIL_SOURCE::BODY);
    sim.set_annotations_in_cameras(false);

    Clock clock(0.002);  // control loop at 500 Hz
    clock.init();
    double next_save_time = 1.0;
    double next_cloud_time = 0.0;
    while (!sim.should_close_window() && !kill_this_process && (!headless || sim.get_simulation_time() < 10.0))
    {
        const double t = sim.get_simulation_time();

        // The quadruped rocks its trunk forward and backward (front and rear hips out of phase)
        const double front = 0.6 + 0.25*sin(2.0*t);
        const double rear = 0.6 - 0.25*sin(2.0*t);
        VectorXd q(8);
        q << front, -2.0*front, front, -2.0*front, rear, -2.0*rear, rear, -2.0*rear;
        sim.set_joint_target_positions(dog.joint_names, q);

        if (t >= next_cloud_time)
        {
            const Simulator::PointCloud cloud = sim.get_camera_point_cloud("head", 8);  // a pixel of every 8 rows and columns
            const Eigen::Vector3d dog_position = sim.get_base_pose(dog.floating_base).translation().vec3();
            Eigen::Matrix3Xd colors(3, cloud.points.cols());
            for (int i = 0; i < colors.cols(); i++)
            {
                const double distance = std::min(1.0, (cloud.points.col(i) - dog_position).norm()/3.0);
                colors.col(i) << 1.0 - distance, 1.0, distance;
            }
            sim.set_point_cloud("seen by head", cloud.points, colors);
            next_cloud_time += 1.0/15;
        }

        // The first images can take more than a second (e.g., with a slow driver): until then, they are empty
        if (t >= next_save_time && sim.get_camera_image("head").count > 0 && sim.get_camera_image("overview").count > 0)
        {
            std::cout << "t = " << t;
            for (const std::string camera : {"head", "overview"})
            {
                const auto image = sim.get_camera_image(camera);
                write_ppm(camera + ".ppm", image);
                std::cout << "  " << camera << ": " << image.count << " images";
            }
            const auto head = sim.get_camera_image("head");
            std::cout << "  (head: distance at the center " << head.depth.at(head.width*(head.height/2) + head.width/2)
                      << " m)" << std::endl;
            next_save_time += 1.0;
        }

        clock.update_and_sleep();
    }
    sim.stop_simulation();
    return 0;
}
