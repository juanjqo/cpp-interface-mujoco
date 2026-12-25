/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

/**
Save signals example.

Saves only some data of a simulation in a .csv file, e.g., to plot it in Python or MATLAB: the joints, the pose of the
end effector, and what the controller computes. The end effector of the generic manipulator follows a circle, without a window.

  1. Record the simulation. It keeps everything that MuJoCo has, and what the program gives to plot().
  2. Choose what to write in the .csv file.

See record_and_replay for an example that also shows the recording again in the window.
*/

#include "dqrobotics_extensions/interfaces/mujoco/DQ_MujocoInterface.h"
#include "dqrobotics_extensions/interfaces/mujoco/robots/GenericManipulatorRobot.h"
#include <cmath>
#include <iostream>

using namespace DQ_robotics;
using namespace DQ_robotics_extensions;
using namespace Eigen;


int main()
{
    const DQ_MujocoRobotDescription robot = GenericManipulatorRobot::description();
    const DQ_SerialManipulatorDH kinematics = GenericManipulatorRobot::kinematics();

    DQ_MujocoInterface mi(DQ_MujocoInterface::RENDERING::HEADLESS);
    mi.load_model(robot.model);
    mi.reset_simulation(robot.home_keyframe);

    VectorXd q_target = mi.get_joint_positions(robot.joint_names);
    const DQ center = kinematics.fkm(q_target).translation();
    const double T = 0.002;  // the timestep of the model, in seconds

    //--------------------------------------------------------------------------------------------
    // 1. Record the simulation
    //--------------------------------------------------------------------------------------------
    mi.start_state_recording("save_signals.mjrec");
    while (mi.get_simulation_time() < 10.0)
    {
        // The desired position: a circle with a radius of 10 cm, in 5 s
        const double phi = 2*M_PI*mi.get_simulation_time()/5.0;
        const DQ p_desired = center + 0.1*((std::cos(phi) - 1)*j_ + std::sin(phi)*k_);

        // The controller: the joint velocities that reduce the error (damped least squares)
        const VectorXd q = mi.get_joint_positions(robot.joint_names);
        const DQ x = kinematics.fkm(q);
        const VectorXd error = vec4(p_desired - x.translation());
        const MatrixXd J = DQ_Kinematics::translation_jacobian(kinematics.pose_jacobian(q), x);
        const MatrixXd A = J*J.transpose() + 1e-4*MatrixXd::Identity(4, 4);
        const VectorXd u = J.transpose()*A.ldlt().solve(10.0*error);
        q_target += T*u;
        mi.set_joint_target_positions(robot.joint_names, q_target);

        // What MuJoCo does not have, under the names that you choose. The commands of the actuators (q_target) are already
        // recorded.
        mi.plot("u", u);
        mi.plot("p_desired", p_desired.vec3());

        mi.trigger_next_simulation_step();
    }
    mi.stop_state_recording();

    //--------------------------------------------------------------------------------------------
    // 2. Save what you need. Without `signals`: all the joints, the sensors and the signals of plot()
    //--------------------------------------------------------------------------------------------
    DQ_MujocoInterface::RecordedSignals signals;
    signals.joints = robot.joint_names;         // position, velocity, command and force
    signals.sites = robot.end_effector_sites;   // pose: position and unit quaternion
    signals.plots = {"u", "p_desired"};
    signals.every = 10;                         // a row every 10 steps (20 ms)
    DQ_MujocoInterface::export_state_recording("save_signals.mjrec", "save_signals.csv", signals);

    std::cout << "The signals are in save_signals.csv. To plot them in Python:\n\n"
                 "import pandas as pd\n"
                 "import matplotlib.pyplot as plt\n"
                 "data = pd.read_csv(\"save_signals.csv\")\n"
                 "data.plot(x=\"time\", y=[\"end_effector.y\", \"p_desired[1]\"])\n"
                 "plt.show()" << std::endl;
    return 0;
}
