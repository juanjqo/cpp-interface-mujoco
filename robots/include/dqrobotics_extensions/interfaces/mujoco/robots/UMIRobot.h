/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.

The model of the UMIRobot (robots/models/umirobot), which the library of this class has inside, is under the
GPL-3.0-or-later: so are the programs that link that library, when they are distributed.
*/


#pragma once
#include <dqrobotics/robot_modeling/DQ_SerialManipulatorDH.h>
#include <dqrobotics_extensions/interfaces/mujoco/DQ_MujocoRobotDescription.h>

namespace DQ_robotics_extensions
{

/**
 * @brief The UMIRobot (https://mmmarinho.github.io/UMIRobot/), the open-{software, hardware} low-cost robotic
 *        manipulator for education of Murilo M. Marinho: a 5-DoF arm of hobby servos.
 *
 * It is in its own library, dqrobotics_extensions::interface-mujoco-umirobot, because its model is under the
 * GPL-3.0-or-later (see robots/models/umirobot/README.md), and the other libraries are under the LGPL-3.0-or-later.
 *
 * - Fixed base (no floating base), with the base at the origin of the robot.
 * - Joints: UMIRobot_joint_1 to UMIRobot_joint_5, all in [-pi/2, pi/2], driven by position actuators.
 * - End effector: the site end_effector. The gripper is not included: the students design their own.
 * - Keyframe "home": q = 0, the upper arm up and the forearm forward.
 * - It has no collisions.
 * - kinematics(): its DQ Robotics model. Its forward kinematics, fkm(q), is the pose of the end_effector site in the
 *   world, with q in the order of joint_names.
 *
 * Example:
 * @code
 * #include <dqrobotics_extensions/interfaces/mujoco/robots/UMIRobot.h>
 *
 * DQ_MujocoSceneBuilder scene;
 * scene.add_floor();
 * const auto robot = scene.add_robot(UMIRobot::description(UMIRobot::FINISH::METAL), "umirobot_");
 * mi.load_model(scene.build());
 * @endcode
 */
class UMIRobot
{
public:
    /**
     * @brief What its parts look made of, above all in the images of Filament.
     *
     * - PLASTIC: printed, with the colors of the UMIRobot.
     * - METAL: anodized and machined aluminium, with black servos.
     */
    enum class FINISH
    {
        PLASTIC,
        METAL
    };

    static DQ_MujocoRobotDescription description(const FINISH& finish = FINISH::PLASTIC);
    static DQ_robotics::DQ_SerialManipulatorDH kinematics();
};

}
