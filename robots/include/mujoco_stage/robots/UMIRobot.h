/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage

The model of the UMIRobot (robots/models/umirobot), which the library of this class has inside, is under the
GPL-3.0-or-later: so are the programs that link that library, when they are distributed.
*/


#pragma once
#include <dqrobotics/robot_modeling/DQ_SerialManipulatorDH.h>
#include <mujoco_stage/RobotDescription.h>

namespace mujoco_stage::robots
{

/**
 * @brief The UMIRobot (https://mmmarinho.github.io/UMIRobot/), the open-{software, hardware} low-cost robotic
 *        manipulator for education of Murilo M. Marinho: a 5-DoF arm of hobby servos.
 *
 * It is in its own library, mujoco_stage::umirobot, because its model is under the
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
 * #include <mujoco_stage/robots/UMIRobot.h>
 *
 * SceneBuilder scene;
 * scene.add_floor();
 * const auto robot = scene.add_robot(UMIRobot::description(UMIRobot::FINISH::METAL), "umirobot_");
 * sim.load_model(scene.build());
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

    static RobotDescription description(const FINISH& finish = FINISH::PLASTIC);
    static DQ_robotics::DQ_SerialManipulatorDH kinematics();
};

}
