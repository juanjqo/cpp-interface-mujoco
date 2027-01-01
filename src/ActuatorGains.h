/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2027 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the gains of the actuators of SceneBuilder::add_actuator(), and of those of a file that are as them.

#pragma once
#include <optional>
#include "mujoco/mujoco.h"
#include "mujoco_stage/SceneBuilder.h"

namespace mujoco_stage
{

struct ActuatorGains
{
    SceneBuilder::ACTUATOR type = SceneBuilder::ACTUATOR::MOTOR;
    double gain = 1;
    double damping = 0;  // of a POSITION
};

/**
 * @brief actuator_type returns the type of an actuator, or nothing if it is another one of MuJoCo (e.g., a muscle, or one with a filter).
 * @param gain, bias The parameters of its gain and of its bias, as in mjModel and in mjsActuator.
 */
inline std::optional<SceneBuilder::ACTUATOR> actuator_type(const int& gain_type, const int& bias_type, const int& dynamics,
                                                           const double* gain, const double* bias)
{
    if (gain_type != mjGAIN_FIXED || dynamics != mjDYN_NONE || gain[0] == 0)
        return std::nullopt;
    if (bias_type == mjBIAS_NONE)
        return SceneBuilder::ACTUATOR::MOTOR;
    if (bias_type != mjBIAS_AFFINE || bias[0] != 0)
        return std::nullopt;
    if (bias[1] == -gain[0])
        return SceneBuilder::ACTUATOR::POSITION;
    if (bias[1] == 0 && bias[2] == -gain[0])
        return SceneBuilder::ACTUATOR::VELOCITY;
    return std::nullopt;
}

/// The gains of an actuator of a joint, or nothing if it is of another type, or of a plugin
inline std::optional<ActuatorGains> actuator_gains(const mjModel* m, const int& actuator)
{
    const mjtNum *gain = m->actuator_gainprm + mjNGAIN * actuator, *bias = m->actuator_biasprm + mjNBIAS * actuator;
    const auto type = actuator_type(m->actuator_gaintype[actuator], m->actuator_biastype[actuator], m->actuator_dyntype[actuator], gain, bias);
    if (!type || m->actuator_plugin[actuator] >= 0
        || (m->actuator_trntype[actuator] != mjTRN_JOINT && m->actuator_trntype[actuator] != mjTRN_JOINTINPARENT))
        return std::nullopt;
    if (*type == SceneBuilder::ACTUATOR::MOTOR)
        return ActuatorGains{*type, gain[0] * m->actuator_gear[6 * actuator], 0};
    return ActuatorGains{*type, gain[0], *type == SceneBuilder::ACTUATOR::POSITION ? -bias[2] : 0};
}

}
