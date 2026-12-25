/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

#pragma once

#include <vector>

namespace DQ_robotics_extensions
{

/**
 * @brief make_studio_light makes the environment light of the realistic images: what the materials reflect, and the
 *        light that comes from everywhere. It is a photo studio: a gray room with some soft boxes (large, soft lamps).
 *
 * @return A KTX file (version 1): a cube map, whose smaller images are what the rougher materials reflect, and the
 *         spherical harmonics of its diffuse light, in the format of Filament.
 */
std::vector<unsigned char> make_studio_light();

}  // namespace DQ_robotics_extensions
