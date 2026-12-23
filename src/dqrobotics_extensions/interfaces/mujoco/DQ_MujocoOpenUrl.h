/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++17 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

#pragma once

namespace DQ_robotics_extensions
{

/**
 * @brief open_url opens an address in the default browser, without waiting for it.
 * @return false if there is no program to open it.
 */
bool open_url(const char* url);

}  // namespace DQ_robotics_extensions
