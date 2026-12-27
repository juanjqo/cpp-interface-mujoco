/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#pragma once

namespace mujoco_stage
{

/**
 * @brief open_url opens an address in the default browser, without waiting for it.
 * @return false if there is no program to open it.
 */
bool open_url(const char* url);

}  // namespace mujoco_stage
