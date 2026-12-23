/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

#pragma once

struct GLFWwindow;

// The logo of the library, embedded by CMakeLists.txt (see tools/embed-logo.sh): RGBA pixels, in rows
// from top to bottom. The small one has less detail.
extern const unsigned char dq_mujoco_logo[];
extern const unsigned char dq_mujoco_logo_small[];

namespace DQ_robotics_extensions
{

constexpr int LOGO_SIZE = 192;
constexpr int LOGO_SMALL_SIZE = 32;

/// The class of the windows: the desktop finds their icon with the .desktop file of this name
constexpr const char* WINDOW_CLASS = "cpp-interface-mujoco";

/**
 * @brief set_window_class_hints sets the class (X11) or the application id (Wayland) of the windows
 *        created next. With "", GLFW uses its default again.
 */
void set_window_class_hints(const char* window_class);

/**
 * @brief set_window_icon sets the logo as the icon of a window. It does nothing where the windows have
 *        no icon of their own (macOS and Wayland).
 */
void set_window_icon(GLFWwindow* window);

}  // namespace DQ_robotics_extensions
