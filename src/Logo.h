/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#pragma once

struct GLFWwindow;

// The logo of the library, embedded by CMakeLists.txt (see tools/logo/logo.py): RGBA pixels, in rows
// from top to bottom. The small one is closer to the face, for small sizes.
extern const unsigned char mujoco_stage_logo[];
extern const unsigned char mujoco_stage_logo_small[];

namespace mujoco_stage
{

constexpr int LOGO_SIZE = 192;
constexpr int LOGO_SMALL_SIZE = 96;

/// The class of the windows: the desktop finds their icon with the .desktop file of this name
constexpr const char* WINDOW_CLASS = "mujoco_stage";
constexpr const char* EDITOR_WINDOW_CLASS = "mujoco_stage_editor";  // it is an application of the desktop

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

}  // namespace mujoco_stage
