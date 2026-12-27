/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#pragma once

struct GLFWwindow;

namespace mujoco_stage
{

/**
 * @brief protect_context makes the main thread wait until a frame ends before it updates the OpenGL context of a window,
 *        on macOS. Main thread only, just after the window is created. It does nothing in the other systems.
 *
 * GLFW updates the context of its windows in the main thread, while it processes the events, when they change their size
 * or the screens change (also a moment after a program starts). If another thread is drawing with that context, the
 * driver of macOS loses the images of the window and the program crashes.
 */
void protect_context(GLFWwindow* window);

/**
 * @brief forget_context is called before a window of protect_context() is destroyed. No thread can be drawing in it.
 */
void forget_context(GLFWwindow* window);

/**
 * @brief ContextUse exists while a thread that is not the main one uses the context of a window, e.g., for a frame.
 *        It must be short, and the thread cannot have two of the same window.
 */
class ContextUse
{
public:
    explicit ContextUse(GLFWwindow* window);
    ~ContextUse();
    ContextUse(const ContextUse&) = delete;
    ContextUse& operator=(const ContextUse&) = delete;

private:
    [[maybe_unused]] void* guard_ = nullptr;
};

}  // namespace mujoco_stage
