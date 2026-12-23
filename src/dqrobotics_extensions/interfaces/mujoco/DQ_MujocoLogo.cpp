/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

#include "DQ_MujocoLogo.h"
#include "GLFW/glfw3.h"
#include <array>
#include <vector>

namespace DQ_robotics_extensions
{

namespace
{
/**
 * @brief reduce returns a square RGBA image reduced by an integer factor: each pixel is the average of
 *        factor x factor pixels, with their colors weighted by their opacity.
 */
std::vector<unsigned char> reduce(const unsigned char* pixels, const int& size, const int& factor)
{
    const int reduced = size / factor;
    std::vector<unsigned char> result;
    result.reserve(4 * reduced * reduced);
    for (int row = 0; row < reduced; row++)
        for (int column = 0; column < reduced; column++)
        {
            std::array<int, 3> color = {0, 0, 0};
            int alpha = 0;
            for (int y = row * factor; y < (row + 1) * factor; y++)
                for (int x = column * factor; x < (column + 1) * factor; x++)
                {
                    const unsigned char* pixel = pixels + 4 * (y * size + x);
                    for (int c = 0; c < 3; c++)
                        color[c] += pixel[c] * pixel[3];
                    alpha += pixel[3];
                }
            for (const int& c : color)
                result.push_back(static_cast<unsigned char>(alpha > 0 ? c / alpha : 0));
            result.push_back(static_cast<unsigned char>(alpha / (factor * factor)));
        }
    return result;
}
}

void set_window_class_hints(const char* window_class)
{
    glfwWindowHintString(GLFW_X11_CLASS_NAME, window_class);
    glfwWindowHintString(GLFW_X11_INSTANCE_NAME, window_class);
#ifdef GLFW_WAYLAND_APP_ID  // GLFW 3.4
    glfwWindowHintString(GLFW_WAYLAND_APP_ID, window_class);
#endif
}

void set_window_icon(GLFWwindow* window)
{
    std::array<std::vector<unsigned char>, 5> pixels = {
        reduce(dq_mujoco_logo_small, LOGO_SMALL_SIZE, 2),  // 16
        reduce(dq_mujoco_logo_small, LOGO_SMALL_SIZE, 1),  // 32
        reduce(dq_mujoco_logo, LOGO_SIZE, 4),              // 48
        reduce(dq_mujoco_logo, LOGO_SIZE, 2),              // 96
        reduce(dq_mujoco_logo, LOGO_SIZE, 1)};             // 192
    const std::array<int, 5> sizes = {LOGO_SMALL_SIZE / 2, LOGO_SMALL_SIZE, LOGO_SIZE / 4, LOGO_SIZE / 2, LOGO_SIZE};
    std::array<GLFWimage, 5> images;
    for (std::size_t i = 0; i < images.size(); i++)
        images[i] = {sizes[i], sizes[i], pixels[i].data()};

    // GLFW reports an error where the windows have no icon: it is not a problem, so it is not printed
    GLFWerrorfun callback = glfwSetErrorCallback(nullptr);
    glfwSetWindowIcon(window, static_cast<int>(images.size()), images.data());
    glfwGetError(nullptr);
    glfwSetErrorCallback(callback);
}

}  // namespace DQ_robotics_extensions
