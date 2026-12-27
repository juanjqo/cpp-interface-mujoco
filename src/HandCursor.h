/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the cursor of the window while the mouse moves the camera. GLFW has no closed hand.

#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

namespace mujoco_stage
{

/**
 * @brief The image of a closed hand, white with a black outline, as the cursors of the systems.
 * @param size Its width and its height, in pixels.
 * @return Its pixels (red, green, blue, alpha), by rows from the top. Its center is that of the hand.
 */
inline std::vector<unsigned char> closed_hand_image(const int& size)
{
    // Distances to its parts, in a square of 24 x 24, with y down
    auto capsule = [](double x, double y, double x1, double y1, double x2, double y2, double radius) {
        const double ux = x2 - x1, uy = y2 - y1;
        const double t = std::clamp(((x - x1)*ux + (y - y1)*uy) / (ux*ux + uy*uy), 0.0, 1.0);
        return std::hypot(x - x1 - t*ux, y - y1 - t*uy) - radius;
    };
    auto rounded_box = [](double x, double y, double left, double top, double right, double bottom, double radius) {
        const double dx = std::abs(x - (left + right)/2) - (right - left)/2 + radius;
        const double dy = std::abs(y - (top + bottom)/2) - (bottom - top)/2 + radius;
        return std::hypot(std::max(dx, 0.0), std::max(dy, 0.0)) + std::min(std::max(dx, dy), 0.0) - radius;
    };
    auto hand = [&](double x, double y) {
        double d = rounded_box(x, y, 6.2, 9, 19.6, 18.5, 3.5);          // the palm
        d = std::min(d, rounded_box(x, y, 8.4, 14, 18.2, 20.6, 1.2));   // the wrist
        d = std::min(d, capsule(x, y, 8.1, 7.6, 8.1, 12, 1.9));         // the fingers
        d = std::min(d, capsule(x, y, 11.4, 6.8, 11.4, 12, 1.9));
        d = std::min(d, capsule(x, y, 14.7, 7.2, 14.7, 12, 1.9));
        d = std::min(d, capsule(x, y, 17.8, 8.4, 17.8, 12, 1.8));
        return std::min(d, capsule(x, y, 5.4, 12.2, 8.5, 15.5, 1.8));   // the thumb
    };
    auto lines = [&](double x, double y) {  // between the fingers
        return std::min({capsule(x, y, 9.75, 7.8, 9.75, 11, 0.4), capsule(x, y, 13.05, 7.4, 13.05, 11, 0.4),
                         capsule(x, y, 16.3, 8.2, 16.3, 11, 0.4)});
    };

    constexpr double OUTLINE = 1.2;
    constexpr int SAMPLES = 4;  // per side of a pixel
    std::vector<unsigned char> image(4*static_cast<std::size_t>(size)*size);
    for (int row = 0; row < size; row++)
        for (int column = 0; column < size; column++)
        {
            int covered = 0, white = 0;
            for (int k = 0; k < SAMPLES*SAMPLES; k++)
            {
                const double x = (column + (k % SAMPLES + 0.5)/SAMPLES)*24/size;
                const double y = (row + (k / SAMPLES + 0.5)/SAMPLES)*24/size + 1;
                const double d = hand(x, y);
                covered += d < OUTLINE;
                white += d < 0 && lines(x, y) > 0;
            }
            unsigned char* pixel = &image[4*(static_cast<std::size_t>(row)*size + column)];
            const int gray = covered ? 255*white/covered : 0;
            pixel[0] = pixel[1] = pixel[2] = static_cast<unsigned char>(gray);
            pixel[3] = static_cast<unsigned char>(255*covered/(SAMPLES*SAMPLES));
        }
    return image;
}

}  // namespace mujoco_stage
