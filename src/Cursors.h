/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the cursors of the window while the mouse moves or rotates the camera, which GLFW does not have.

#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

namespace mujoco_stage
{

/**
 * @brief The image of a cursor, white with a black outline, as those of the systems.
 * @param size Its width and its height, in pixels.
 * @param shape Distance from a point to the shape, negative inside, in a square of 24 x 24 with y down.
 * @param lines The same, of the black lines that are inside the shape.
 * @return Its pixels (red, green, blue, alpha), by rows from the top.
 */
template<typename Shape, typename Lines>
std::vector<unsigned char> cursor_image(const int& size, const Shape& shape, const Lines& lines)
{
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
                const double y = (row + (k / SAMPLES + 0.5)/SAMPLES)*24/size;
                const double d = shape(x, y);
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

/**
 * @brief The hand of a capybara, closed: that of the button that moves the camera (see Icon::CAMERA_MOVE in Gui.cpp), with a thumb and
 *        three short fingers. Its center is that of the image. See cursor_image().
 */
inline std::vector<unsigned char> closed_hand_image(const int& size)
{
    auto capsule = [](double x, double y, double x1, double y1, double x2, double y2, double radius) {
        const double ux = x2 - x1, uy = y2 - y1;
        const double t = std::clamp(((x - x1)*ux + (y - y1)*uy) / (ux*ux + uy*uy), 0.0, 1.0);
        return std::hypot(x - x1 - t*ux, y - y1 - t*uy) - radius;
    };
    auto hand = [&](double x, double y) {
        double d = capsule(x, y, 11.6, 13.2, 14.2, 13.2, 5.2);           // the palm
        d = std::min(d, capsule(x, y, 11.4, 17.8, 14.4, 17.8, 2.4));     // the wrist
        d = std::min(d, capsule(x, y, 8.7, 8.2, 9.2, 12, 2.4));          // the fingers, folded
        d = std::min(d, capsule(x, y, 13, 6.8, 13, 12, 2.5));
        d = std::min(d, capsule(x, y, 17.2, 8.4, 16.8, 12, 2.3));
        return std::min(d, capsule(x, y, 5.4, 12.6, 9.5, 15.2, 2.3));    // the thumb
    };
    auto lines = [&](double x, double y) {  // between the fingers
        return std::min(capsule(x, y, 10.5, 7.8, 10.5, 11, 0.5), capsule(x, y, 15.5, 7.8, 15.5, 11, 0.5));
    };
    return cursor_image(size, hand, lines);
}

/**
 * @brief Two curved arrows, clockwise, around a point: the center of the image. See cursor_image().
 */
inline std::vector<unsigned char> rotation_image(const int& size)
{
    // One of the arrows, over the point (the other one is the same, turned 180 degrees)
    auto arrow = [](double x, double y) {
        constexpr double RADIUS = 7.8, HALF_WIDTH = 0.9;
        constexpr double START = 3.35, END = 5.35;  // rad, from the x axis to the y axis: clockwise, since y is down
        double angle = std::atan2(y, x);
        if (angle < 0)
            angle += 2*3.14159265358979;
        const double arc = angle > START && angle < END
                               ? std::abs(std::hypot(x, y) - RADIUS)
                               : std::min(std::hypot(x - RADIUS*std::cos(START), y - RADIUS*std::sin(START)),
                                          std::hypot(x - RADIUS*std::cos(END), y - RADIUS*std::sin(END)));
        // The head: a triangle at the end of the arc. u is along the arrow, and v to its side
        const double u = -(x - RADIUS*std::cos(END))*std::sin(END) + (y - RADIUS*std::sin(END))*std::cos(END);
        const double v = std::abs((x - RADIUS*std::cos(END))*std::cos(END) + (y - RADIUS*std::sin(END))*std::sin(END));
        constexpr double LENGTH = 3.8, SIDE = 2.7;
        const double head = std::max(-u, (u*SIDE + v*LENGTH - LENGTH*SIDE)/std::hypot(LENGTH, SIDE));
        return std::min(arc - HALF_WIDTH, head);
    };
    auto shape = [&](double x, double y) {
        x -= 12;
        y -= 12;
        return std::min({arrow(x, y), arrow(-x, -y), std::hypot(x, y) - 1.25});
    };
    return cursor_image(size, shape, [](double, double) { return 1.0; });
}

/**
 * @brief A magnifier. Its center is that of the image. See cursor_image().
 */
inline std::vector<unsigned char> magnifier_image(const int& size)
{
    auto shape = [](double x, double y) {
        x -= 12;
        y -= 12;
        const double lens = std::abs(std::hypot(x, y) - 5.6) - 1;
        // The handle, down to the right
        const double t = std::clamp((x + y - 9.4)/(2*2.8), 0.0, 1.0);
        const double handle = std::hypot(x - 4.7 - 2.8*t, y - 4.7 - 2.8*t) - 1.4;
        const double plus = std::min(std::max(std::abs(x) - 2.7, std::abs(y) - 1), std::max(std::abs(x) - 1, std::abs(y) - 2.7));
        return std::min({lens, handle, plus});
    };
    return cursor_image(size, shape, [](double, double) { return 1.0; });
}

}  // namespace mujoco_stage
