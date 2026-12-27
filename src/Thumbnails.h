/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the images of the Library panel of the GUI.

#pragma once
#include <condition_variable>
#include <deque>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

struct GLFWwindow;

namespace mujoco_stage
{

/**
 * @brief The image of an object of the library (SceneBuilder::get_asset_names()), and what the panel says about it.
 */
struct Thumbnail
{
    static constexpr int WIDTH = 256, HEIGHT = 192;

    std::string asset;
    std::vector<unsigned char> rgb;  // rows from top to bottom. Empty if it could not be rendered
    double size[3] = {0, 0, 0};      // of the box around it, in meters. Zero for an infinite floor
};

/**
 * @brief The ThumbnailRenderer class renders the images of the objects of the library, one after the other, in its own thread
 *        and OpenGL context (a hidden window). Neither the simulation nor the window wait for them.
 */
class ThumbnailRenderer
{
public:
    ThumbnailRenderer();   // main thread (it creates a window). Throws std::runtime_error if it cannot
    ~ThumbnailRenderer();  // main thread. It waits for the image that is being rendered
    ThumbnailRenderer(const ThumbnailRenderer&) = delete;
    ThumbnailRenderer& operator=(const ThumbnailRenderer&) = delete;

    // Any thread
    void request(const std::string& asset);  // only the first time has an effect
    std::vector<Thumbnail> take_finished();  // those since the last call

private:
    GLFWwindow* window_ = nullptr;
    std::mutex mutex_;  // of the members below. No other lock is taken while holding it
    std::condition_variable wake_up_;
    std::set<std::string> requested_;
    std::deque<std::string> pending_;
    std::vector<Thumbnail> finished_;
    bool stop_ = false;
    std::thread thread_;

    void _run();
};

}  // namespace mujoco_stage
