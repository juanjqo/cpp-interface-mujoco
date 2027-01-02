/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the images of the Library panel of the GUI.

#pragma once
#include <condition_variable>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

struct GLFWwindow;

namespace mujoco_stage
{

struct RobotDescription;

/**
 * @brief The image of an object of the library.
 */
struct Thumbnail
{
    static constexpr int WIDTH = 256, HEIGHT = 192;

    std::string object;              // one of SceneBuilder::get_asset_names(), or the absolute path of a model, or that of set_robot()
    std::vector<unsigned char> rgb;  // rows from top to bottom. Empty if it could not be rendered
    // The box around it, in meters, from its origin. Zero for an infinite floor, or if it was not loaded
    double low[3] = {0, 0, 0}, high[3] = {0, 0, 0};
};

/**
 * @brief What the panel says about a model that is in a file, or a robot of the program.
 */
struct ModelDetails
{
    std::string file;
    std::string error;  // why it cannot be added (empty: it can)
    double low[3] = {0, 0, 0}, high[3] = {0, 0, 0};  // the box around it, from its origin
    int bodies = 0, dof = 0, actuators = 0;
};

/**
 * @brief The ThumbnailRenderer class renders the images of the objects of the library, one after the other, in its own thread
 *        and OpenGL context (a hidden window). Neither the simulation nor the window wait for them.
 *
 * A picture next to a model (go2.png for go2.xml) is used if there is one. Those on a blue background in MuJoCo Menagerie
 * are kept as a fallback if the model cannot be rendered.
 */
class ThumbnailRenderer
{
public:
    ThumbnailRenderer();   // main thread (it creates a window). Throws std::runtime_error if it cannot
    ~ThumbnailRenderer();  // main thread. It waits for the image that is being rendered
    ThumbnailRenderer(const ThumbnailRenderer&) = delete;
    ThumbnailRenderer& operator=(const ThumbnailRenderer&) = delete;

    // Any thread
    void set_studio(const bool& studio);  // request the pictures again when their background changes
    void set_robot(const std::string& object, const std::shared_ptr<const RobotDescription>& robot);  // before its requests
    void request(const std::string& object);        // only the first time has an effect
    void request_details(const std::string& file);  // the same. They are found before the images that are waiting
    void forget(const std::string& folder);         // its files can be requested again, since they may have changed
    std::vector<Thumbnail> take_finished();         // those since the last call
    std::vector<ModelDetails> take_details();

private:
    GLFWwindow* window_ = nullptr;
    std::mutex mutex_;  // of the members below. No other lock is taken while holding it
    std::condition_variable wake_up_;
    std::map<std::string, std::shared_ptr<const RobotDescription>> robots_;
    std::set<std::string> requested_, requested_details_;
    std::deque<std::string> pending_, pending_details_;
    std::vector<Thumbnail> finished_;
    std::vector<ModelDetails> finished_details_;
    bool studio_ = true, stop_ = false;
    std::thread thread_;

    void _run();
};

}  // namespace mujoco_stage
