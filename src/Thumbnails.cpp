/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "Thumbnails.h"
#include "Messages.h"
#include "Preview.h"
#include "Recording.h"
#include <mujoco_stage/SceneBuilder.h>
#include "GLFW/glfw3.h"
#include "mujoco/mujoco.h"
#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <utility>

namespace mujoco_stage
{

namespace
{
constexpr int SAMPLES = 2;  // the image is rendered larger, and each pixel is the mean of SAMPLES x SAMPLES
constexpr int MAX_GEOMS = 2000;

/**
 * @brief box_of_what_is_drawn finds the box around the geometries that are seen, without the planes. False if there are none.
 */
bool box_of_what_is_drawn(const mjModel* m, const mjData* d, const mjvOption& option, mjtNum low[3], mjtNum high[3])
{
    bool found = false;
    auto add = [&](const int& k, const mjtNum& from, const mjtNum& to) {
        low[k] = found ? std::min(low[k], from) : from;
        high[k] = found ? std::max(high[k], to) : to;
    };
    for (int g = 0; g < m->ngeom; g++)
    {
        if (m->geom_type[g] == mjGEOM_PLANE || !option.geomgroup[std::clamp(m->geom_group[g], 0, mjNGROUP - 1)])
            continue;
        const mjtNum *x = d->geom_xpos + 3 * g, *r = d->geom_xmat + 9 * g;
        if (m->geom_type[g] == mjGEOM_MESH)
        {
            // Its vertices: MuJoCo turns the frame of a mesh to its principal axes, where the box around it can be much larger
            const int mesh = m->geom_dataid[g];
            const float* vertex = m->mesh_vert + 3 * m->mesh_vertadr[mesh];
            for (int i = 0; i < m->mesh_vertnum[mesh]; i++, vertex += 3)
            {
                for (int k = 0; k < 3; k++)
                {
                    const mjtNum p = x[k] + r[3 * k] * vertex[0] + r[3 * k + 1] * vertex[1] + r[3 * k + 2] * vertex[2];
                    add(k, p, p);
                }
                found = true;
            }
            continue;
        }
        const mjtNum* box = m->geom_aabb + 6 * g;
        for (int k = 0; k < 3; k++)
        {
            const mjtNum center = x[k] + mju_dot3(r + 3 * k, box);
            const mjtNum half = std::abs(r[3 * k]) * box[3] + std::abs(r[3 * k + 1]) * box[4] + std::abs(r[3 * k + 2]) * box[5];
            add(k, center - half, center + half);
        }
        found = true;
    }
    return found;
}

/**
 * @brief place_camera chooses the view of an object: from its front (the objects look along x or -y) and slightly from above, or
 *        from the inside for an environment, as when it is added in the GUI.
 */
void place_camera(const mjModel* m, const std::string& asset, const bool& has_box, const mjtNum low[3], const mjtNum high[3],
                  mjvCamera& camera)
{
    camera.type = mjCAMERA_FREE;
    camera.azimuth = 133;
    if (asset.rfind("environment_", 0) == 0)
    {
        double size = 3;  // the shortest half side of its floor
        for (int g = 0; g < m->ngeom; g++)
            if (m->geom_type[g] == mjGEOM_PLANE)
                size = std::min(m->geom_size[3 * g], m->geom_size[3 * g + 1]);
        camera.elevation = -10;
        camera.distance = 0.87 * size;
        camera.lookat[0] = camera.lookat[1] = 0;
        camera.lookat[2] = 1;
        return;
    }
    if (!has_box)  // a floor
    {
        mju_zero3(camera.lookat);
        camera.elevation = -35;
        camera.distance = 2.5;
        return;
    }
    mjtNum diagonal[3];
    mju_sub3(diagonal, high, low);
    for (int k = 0; k < 3; k++)
        camera.lookat[k] = (low[k] + high[k]) / 2;
    camera.elevation = -25;  // the horizon is not seen
    camera.distance = 1.05 * 0.5 * mju_norm3(diagonal) / std::sin(0.5 * m->vis.global.fovy * mjPI / 180);
}

/**
 * @brief render renders an object alone. The OpenGL context must be current.
 */
void render(const std::string& asset, Thumbnail& result)
{
    SceneBuilder scene("thumbnail");
    scene.add_asset("object", asset);
    CompiledModel compiled;
    compile_model(scene.build(), compiled);
    mjModel* m = compiled.model;
    const std::unique_ptr<mjData, decltype(&mj_deleteData)> d(mj_makeData(m), mj_deleteData);
    if (!d)
        throw std::runtime_error("There is no memory for its data.");
    mj_forward(m, d.get());

    mjvOption option;
    mjv_defaultOption(&option);
    mjvCamera camera;
    mjv_defaultCamera(&camera);
    mjtNum low[3] = {0, 0, 0}, high[3] = {0, 0, 0};
    const bool has_box = box_of_what_is_drawn(m, d.get(), option, low, high);
    for (int k = 0; k < 3; k++)
        result.size[k] = high[k] - low[k];
    place_camera(m, asset, has_box, low, high, camera);

    const int width = SAMPLES * Thumbnail::WIDTH, height = SAMPLES * Thumbnail::HEIGHT;
    m->vis.global.offwidth = width;
    m->vis.global.offheight = height;
    mjvScene drawn;
    mjv_defaultScene(&drawn);
    mjv_makeScene(m, &drawn, MAX_GEOMS);
    mjrContext gpu;
    mjr_defaultContext(&gpu);
    mjr_makeContext(m, &gpu, mjFONTSCALE_100);
    PreviewEnvironment preview;  // its light, its background and its floor
    preview.make_textures(gpu);
    preview.update(m);

    mjv_updateScene(m, d.get(), &option, nullptr, &camera, mjCAT_ALL, &drawn);
    preview.draw(m, drawn, gpu, true, true, false);
    const mjrRect viewport = {0, 0, width, height};
    std::vector<unsigned char> pixels(3 * static_cast<std::size_t>(width) * height);
    mjr_setBuffer(mjFB_OFFSCREEN, &gpu);
    mjr_render(viewport, &drawn, &gpu);
    mjr_readPixels(pixels.data(), nullptr, viewport, &gpu);
    mjr_freeContext(&gpu);
    mjv_freeScene(&drawn);

    // The rows of OpenGL go from bottom to top
    result.rgb.resize(3 * static_cast<std::size_t>(Thumbnail::WIDTH) * Thumbnail::HEIGHT);
    for (int row = 0; row < Thumbnail::HEIGHT; row++)
        for (int column = 0; column < Thumbnail::WIDTH; column++)
            for (int c = 0; c < 3; c++)
            {
                int sum = 0;
                for (int i = 0; i < SAMPLES; i++)
                    for (int j = 0; j < SAMPLES; j++)
                        sum += pixels[3 * (static_cast<std::size_t>(width) * (height - 1 - SAMPLES * row - i)
                                           + SAMPLES * column + j) + c];
                result.rgb[3 * (static_cast<std::size_t>(Thumbnail::WIDTH) * row + column) + c] =
                    static_cast<unsigned char>(sum / (SAMPLES * SAMPLES));
            }
}
}  // namespace

ThumbnailRenderer::ThumbnailRenderer()
{
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    window_ = glfwCreateWindow(64, 64, "Simulator thumbnails", nullptr, nullptr);
    glfwDefaultWindowHints();
    if (!window_)
        throw std::runtime_error("Failed to create the OpenGL context of the thumbnails (a hidden GLFW window).");
    thread_ = std::thread([this]() { _run(); });
}

ThumbnailRenderer::~ThumbnailRenderer()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    wake_up_.notify_one();
    thread_.join();
    glfwDestroyWindow(window_);
}

void ThumbnailRenderer::request(const std::string& asset)
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!requested_.insert(asset).second)
            return;
        pending_.push_back(asset);
    }
    wake_up_.notify_one();
}

std::vector<Thumbnail> ThumbnailRenderer::take_finished()
{
    std::lock_guard<std::mutex> lock(mutex_);
    return std::exchange(finished_, {});
}

void ThumbnailRenderer::_run()
{
    glfwMakeContextCurrent(window_);
    MessageLog messages;  // the warnings about the objects alone are not of the simulation
    const MessageScope scope(messages);
    while (true)
    {
        Thumbnail thumbnail;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            wake_up_.wait(lock, [this]() { return stop_ || !pending_.empty(); });
            if (stop_)
                break;
            thumbnail.asset = pending_.front();
            pending_.pop_front();
        }
        try
        {
            render(thumbnail.asset, thumbnail);
        }
        catch (const std::exception& e)
        {
            thumbnail.rgb.clear();
            report_warning("The image of \"" + thumbnail.asset + "\" was not rendered: " + e.what());
        }
        std::lock_guard<std::mutex> lock(mutex_);
        finished_.push_back(std::move(thumbnail));
    }
    glfwMakeContextCurrent(nullptr);
}

}  // namespace mujoco_stage
