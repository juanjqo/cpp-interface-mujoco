/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the images rendered with Filament (set_image_renderer()).

#pragma once
#include "BodyLayers.h"
#include "mujoco/mujoco.h"
#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace mujoco_stage
{

#ifdef MUJOCO_STAGE_HAS_FILAMENT

/**
 * @brief FilamentRenderer renders images of a model with Filament, the physically based renderer of MuJoCo.
 *
 * Filament must always be used from the same thread, and has its own graphics context (Vulkan, or OpenGL on macOS), independent of
 * the OpenGL ones of the viewer and the cameras: this class has a thread for it, which renders the shots that
 * the other threads take. A shot is a copy of the state (a few microseconds with the physics lock), so neither
 * the physics nor the viewer wait for the images.
 */
class FilamentRenderer
{
public:
    // A line in the world, with a width in pixels (the trajectories)
    struct Line
    {
        std::vector<float> points;  // x, y, z of each point
        std::array<float, 4> rgba;
        float width;
        bool on_top = false;  // the geometries do not hide it
    };

    // What an image shows. The caller changes the members between take_shot() and render()
    struct Shot
    {
        int width = 0;
        int height = 0;
        mjrCamera camera;            // set by take_shot()
        mjvOption options;           // set by take_shot()
        std::vector<mjvGeom> geoms;  // more geometries, without light nor shadows (e.g., reference frames)
        std::vector<Line> lines;
        bool wireframe = false;
        bool shadows = true;
        bool reflections = true;
        bool skybox = true;
        bool haze = true;            // over the horizon of the infinite planes, if there is a skybox
        HiddenBodies hidden;         // the bodies that are not drawn
        std::vector<char> hidden_sites;  // the same with the sites that are hidden on their own, by their ids
        bool own_decorations = true;  // the joints, contacts, frames...: otherwise, they are in geoms
        mjvPerturb perturb;          // what the mouse drags, set to none by take_shot()
        mjtObj selected_type = mjOBJ_UNKNOWN;  // of the object with an outline, if any
        int selected_id = -1;
        bool selected_children = false;  // outline the descendants too when the body is collapsed in Scene
        bool bottom_up = false;      // the order of the rows of the image

        ~Shot();
        Shot(const Shot&) = delete;
        Shot& operator=(const Shot&) = delete;

    private:
        friend class FilamentRenderer;
        Shot() = default;
        mjData* data_ = nullptr;
        mjvCamera model_camera_;  // the camera, as MuJoCo's scene takes it
        std::uint64_t model_count_ = 0;
    };

    // The image (RGB), or an empty one if it was not rendered (the renderer stopped). It is called once, in the
    // thread of the renderer
    using Callback = std::function<void(std::vector<unsigned char>&& rgb)>;

    // On macOS, Filament needs the main thread (its run loop) when it starts, and to render images larger than the
    // screens: the main thread calls serve_main_thread() while it waits for them, or they would wait for each other
#ifdef __APPLE__
    static constexpr bool needs_main_thread = true;
#else
    static constexpr bool needs_main_thread = false;
#endif
    static void serve_main_thread();

    /**
     * @brief unavailable_reason returns why Filament cannot be used in this computer, or an empty string.
     */
    static std::string unavailable_reason();

    /**
     * @param m The model of the simulator, which can replace it while the renderer is stopped. The pointer must
     *        outlive the renderer.
     */
    explicit FilamentRenderer(mjModel* const& m) : m_(m) {}
    ~FilamentRenderer() { stop(); }
    FilamentRenderer(const FilamentRenderer&) = delete;
    FilamentRenderer& operator=(const FilamentRenderer&) = delete;

    /**
     * @brief start creates the context and the scene of the model, and waits for them (some tenths of a second).
     *        It does nothing if it is started. Main thread.
     * @throws std::runtime_error If Filament cannot be used
     */
    void start();

    /**
     * @brief stop discards the shots that wait, and frees the scene. It must be stopped while the model changes, and
     *        start() continues. Main thread.
     */
    void stop();

    /**
     * @brief take_shot copies the state for an image. The caller holds the physics lock. Any thread.
     * @return nullptr if the renderer is stopped.
     */
    std::unique_ptr<Shot> take_shot(const mjData* d, const mjvOption& options, const mjvCamera& camera);

    /**
     * @brief render renders a shot later, and gives the image to the callback. Any thread, without locks that the
     *        callback needs.
     */
    void render(std::unique_ptr<Shot> shot, Callback callback);

    /**
     * @brief render_now renders a shot and returns its image, which is empty if the renderer stopped.
     */
    std::vector<unsigned char> render_now(std::unique_ptr<Shot> shot);

private:
    struct Job
    {
        std::unique_ptr<Shot> shot;
        Callback callback;
    };
    class Scene;  // the objects of Filament, only used in the thread

    mjModel* const& m_;
    std::mutex mutex_;  // protects these members
    std::condition_variable condition_;
    std::deque<Job> jobs_;
    std::vector<mjData*> free_data_;  // of the shots already rendered, to be used again
    std::uint64_t model_count_ = 0;   // of the times it was started: a shot is only valid until it stops
    bool running_ = false;
    std::thread thread_;
    std::atomic<bool> finished_{false};  // the thread

    void _run(const std::function<void(const std::string& error)>& started);
};

#else

// Without Filament in the build, set_image_renderer() never creates one
class FilamentRenderer
{
public:
    static std::string unavailable_reason()
    {
        return "the library was built without it (use the option MUJOCO_STAGE_BUILD_FILAMENT of CMake, on Linux or macOS)";
    }
    static constexpr bool needs_main_thread = false;
    static void serve_main_thread() {}
    void start() {}
    void stop() {}
};

#endif

}  // namespace mujoco_stage
