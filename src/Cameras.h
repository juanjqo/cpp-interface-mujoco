/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the camera renderer of Simulator.

#pragma once
#include <mujoco_stage/Simulator.h>
#include "Particles.h"
#include "Filament.h"
#include "mujoco/mujoco.h"
#include <marinholab/sas/core/sas_thread_manager.hpp>
#include <array>
#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

struct GLFWwindow;

namespace mujoco_stage
{

/**
 * @brief Renders the cameras of a model offscreen, each at its own rate, in a camera thread with
 *        its own OpenGL context: a hidden GLFW window in WINDOW mode (next to the context of the
 *        viewer), or EGL in HEADLESS mode (no display needed).
 *
 * The thread holds the physics lock only to copy the state into the scene of a camera (a few
 * microseconds); it renders and reads the pixels back without it, so it never delays the physics.
 *
 * A camera is rendered for the program (start_camera()), for a window of the GUI (show_in_window()), or for
 * both: they share the images, rendered with the settings of the program.
 *
 * With set_filament(), the colors of some cameras, or of all, are rendered with Filament. The depth is always rendered with OpenGL.
 *
 * The context and the GPU resources are created in the calling (main) thread, so that errors are
 * reported at once; the thread is stopped while they change (start_camera(), stop_camera(), and
 * around a recompilation of the model), as the viewer is.
 */
class CameraRenderer
{
public:
    using CameraImage = Simulator::CameraImage;
    using CAMERA_QUALITY = Simulator::CAMERA_QUALITY;

    /**
     * @param window_mode True in WINDOW mode (GLFW is initialized): the context is a hidden window.
     * @param m, d The model and data of the simulator, which can replace them while the cameras are paused. Both
     *        pointers must outlive the renderer.
     * @param physics_mutex The lock of d (and of the mutable parts of m).
     * @param particles The smoke and the sparks, that the images have (but not those of Filament).
     */
    CameraRenderer(const bool& window_mode, mjModel* const& m, mjData* const& d, std::mutex& physics_mutex,
                   Particles& particles);
    ~CameraRenderer();  // main thread
    CameraRenderer(const CameraRenderer&) = delete;
    CameraRenderer& operator=(const CameraRenderer&) = delete;

    // Main thread
    void start_camera(const std::string& name, const double& rate_hz, const bool& with_depth,
                      const CAMERA_QUALITY& quality);
    void stop_camera(const std::string& name);
    // Renders the cameras of the windows of the GUI (true: with depth), and stops the others that the program
    // did not start
    struct Window
    {
        bool with_depth = false;
        int width = 0, height = 0;  // of the images (0: those of the camera), if the program did not start it
        bool operator==(const Window&) const = default;
    };
    void show_in_windows(const std::map<std::string, Window>& windows, const CAMERA_QUALITY& quality);

    // Renders the colors with Filament, or with OpenGL (nullptr). The renderer must outlive this one
    void set_filament(FilamentRenderer* filament, const bool& all, const std::map<std::string, Simulator::RENDERER>& others = {});
    bool is_started(const std::string& name) const;  // by the program

    // The size of the images of a camera of the model
    static void resolution(const mjModel* m, const int& id, int& width, int& height);

    // Any thread
    // How the pixels of an image were projected
    struct Lens
    {
        std::array<double, 3> position{}, right{}, up{}, forward{};  // of the camera in the world, when the image was taken
        double left = 0, right_side = 0, bottom = 0, top = 0;        // of the image, at the distance near
        double near_distance = 1;
        double horizon = 1;  // the sky and the haze are farther than this, horizontally or vertically
        bool orthographic = false;
    };
    CameraImage get_image(const std::string& name, Lens* lens = nullptr) const;  // of a camera started by the program
    // The latest image for a window, if its count is not the given one. False without a new image.
    bool get_window_image(const std::string& name, const std::uint64_t& count, CameraImage& image) const;

    // Around a recompilation of the model (edit_scene()), main thread: pause() stops the thread;
    // model_changed() updates the cameras (by name: a camera that no longer exists is stopped), and
    // the GPU resources if the meshes, textures, ... changed, and restarts the thread
    void pause();
    void model_changed(const bool& gpu_resources_changed);

private:
    // What the program or a window asks of a camera
    struct Settings
    {
        double rate_hz = 30;
        bool with_depth = false;
        CAMERA_QUALITY quality = CAMERA_QUALITY::FULL;
        int width = 0, height = 0;  // 0: those of the camera
        bool operator==(const Settings&) const = default;
    };
    struct Camera
    {
        Settings settings;
        int id = -1;
        int width = 0;
        int height = 0;
        std::chrono::steady_clock::duration period{};
        mjvScene scene;
        mjvCamera camera;
        std::chrono::steady_clock::time_point next;
        std::vector<unsigned char> rgb;  // as read from OpenGL (rows from bottom to top)
        std::vector<float> depth;
    };

    const bool window_mode_;
    mjModel* const& m_;
    mjData* const& d_;  // the data are not const: mjv_updateScene() takes it so
    std::mutex& physics_mutex_;
    Particles& particles_;
    ParticlePainter particle_painter_;
    // Changed only while the thread is stopped
    FilamentRenderer* filament_ = nullptr;
    bool all_with_filament_ = false;
    std::map<std::string, Simulator::RENDERER> renderers_;  // of the cameras that have their own
    mjvOption option_;  // what the cameras show: the visual geometries, no sites, frames or labels

    // OpenGL context: a hidden GLFW window, or EGL (opaque handles, see Cameras.cpp)
    GLFWwindow* hidden_window_ = nullptr;
    void* egl_display_ = nullptr;
    void* egl_context_ = nullptr;
    void* egl_surface_ = nullptr;
    bool context_created_ = false;
    bool paused_ = false;  // between pause() and model_changed()
    mjrContext gpu_;
    bool gpu_created_ = false;

    std::map<std::string, Camera> cameras_;  // changed only while the thread is stopped

    // Who uses each camera, and its latest image
    std::map<std::string, Settings> program_cameras_;  // start_camera()
    std::map<std::string, Settings> window_cameras_;   // show_in_windows()
    std::map<std::string, CameraImage> images_;
    std::map<std::string, Lens> lenses_;  // of the images
    mutable std::mutex images_mutex_;     // of the four maps

    // Camera thread
    std::unique_ptr<marinholab::sas::core::ThreadManager> thread_;
    std::atomic<bool> release_requested_{false};
    std::atomic<bool> released_{false};
    bool thread_has_context_ = false;  // only used by the thread

    void _create_context();
    void _destroy_context();
    bool _make_current() const;
    void _release_current() const;
    bool _context_is_lost() const;
    // Runs f with the context current in the calling (main) thread, and restores the context that
    // was current before (e.g., that of the window, while edit_scene() rebuilds the viewer)
    template<typename F>
    void _with_context(F&& f);
    void _make_gpu_resources(const bool& rebuild);
    void _make_scene(Camera& camera);
    void _update_camera(const std::string& name);

    void _start_thread();
    void _stop_thread();
    void _tick();
    void _render(const std::string& name, Camera& camera);
};

}
