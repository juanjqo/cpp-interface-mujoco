/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "Cameras.h"
#include "ContextUse.h"
#include "Messages.h"
#include "GLFW/glfw3.h"
#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <set>
#include <stdexcept>
#include <thread>
#ifdef MUJOCO_STAGE_HAS_EGL
#include <EGL/egl.h>
#include <EGL/eglext.h>
#endif

namespace mujoco_stage
{

using steady_clock = std::chrono::steady_clock;
using ThreadManager = marinholab::sas::core::ThreadManager;

namespace
{
// The camera thread ticks every 2 ms; each camera renders when it is due, at its own rate
constexpr double tick_period = 0.002;
constexpr double max_rate_hz = 1.0 / tick_period;
constexpr int max_scene_geoms = 10000;
}

CameraRenderer::CameraRenderer(const bool& window_mode, mjModel* const& m, mjData* const& d, std::mutex& physics_mutex,
                               Particles& particles)
    : window_mode_(window_mode), m_(m), d_(d), physics_mutex_(physics_mutex), particles_(particles)
{
    mjv_defaultOption(&option_);
    std::fill(option_.sitegroup, option_.sitegroup + mjNGROUP, 0);  // no sites (e.g., sensors)
    mjr_defaultContext(&gpu_);
}

CameraRenderer::~CameraRenderer()
{
    _stop_thread();
    for (auto& [name, camera] : cameras_)
        mjv_freeScene(&camera.scene);
    if (gpu_created_ && !_context_is_lost())
        _with_context([&]() {
            mjr_freeContext(&gpu_);
            particle_painter_.free_textures();
        });
    _destroy_context();
}

//--------------------------------------------------------------------------------------------------
// OpenGL context
//--------------------------------------------------------------------------------------------------

void CameraRenderer::_create_context()
{
    if (context_created_)
        return;
    if (window_mode_)
    {
        // GLFW creates windows in the main thread; the camera thread makes its context current
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
        hidden_window_ = glfwCreateWindow(64, 64, "Simulator cameras", nullptr, nullptr);
        glfwDefaultWindowHints();
        if (!hidden_window_)
            throw std::runtime_error("Failed to create the OpenGL context of the cameras (a hidden GLFW window).");
        protect_context(hidden_window_);
        context_created_ = true;
        return;
    }
#ifdef MUJOCO_STAGE_HAS_EGL
    // Candidate displays: the GPUs (EGL device platform, independent of any display server), then
    // Mesa's surfaceless platform (e.g., software rendering), then the default display. With
    // LIBGL_ALWAYS_SOFTWARE (Mesa's request for software rendering), only Mesa's software device:
    // Mesa refuses, or fails on, the hardware devices then.
    const char* software = std::getenv("LIBGL_ALWAYS_SOFTWARE");
    const bool software_only = software && std::strcmp(software, "0") != 0 && std::strcmp(software, "false") != 0;
    std::vector<EGLDisplay> displays;
    auto query_devices = reinterpret_cast<PFNEGLQUERYDEVICESEXTPROC>(eglGetProcAddress("eglQueryDevicesEXT"));
    auto device_string = reinterpret_cast<PFNEGLQUERYDEVICESTRINGEXTPROC>(eglGetProcAddress("eglQueryDeviceStringEXT"));
    auto platform_display = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(eglGetProcAddress("eglGetPlatformDisplayEXT"));
    EGLDeviceEXT devices[16];
    EGLint ndevices = 0;
    if (query_devices && platform_display && query_devices(16, devices, &ndevices))
        for (int i = 0; i < ndevices; i++)
        {
            const char* extensions = device_string ? device_string(devices[i], EGL_EXTENSIONS) : nullptr;
            const bool is_software = extensions && std::strstr(extensions, "EGL_MESA_device_software");
            if (!software_only || is_software)
                displays.push_back(platform_display(EGL_PLATFORM_DEVICE_EXT, devices[i], nullptr));
        }
#ifdef EGL_PLATFORM_SURFACELESS_MESA
    if (platform_display)
        displays.push_back(platform_display(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, nullptr));
#endif
    displays.push_back(eglGetDisplay(EGL_DEFAULT_DISPLAY));

    const EGLint config_attributes[] = {
        EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_ALPHA_SIZE, 8,
        EGL_DEPTH_SIZE, 24, EGL_STENCIL_SIZE, 8, EGL_COLOR_BUFFER_TYPE, EGL_RGB_BUFFER,
        EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT, EGL_NONE};
    for (EGLDisplay display : displays)
    {
        EGLint major, minor, nconfigs = 0;
        EGLConfig config;
        if (display == EGL_NO_DISPLAY || !eglInitialize(display, &major, &minor)
            || !eglChooseConfig(display, config_attributes, &config, 1, &nconfigs) || nconfigs < 1
            || !eglBindAPI(EGL_OPENGL_API))
            continue;
        EGLContext context = eglCreateContext(display, config, EGL_NO_CONTEXT, nullptr);
        if (context == EGL_NO_CONTEXT)
            continue;
        // Without a surface (MuJoCo renders to its offscreen buffer), or else with a 1x1 one
        EGLSurface surface = EGL_NO_SURFACE;
        if (!eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, context))
        {
            const EGLint pbuffer_attributes[] = {EGL_WIDTH, 1, EGL_HEIGHT, 1, EGL_NONE};
            surface = eglCreatePbufferSurface(display, config, pbuffer_attributes);
            if (surface == EGL_NO_SURFACE || !eglMakeCurrent(display, surface, surface, context))
            {
                if (surface != EGL_NO_SURFACE)
                    eglDestroySurface(display, surface);
                eglDestroyContext(display, context);
                continue;
            }
        }
        eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        egl_display_ = display;
        egl_context_ = context;
        egl_surface_ = surface;
        context_created_ = true;
        return;
    }
    throw std::runtime_error("Failed to create the OpenGL context of the cameras with EGL: no display (GPU "
                             "device, or Mesa) gave a working OpenGL context.");
#else
    throw std::runtime_error("Cameras in HEADLESS mode need EGL, which was not found when the library was "
                             "built. Use WINDOW mode, or install EGL (e.g., libegl-dev) and build it again.");
#endif
}

void CameraRenderer::_destroy_context()
{
    if (!context_created_)
        return;
    if (hidden_window_)
    {
        forget_context(hidden_window_);
        glfwDestroyWindow(hidden_window_);
    }
    hidden_window_ = nullptr;
#ifdef MUJOCO_STAGE_HAS_EGL
    // The display is not terminated: EGL displays are shared by the whole process
    if (egl_context_)
    {
        if (egl_surface_)
            eglDestroySurface(static_cast<EGLDisplay>(egl_display_), static_cast<EGLSurface>(egl_surface_));
        eglDestroyContext(static_cast<EGLDisplay>(egl_display_), static_cast<EGLContext>(egl_context_));
    }
#endif
    egl_display_ = egl_context_ = egl_surface_ = nullptr;
    context_created_ = false;
}

bool CameraRenderer::_make_current() const
{
    if (hidden_window_)
    {
        glfwMakeContextCurrent(hidden_window_);
        return true;
    }
#ifdef MUJOCO_STAGE_HAS_EGL
    const auto surface = egl_surface_ ? static_cast<EGLSurface>(egl_surface_) : EGL_NO_SURFACE;
    return eglMakeCurrent(static_cast<EGLDisplay>(egl_display_), surface, surface, static_cast<EGLContext>(egl_context_));
#else
    return false;
#endif
}

void CameraRenderer::_release_current() const
{
    if (hidden_window_)
    {
        glfwMakeContextCurrent(nullptr);
        return;
    }
#ifdef MUJOCO_STAGE_HAS_EGL
    eglMakeCurrent(static_cast<EGLDisplay>(egl_display_), EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
#endif
}

/**
 * @brief _context_is_lost checks if the context of EGL stopped working, with its GPU resources. Not in the camera thread.
 *
 * Without a display, the driver of NVIDIA invalidates it (EGL_BAD_CONTEXT) when Filament, in this or in another simulator,
 * destroys the last Vulkan instance of the program, e.g., to load another model.
 */
bool CameraRenderer::_context_is_lost() const
{
    if (!context_created_ || hidden_window_)
        return false;
    if (!_make_current())
        return true;
    _release_current();
    return false;
}

template<typename F>
void CameraRenderer::_with_context(F&& f)
{
    if (hidden_window_)
    {
        GLFWwindow* previous = glfwGetCurrentContext();
        glfwMakeContextCurrent(hidden_window_);
        f();
        glfwMakeContextCurrent(previous);
        return;
    }
#ifdef MUJOCO_STAGE_HAS_EGL
    _make_current();
    f();
    _release_current();
#endif
}

/**
 * @brief _make_gpu_resources makes MuJoCo's GPU resources of the cameras (meshes, textures, ...),
 *        or remakes them (rebuild), with an offscreen buffer as large as the largest camera.
 *        If the context is lost, it also makes another one.
 */
void CameraRenderer::_make_gpu_resources(const bool& rebuild)
{
    if (_context_is_lost())
    {
        mjr_defaultContext(&gpu_);  // its resources were lost with it
        particle_painter_.forget_textures();
        gpu_created_ = false;
        _destroy_context();
        _create_context();
    }
    int width = 0, height = 0;
    for (const auto& [name, camera] : cameras_)
    {
        width = std::max(width, camera.width);
        height = std::max(height, camera.height);
    }
    _with_context([&]() {
        if (rebuild && gpu_created_)
        {
            mjr_freeContext(&gpu_);
            mjr_defaultContext(&gpu_);
            gpu_created_ = false;
        }
        if (!gpu_created_)
        {
            mjr_makeContext(m_, &gpu_, mjFONTSCALE_50);
            gpu_created_ = true;
        }
        if (gpu_.offWidth < width || gpu_.offHeight < height)
            mjr_resizeOffscreen(std::max(width, gpu_.offWidth), std::max(height, gpu_.offHeight), &gpu_);
    });
}

void CameraRenderer::_make_scene(Camera& camera)
{
    mjv_defaultScene(&camera.scene);
    mjv_makeScene(m_, &camera.scene, max_scene_geoms);
    if (camera.settings.quality == CAMERA_QUALITY::FAST)
    {
        camera.scene.flags[mjRND_SHADOW] = 0;
        camera.scene.flags[mjRND_REFLECTION] = 0;
        camera.scene.flags[mjRND_SKYBOX] = 0;
    }
    mjv_defaultCamera(&camera.camera);
    camera.camera.type = mjCAMERA_FIXED;
    camera.camera.fixedcamid = camera.id;
}

//--------------------------------------------------------------------------------------------------
// Cameras
//--------------------------------------------------------------------------------------------------

void CameraRenderer::resolution(const mjModel* m, const int& id, int& width, int& height)
{
    width = m->cam_resolution[2*id];
    height = m->cam_resolution[2*id + 1];
    if (width <= 1 && height <= 1)  // MuJoCo's default resolution: no resolution given
    {
        width = 640;
        height = 480;
    }
}

/**
 * @brief _update_camera starts, changes or stops a camera, as the program and the windows ask. The program
 *        chooses the settings of a camera that both use, and the depth is read if one of them needs it.
 */
void CameraRenderer::_update_camera(const std::string& name)
{
    const auto program = program_cameras_.find(name);  // only the main thread changes these maps
    const auto window = window_cameras_.find(name);
    const bool for_program = program != program_cameras_.end();
    const bool for_window = window != window_cameras_.end();
    auto it = cameras_.find(name);
    if (!for_program && !for_window)
    {
        if (it == cameras_.end())
            return;
        _stop_thread();
        mjv_freeScene(&it->second.scene);
        cameras_.erase(it);
        {
            std::lock_guard<std::mutex> lock(images_mutex_);
            images_.erase(name);
        }
        _start_thread();  // if there are other cameras
        return;
    }

    Settings settings = for_program ? program->second : window->second;
    if (for_window && window->second.with_depth)
        settings.with_depth = true;
    if (it != cameras_.end() && it->second.settings == settings)
        return;

    _stop_thread();
    if (it != cameras_.end())
        mjv_freeScene(&it->second.scene);
    Camera& camera = cameras_[name];
    const int id = mj_name2id(m_, mjOBJ_CAMERA, name.c_str());
    camera.id = id;
    camera.settings = settings;
    resolution(m_, id, camera.width, camera.height);
    if (settings.width > 0 && settings.height > 0)
    {
        camera.width = settings.width;
        camera.height = settings.height;
    }
    camera.period = std::chrono::duration_cast<steady_clock::duration>(
        std::chrono::duration<double>(1.0/settings.rate_hz));
    camera.rgb.assign(3*camera.width*camera.height, 0);
    camera.depth.assign(settings.with_depth ? camera.width*camera.height : 0, 0.0f);
    camera.next = steady_clock::now();
    _make_scene(camera);
    _make_gpu_resources(false);
    {
        std::lock_guard<std::mutex> lock(images_mutex_);
        images_.try_emplace(name);  // no image yet (count 0)
    }
    _start_thread();
}

void CameraRenderer::start_camera(const std::string& name, const double& rate_hz, const bool& with_depth,
                                  const CAMERA_QUALITY& quality)
{
    if (mj_name2id(m_, mjOBJ_CAMERA, name.c_str()) < 0)
        throw std::invalid_argument("There is no camera \"" + name + "\" in the model.");
    if (!(rate_hz > 0) || rate_hz > max_rate_hz)
        throw std::invalid_argument("The rate of a camera must be positive and at most "
                                    + std::to_string(static_cast<int>(max_rate_hz)) + " Hz.");
    _create_context();
    const auto it = cameras_.find(name);
    if (it != cameras_.end() && !program_cameras_.count(name))
    {
        // It was rendered only for a window: it starts again, so that the program does not get those images
        _stop_thread();
        mjv_freeScene(&it->second.scene);
        cameras_.erase(it);
        std::lock_guard<std::mutex> lock(images_mutex_);
        images_.erase(name);
    }
    {
        std::lock_guard<std::mutex> lock(images_mutex_);
        program_cameras_[name] = {rate_hz, with_depth, quality, 0, 0};
    }
    _update_camera(name);
}

void CameraRenderer::stop_camera(const std::string& name)
{
    if (!program_cameras_.count(name))
        throw std::invalid_argument("The camera \"" + name + "\" is not started.");
    {
        std::lock_guard<std::mutex> lock(images_mutex_);
        program_cameras_.erase(name);
    }
    _update_camera(name);  // it continues if a window shows it
}

void CameraRenderer::show_in_windows(const std::map<std::string, Window>& windows, const CAMERA_QUALITY& quality)
{
    constexpr double window_rate_hz = 30;
    std::set<std::string> names;  // the cameras that a window shows, or did
    std::map<std::string, Settings> cameras;
    for (const auto& [name, settings] : window_cameras_)
        names.insert(name);
    for (const auto& [name, window] : windows)
    {
        if (mj_name2id(m_, mjOBJ_CAMERA, name.c_str()) < 0)
            continue;
        names.insert(name);
        cameras[name] = {window_rate_hz, window.with_depth, quality, window.width, window.height};
    }
    if (!cameras.empty())
        _create_context();
    {
        std::lock_guard<std::mutex> lock(images_mutex_);
        window_cameras_ = std::move(cameras);
    }
    for (const std::string& name : names)
        _update_camera(name);
}

CameraRenderer::CameraImage CameraRenderer::get_image(const std::string& name, Lens* lens) const
{
    std::lock_guard<std::mutex> lock(images_mutex_);
    const auto settings = program_cameras_.find(name);
    const auto it = images_.find(name);
    if (settings == program_cameras_.end() || it == images_.end())
        throw std::runtime_error("The camera \"" + name + "\" is not started (start_camera()).");
    CameraImage image = it->second;
    if (!settings->second.with_depth)
        image.depth.clear();  // only read for a window
    if (const auto l = lenses_.find(name); lens && l != lenses_.end())
        *lens = l->second;
    return image;
}

bool CameraRenderer::get_window_image(const std::string& name, const std::uint64_t& count, CameraImage& image) const
{
    std::lock_guard<std::mutex> lock(images_mutex_);
    const auto it = images_.find(name);
    if (it == images_.end() || it->second.count == 0 || it->second.count == count)
        return false;
    image = it->second;
    return true;
}

bool CameraRenderer::is_started(const std::string& name) const
{
    std::lock_guard<std::mutex> lock(images_mutex_);
    return program_cameras_.count(name) > 0;
}

void CameraRenderer::set_filament(FilamentRenderer* filament, const bool& all, const std::map<std::string, Simulator::RENDERER>& others)
{
    if (filament == filament_ && all == all_with_filament_ && others == renderers_)
        return;
    _stop_thread();
    filament_ = filament;
    all_with_filament_ = all;
    renderers_ = others;
    _start_thread();  // if there are cameras
}

void CameraRenderer::pause()
{
    paused_ = true;
    _stop_thread();
}

void CameraRenderer::model_changed(const bool& gpu_resources_changed)
{
    paused_ = false;
    // The cameras, by name (their ids, and the sizes of their scenes, can change)
    for (auto it = cameras_.begin(); it != cameras_.end();)
    {
        mjv_freeScene(&it->second.scene);
        const int id = mj_name2id(m_, mjOBJ_CAMERA, it->first.c_str());
        if (id < 0)  // removed from the scene
        {
            {
                std::lock_guard<std::mutex> lock(images_mutex_);
                images_.erase(it->first);
                program_cameras_.erase(it->first);
                window_cameras_.erase(it->first);
            }
            it = cameras_.erase(it);
            continue;
        }
        it->second.id = id;
        _make_scene(it->second);
        ++it;
    }
    if (context_created_)
        _make_gpu_resources(gpu_resources_changed);
    if (!cameras_.empty())
        _start_thread();
}

//--------------------------------------------------------------------------------------------------
// Camera thread
//--------------------------------------------------------------------------------------------------

void CameraRenderer::_start_thread()
{
    if (thread_ || paused_ || cameras_.empty())
        return;
    if (_context_is_lost())
        _make_gpu_resources(false);
    release_requested_ = false;
    released_ = false;
    thread_ = std::make_unique<ThreadManager>("mujoco_cameras", tick_period, [this]() { _tick(); },
                                              ThreadManager::PRIORITY::BACKGROUND);
    thread_->start();
}

void CameraRenderer::_stop_thread()
{
    if (!thread_)
        return;
    // The context must be released by the thread that holds it
    release_requested_ = true;
    const auto deadline = steady_clock::now() + std::chrono::seconds(2);
    while (!released_ && steady_clock::now() < deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    if (!released_)
        report_warning("The camera thread did not release its OpenGL context.");
    thread_->stop();
    thread_.reset();
}

void CameraRenderer::_tick()
{
    if (release_requested_)
    {
        if (thread_has_context_)
        {
            _release_current();
            thread_has_context_ = false;
        }
        released_ = true;
        return;
    }
    const ContextUse use(hidden_window_);
    if (!thread_has_context_)
    {
        _make_current();
        thread_has_context_ = true;
    }
    const auto now = steady_clock::now();
    for (auto& [name, camera] : cameras_)
    {
        if (now < camera.next)
            continue;
        camera.next += camera.period;
        if (camera.next < now)  // too slow for this rate: skip the images that are late
            camera.next = now + camera.period;
        _render(name, camera);
    }
}

void CameraRenderer::_render(const std::string& name, Camera& camera)
{
    double time;
    const auto own = renderers_.find(name);
    const bool realistic = own != renderers_.end() ? own->second == Simulator::RENDERER::FILAMENT : all_with_filament_;
    FilamentRenderer* const filament = realistic ? filament_ : nullptr;
    const bool with_opengl = !filament || camera.settings.with_depth;
#ifdef MUJOCO_STAGE_HAS_FILAMENT
    std::unique_ptr<FilamentRenderer::Shot> shot;
#endif
    ParticleSnapshot particles;
    {
        std::lock_guard<std::mutex> lock(physics_mutex_);
        if (with_opengl)
            mjv_updateScene(m_, d_, &option_, nullptr, &camera.camera, mjCAT_ALL, &camera.scene);
#ifdef MUJOCO_STAGE_HAS_FILAMENT
        if (filament)
            shot = filament->take_shot(d_, option_, camera.camera);
#endif
        time = d_->time;
        if (!filament)
            particles = particles_.snapshot(m_, d_, particles_.in_cameras, particles_.annotations_in_cameras);
    }
    std::vector<unsigned char> filament_rgb;  // rows from top to bottom
#ifdef MUJOCO_STAGE_HAS_FILAMENT
    if (filament)
    {
        if (!shot)
            return;
        shot->width = camera.width;
        shot->height = camera.height;
        shot->shadows = shot->reflections = shot->skybox = camera.settings.quality == CAMERA_QUALITY::FULL;
        filament_rgb = filament->render_now(std::move(shot));
        if (filament_rgb.empty())
            return;
    }
#endif
    if (with_opengl)
    {
        const mjrRect viewport = {0, 0, camera.width, camera.height};
        mjr_setBuffer(mjFB_OFFSCREEN, &gpu_);
        mjr_render(viewport, &camera.scene, &gpu_);
        // The depth is that of the scene, without what is only drawn
        if (camera.settings.with_depth)
            mjr_readPixels(nullptr, camera.depth.data(), viewport, &gpu_);
        if (!filament)
        {
            particle_painter_.draw(camera.scene, gpu_, particles);
            mjr_readPixels(camera.rgb.data(), nullptr, viewport, &gpu_);
        }
    }

    // OpenGL rows go from bottom to top; images from top to bottom. The depth buffer holds values in
    // [0, 1]; the distances along the optical axis follow from the near and far clipping planes.
    const int w = camera.width, h = camera.height;
    CameraImage image;
    image.width = w;
    image.height = h;
    image.time = time;
    if (filament)
        image.rgb = std::move(filament_rgb);
    else
    {
        image.rgb.resize(3*w*h);
        for (int row = 0; row < h; row++)
            std::memcpy(&image.rgb[3*w*row], &camera.rgb[3*w*(h - 1 - row)], 3*w);
    }
    Lens lens;
    if (camera.settings.with_depth)
    {
        // As mjr_render(): the average of both eyes
        const mjvGLCamera& a = camera.scene.camera[0];
        const mjvGLCamera& b = camera.scene.camera[1];
        for (int k = 0; k < 3; k++)
        {
            lens.position[k] = 0.5*(a.pos[k] + b.pos[k]);
            lens.forward[k] = a.forward[k];
            lens.up[k] = a.up[k];
        }
        mju_cross(lens.right.data(), lens.forward.data(), lens.up.data());
        lens.bottom = a.frustum_bottom;
        lens.top = a.frustum_top;
        const double center = 0.5*(a.frustum_center + b.frustum_center);
        const double half_width = a.frustum_width ? a.frustum_width : 0.5*w/h*(lens.top - lens.bottom);
        lens.left = center - half_width;
        lens.right_side = center + half_width;
        lens.orthographic = a.orthographic != 0;
        const double extent = m_->stat.extent;
        const double znear = lens.near_distance = m_->vis.map.znear*extent;
        const double zfar = m_->vis.map.zfar*extent;
        // mjr_render() draws the sky as a cylinder around the camera, whose radius is 0.7 times the farthest distance, and the haze
        // from it to the floor. Both are in the depth
        lens.horizon = 0.99*0.7*zfar*(1 - std::clamp(static_cast<double>(m_->vis.map.haze), 0.0, 0.7));
        image.depth.resize(w*h);
        for (int row = 0; row < h; row++)
            for (int col = 0; col < w; col++)
            {
                const double z = camera.depth[w*(h - 1 - row) + col];
                image.depth[w*row + col] = static_cast<float>(lens.orthographic ? znear + z*(zfar - znear)
                                                                                : znear/(1.0 - z*(1.0 - znear/zfar)));
            }
    }
    std::lock_guard<std::mutex> lock(images_mutex_);
    CameraImage& latest = images_[name];
    image.count = latest.count + 1;
    latest = std::move(image);
    lenses_[name] = lens;
}

}
