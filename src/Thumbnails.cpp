/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "Thumbnails.h"
#include "MujocoPlugins.h"
#include "ContextUse.h"
#include "LibraryFolder.h"
#include "Messages.h"
#include "Preview.h"
#include "Recording.h"
#include <mujoco_stage/SceneBuilder.h>
#include "GLFW/glfw3.h"
#include "mujoco/mujoco.h"
#include "lodepng.h"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <utility>

namespace mujoco_stage
{

namespace
{
constexpr int SAMPLES = 2;  // the image is rendered larger, and each pixel is the mean of SAMPLES x SAMPLES
constexpr int EXTRA_GEOMS = 2000;  // decorations, curves of tendons, etc.
constexpr std::uintmax_t MAX_IMAGE_SIZE = 50'000'000;  // of a file, in bytes
constexpr double MAX_IMAGE_PIXELS = 1e8;

/// Whether it is the path of a model, instead of the name of an asset
bool is_file(const std::string& object)
{
    return std::filesystem::path(object).is_absolute();
}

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
void place_camera(const mjModel* m, const std::string& object, const bool& has_box, const mjtNum low[3], const mjtNum high[3],
                  mjvCamera& camera)
{
    camera.type = mjCAMERA_FREE;
    camera.azimuth = 133;
    if (object.rfind("environment_", 0) == 0 || is_environment_file(object))  // an asset, or a file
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
 * @brief load loads a model of a file in its first keyframe, or a robot (if it is not nullptr) in its home one.
 * @throws std::runtime_error If it is not valid
 */
std::unique_ptr<mjData, decltype(&mj_deleteData)> load(const std::string& file, const RobotDescription* robot, CompiledModel& compiled)
{
    if (robot)
        compile_model(robot->model, compiled);
    else
    {
        char error[1000] = "";
        compiled.spec = parse_xml(file.c_str(), nullptr, error, sizeof(error));
        if (!compiled.spec)
            throw std::runtime_error(error);
        compiled.model = mj_compile(compiled.spec, nullptr);
        if (!compiled.model)
            throw std::runtime_error(mjs_getError(compiled.spec));
    }
    const mjModel* m = compiled.model;
    std::unique_ptr<mjData, decltype(&mj_deleteData)> d(mj_makeData(m), mj_deleteData);
    if (!d)
        throw std::runtime_error("There is no memory for its data.");
    const int key = robot ? mj_name2id(m, mjOBJ_KEY, robot->home_keyframe.c_str()) : static_cast<int>(m->nkey) > 0 ? 0 : -1;
    if (key >= 0)
        mj_resetDataKeyframe(m, d.get(), key);
    // Only what is drawn: neither its contacts nor its forces
    mj_kinematics(m, d.get());
    mj_comPos(m, d.get());
    mj_camlight(m, d.get());
    mj_flex(m, d.get());
    mj_tendon(m, d.get());
    return d;
}

/**
 * @brief details_of loads a model to say what it has.
 */
ModelDetails details_of(const std::string& file, const RobotDescription* robot)
{
    ModelDetails details;
    details.file = file;
    try
    {
        CompiledModel compiled;
        const auto d = load(file, robot, compiled);
        const mjModel* m = compiled.model;
        details.bodies = static_cast<int>(m->nbody) - 1;
        details.dof = static_cast<int>(m->nv);
        details.actuators = static_cast<int>(m->nu);
        mjvOption option;
        mjv_defaultOption(&option);
        mjtNum low[3] = {0, 0, 0}, high[3] = {0, 0, 0};
        box_of_what_is_drawn(m, d.get(), option, low, high);
        mju_copy3(details.low, low);
        mju_copy3(details.high, high);
        if (details.bodies == 0)
            details.error = "It has no bodies.";
        else if (robot && std::count(m->body_parentid + 1, m->body_parentid + m->nbody, 0) != 1)
            details.error = "A robot must have only one body in the world.";  // SceneBuilder::add_robot()
    }
    catch (const std::exception& e)
    {
        details.error = e.what();
    }
    return details;
}

// A seamless grey background, lighter near the bottom and darker at the edges.
double studio_light(const int& row, const int& column)
{
    const double x = 2.0 * column / Thumbnail::WIDTH - 1, y = static_cast<double>(row) / Thumbnail::HEIGHT;
    return 47 + 31 * y - 14 * x * x;
}

/**
 * @brief read_image reads the image that is next to a model, reduced to the size of a thumbnail. If it is transparent, what it
 *        shows fills the thumbnail.
 * @return false if there is none, or it cannot be read
 */
bool read_image(const std::string& model, const bool& studio, Thumbnail& result)
{
    const std::filesystem::path file = std::filesystem::path(model).replace_extension(".png");
    std::error_code error;
    const std::uintmax_t bytes = std::filesystem::file_size(file, error);
    std::vector<unsigned char> png, rgba;
    if (error || bytes > MAX_IMAGE_SIZE || lodepng::load_file(png, file.string()) != 0)
        return false;
    unsigned int width = 0, height = 0;
    lodepng::State state;
    if (lodepng_inspect(&width, &height, &state, png.data(), png.size()) != 0 || width == 0 || height == 0
        || static_cast<double>(width) * height > MAX_IMAGE_PIXELS
        || lodepng::decode(rgba, width, height, png, LCT_RGBA, 8) != 0)
        return false;

    // What is not transparent
    int left = static_cast<int>(width), right = -1, top = static_cast<int>(height), bottom = -1;
    bool is_transparent = false;
    for (int y = 0; y < static_cast<int>(height); y++)
        for (int x = 0; x < static_cast<int>(width); x++)
        {
            if (rgba[4 * (static_cast<std::size_t>(y) * width + x) + 3] < 16)
            {
                is_transparent = true;
                continue;
            }
            left = std::min(left, x);
            right = std::max(right, x);
            top = std::min(top, y);
            bottom = std::max(bottom, y);
        }
    if (right < 0)
        return false;

    // The part of the image that is shown, which can be larger than it: all of what is not transparent, with a margin. Without
    // transparency, its center.
    const double shape = static_cast<double>(Thumbnail::WIDTH) / Thumbnail::HEIGHT;
    const double object_width = right - left + 1, object_height = bottom - top + 1;
    const double shown_width = is_transparent ? 1.1 * std::max(object_width, shape * object_height)
                                              : std::min(object_width, shape * object_height);
    const double scale = shown_width / Thumbnail::WIDTH;  // pixels of the image in each one of the thumbnail
    const double x_0 = left + (object_width - shown_width) / 2, y_0 = top + (object_height - shown_width / shape) / 2;

    // Each pixel is the mean of those of the image, on a background that is lighter below
    result.rgb.resize(3 * static_cast<std::size_t>(Thumbnail::WIDTH) * Thumbnail::HEIGHT);
    for (int row = 0; row < Thumbnail::HEIGHT; row++)
        for (int column = 0; column < Thumbnail::WIDTH; column++)
        {
            const int x_1 = static_cast<int>(std::floor(x_0 + scale * column));
            const int x_2 = std::max(x_1 + 1, static_cast<int>(std::floor(x_0 + scale * (column + 1))));
            const int y_1 = static_cast<int>(std::floor(y_0 + scale * row));
            const int y_2 = std::max(y_1 + 1, static_cast<int>(std::floor(y_0 + scale * (row + 1))));
            double sum[3] = {0, 0, 0}, opacity = 0;
            for (int y = std::max(0, y_1); y < std::min(static_cast<int>(height), y_2); y++)
                for (int x = std::max(0, x_1); x < std::min(static_cast<int>(width), x_2); x++)
                {
                    const unsigned char* pixel = rgba.data() + 4 * (static_cast<std::size_t>(y) * width + x);
                    for (int c = 0; c < 3; c++)
                        sum[c] += pixel[c] * (pixel[3] / 255.0);
                    opacity += pixel[3] / 255.0;
                }
            const double count = static_cast<double>(x_2 - x_1) * (y_2 - y_1);
            const double light = studio ? studio_light(row, column) : 110 + 60.0 * row / Thumbnail::HEIGHT;
            const double background[3] = {light, light + (studio ? 1 : 7), light + (studio ? 4 : 17)};
            for (int c = 0; c < 3; c++)
                result.rgb[3 * (static_cast<std::size_t>(Thumbnail::WIDTH) * row + column) + c] = static_cast<unsigned char>(
                    std::clamp(sum[c] / count + background[c] * (1 - opacity / count) + 0.5, 0.0, 255.0));
        }
    return true;
}

// Menagerie includes pictures on a blue checkerboard. Render those robots on the same background as the assets.
bool has_blue_background(const Thumbnail& image)
{
    for (const int column : {0, Thumbnail::WIDTH - 1})
    {
        const unsigned char* rgb = image.rgb.data() + 3 * column;
        if (rgb[0] > 80 || rgb[1] < rgb[0] + 15 || rgb[2] < rgb[1] + 15)
            return false;
    }
    for (const auto& folder : std::filesystem::path(image.object).parent_path())
        if (folder.string().rfind("mujoco_menagerie", 0) == 0)
            return true;
    return false;
}

// OpenGL gives the image from bottom to top, with the background transparent.
void studio_background(std::vector<unsigned char>& pixels, const int width, const int height, const bool& floor)
{
    // Center a soft shadow under the lowest part of the object.
    int bottom = height, left = width, right = 0;
    for (int row = 0; !floor && row < height && row <= bottom + height / 16; row++)
        for (int column = 0; column < width; column++)
            if (pixels[4 * (row * width + column) + 3] > 16)
            {
                bottom = std::min(bottom, row);
                left = std::min(left, column);
                right = std::max(right, column);
            }
    const double center = 0.5 * (left + right), radius = 0.15 * width + 0.35 * std::max(0, right - left);
    for (int row = 0; row < height; row++)
        for (int column = 0; column < width; column++)
        {
            unsigned char* pixel = pixels.data() + 4 * (row * width + column);
            if (pixel[3] == 255)
                continue;
            const double x = (column - center) / radius, y = (row - bottom) / (0.055 * height);
            const double shadow = bottom < height ? 36 * std::exp(-x * x - y * y) : 0;
            const double light = studio_light((height - 1 - row) / SAMPLES, column / SAMPLES) - shadow;
            const double background[3] = {light, light + 1, light + 4};
            for (int c = 0; c < 3; c++)
                pixel[c] = static_cast<unsigned char>(std::clamp(pixel[c] + background[c] * (1 - pixel[3] / 255.0), 0.0, 255.0));
        }
}

// Blur only the floor. Neither the robot nor the background should bleed into its shadow.
void soften_floor(std::vector<unsigned char>& rgb, const std::vector<unsigned char>& mask)
{
    constexpr int width = Thumbnail::WIDTH, height = Thumbnail::HEIGHT;
    std::vector<unsigned char> temp = rgb;
    // Two box filters give a triangular falloff. Each pass reads the result of the previous one.
    for (const int stride : {1, width, 1, width})
    {
        for (int i = 0; i < width * height; i++)
        {
            if (!mask[i])
                continue;
            const int position = stride == 1 ? i % width : i / width;
            const int length = stride == 1 ? width : height;
            int sum[3] = {}, count = 0;
            for (int k = std::max(-4, -position); k <= std::min(4, length - 1 - position); k++)
            {
                const int j = i + k * stride;
                if (!mask[j])
                    continue;
                for (int c = 0; c < 3; c++)
                    sum[c] += rgb[3 * j + c];
                count++;
            }
            for (int c = 0; c < 3; c++)
                temp[3 * i + c] = static_cast<unsigned char>((sum[c] + count / 2) / count);
        }
        rgb.swap(temp);
    }
}

/**
 * @brief render renders an object alone. The OpenGL context must be current.
 */
void render(const std::string& object, const RobotDescription* robot, const bool& use_studio, Thumbnail& result)
{
    CompiledModel compiled;
    std::unique_ptr<mjData, decltype(&mj_deleteData)> d(nullptr, mj_deleteData);
    if (robot || is_file(object))
        d = load(object, robot, compiled);
    else
    {
        SceneBuilder scene("thumbnail");
        scene.add_asset("object", object);
        compile_model(scene.build(), compiled);
        d.reset(mj_makeData(compiled.model));
        if (!d)
            throw std::runtime_error("There is no memory for its data.");
        mj_forward(compiled.model, d.get());
    }
    mjModel* m = compiled.model;

    mjvOption option;
    mjv_defaultOption(&option);
    mjvCamera camera;
    mjv_defaultCamera(&camera);
    mjtNum low[3] = {0, 0, 0}, high[3] = {0, 0, 0};
    const bool has_box = box_of_what_is_drawn(m, d.get(), option, low, high);
    mju_copy3(result.low, low);
    mju_copy3(result.high, high);
    place_camera(m, object, has_box, low, high, camera);

    const int width = SAMPLES * Thumbnail::WIDTH, height = SAMPLES * Thumbnail::HEIGHT;
    m->vis.global.offwidth = width;
    m->vis.global.offheight = height;
    mjvScene drawn;
    mjv_defaultScene(&drawn);
    // Sites and tendon paths can far outnumber the geometries of a model, e.g., in MS-Human-700.
    mjv_makeScene(m, &drawn, static_cast<int>(m->ngeom + m->nsite + m->nwrap) + EXTRA_GEOMS);
    mjrContext gpu;
    mjr_defaultContext(&gpu);
    mjr_makeContext(m, &gpu, mjFONTSCALE_100);
    PreviewEnvironment preview;  // its light, its background and its floor
    preview.update(m);
    const bool studio = use_studio && has_box && !m->nhfield
                        && object.rfind("environment_", 0) != 0 && !is_environment_file(object);
    if (!studio)
        preview.make_textures(gpu);

    mjv_updateScene(m, d.get(), &option, nullptr, &camera, mjCAT_ALL, &drawn);
    preview.draw(m, drawn, gpu, true, !studio, false);
    bool floor = false;
    if (studio)
    {
        // Show a patch of the model's floor at its actual height, with a matte finish instead of tiles.
        for (int i = 0; i < drawn.ngeom; i++)
        {
            mjvGeom& geom = drawn.geoms[i];
            geom.segid = 0;
            if (geom.type != mjGEOM_PLANE || geom.objtype != mjOBJ_GEOM || geom.objid < 0
                || m->geom_bodyid[geom.objid] != 0 || geom.mat[8] < 0.999f)
                continue;
            floor = true;
            geom.segid = 254;  // white in the red channel of the segmentation image
            geom.matid = geom.texid = -1;
            geom.reflectance = geom.specular = 0;
            geom.rgba[0] = geom.rgba[1] = 0.22f;
            geom.rgba[2] = 0.23f;
            if (geom.size[0] <= 0 || geom.size[1] <= 0)
            {
                // Use the scalable plane instead of the display list of the infinite one.
                geom.dataid = -1;
                const float half_size = static_cast<float>(0.56 * mju_dist3(low, high));
                for (int k = 0; k < 2; k++)
                {
                    geom.pos[k] = static_cast<float>(camera.lookat[k]);
                    geom.size[k] = half_size;
                }
            }
        }
        drawn.flags[mjRND_SKYBOX] = 0;
        if (drawn.nlight)
            for (float& value : drawn.lights[0].ambient)
                value += 0.24f;
    }
    const mjrRect viewport = {0, 0, width, height};
    gpu.readPixelFormat = GL_RGBA;
    std::vector<unsigned char> pixels(4 * static_cast<std::size_t>(width) * height);
    mjr_setBuffer(mjFB_OFFSCREEN, &gpu);
    mjr_render(viewport, &drawn, &gpu);
    mjr_readPixels(pixels.data(), nullptr, viewport, &gpu);
    std::vector<unsigned char> mask;
    if (floor)
    {
        // A flat, unlit pass identifies the floor. Keep the antialiased edges of the objects sharp.
        drawn.flags[mjRND_SEGMENT] = drawn.flags[mjRND_IDCOLOR] = 1;
        std::vector<unsigned char> ids(pixels.size());
        mjr_render(viewport, &drawn, &gpu);
        mjr_readPixels(ids.data(), nullptr, viewport, &gpu);
        mask.assign(Thumbnail::WIDTH * Thumbnail::HEIGHT, 1);
        for (int y = 0; y < height; y++)
            for (int x = 0; x < width; x++)
                if (ids[4 * (y * width + x)] < 255)
                    mask[(height - 1 - y) / SAMPLES * Thumbnail::WIDTH + x / SAMPLES] = 0;
    }
    mjr_freeContext(&gpu);
    mjv_freeScene(&drawn);
    if (studio)
        studio_background(pixels, width, height, floor);

    // The rows of OpenGL go from bottom to top
    result.rgb.resize(3 * static_cast<std::size_t>(Thumbnail::WIDTH) * Thumbnail::HEIGHT);
    for (int row = 0; row < Thumbnail::HEIGHT; row++)
        for (int column = 0; column < Thumbnail::WIDTH; column++)
            for (int c = 0; c < 3; c++)
            {
                int sum = 0;
                for (int i = 0; i < SAMPLES; i++)
                    for (int j = 0; j < SAMPLES; j++)
                        sum += pixels[4 * (static_cast<std::size_t>(width) * (height - 1 - SAMPLES * row - i)
                                           + SAMPLES * column + j) + c];
                result.rgb[3 * (static_cast<std::size_t>(Thumbnail::WIDTH) * row + column) + c] =
                    static_cast<unsigned char>(sum / (SAMPLES * SAMPLES));
            }
    if (floor)
        soften_floor(result.rgb, mask);
}
}  // namespace

ThumbnailRenderer::ThumbnailRenderer()
{
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    window_ = glfwCreateWindow(64, 64, "Simulator thumbnails", nullptr, nullptr);
    glfwDefaultWindowHints();
    if (!window_)
        throw std::runtime_error("Failed to create the OpenGL context of the thumbnails (a hidden GLFW window).");
    protect_context(window_);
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
    forget_context(window_);
    glfwDestroyWindow(window_);
}

void ThumbnailRenderer::set_studio(const bool& studio)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (studio_ == studio)
        return;
    studio_ = studio;
    requested_.clear();
    pending_.clear();
    finished_.clear();
}

void ThumbnailRenderer::set_robot(const std::string& object, const std::shared_ptr<const RobotDescription>& robot)
{
    std::lock_guard<std::mutex> lock(mutex_);
    robots_[object] = robot;
}

void ThumbnailRenderer::request(const std::string& object)
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!requested_.insert(object).second)
            return;
        pending_.push_back(object);
    }
    wake_up_.notify_one();
}

void ThumbnailRenderer::request_details(const std::string& file)
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!requested_details_.insert(file).second)
            return;
        pending_details_.push_back(file);
    }
    wake_up_.notify_one();
}

void ThumbnailRenderer::forget(const std::string& folder)
{
    auto is_inside = [prefix = (std::filesystem::path(folder) / "").string()](const std::string& file) {
        return file.rfind(prefix, 0) == 0;
    };
    std::lock_guard<std::mutex> lock(mutex_);
    std::erase_if(requested_, is_inside);
    std::erase_if(requested_details_, is_inside);
    std::erase_if(pending_, is_inside);
    std::erase_if(pending_details_, is_inside);
}

std::vector<ModelDetails> ThumbnailRenderer::take_details()
{
    std::lock_guard<std::mutex> lock(mutex_);
    return std::exchange(finished_details_, {});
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
        bool studio;
        std::string file;  // of the details
        std::shared_ptr<const RobotDescription> robot;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            wake_up_.wait(lock, [this]() { return stop_ || !pending_.empty() || !pending_details_.empty(); });
            if (stop_)
                break;
            studio = studio_;
            if (!pending_details_.empty())
            {
                file = pending_details_.front();
                pending_details_.pop_front();
            }
            else
            {
                thumbnail.object = pending_.front();
                pending_.pop_front();
            }
            if (const auto it = robots_.find(file.empty() ? thumbnail.object : file); it != robots_.end())
                robot = it->second;
        }
        if (!file.empty())
        {
            ModelDetails details = details_of(file, robot.get());
            std::lock_guard<std::mutex> lock(mutex_);
            finished_details_.push_back(std::move(details));
            continue;
        }
        bool has_image = false;
        try
        {
            has_image = is_file(thumbnail.object) && read_image(thumbnail.object, studio, thumbnail);
            if (!has_image || (studio && has_blue_background(thumbnail)))
            {
                const ContextUse use(window_);
                render(thumbnail.object, robot.get(), studio, thumbnail);
            }
        }
        catch (const std::exception& e)
        {
            if (!has_image)  // otherwise keep the picture next to the model
            {
                thumbnail.rgb.clear();
                report_warning("The image of \"" + thumbnail.object + "\" was not rendered: " + e.what());
            }
        }
        std::lock_guard<std::mutex> lock(mutex_);
        if (studio == studio_)  // the panel can change it while the image is rendered
            finished_.push_back(std::move(thumbnail));
    }
    glfwMakeContextCurrent(nullptr);
}

}  // namespace mujoco_stage
