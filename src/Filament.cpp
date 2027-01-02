/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "Filament.h"
#include "FitView.h"
#include "NearPlane.h"
#include "Relief.h"
#include "SiteFrames.h"
#include "StudioLight.h"

#include "render/filament/support/mjrf_ptr.h"
#include "render/filament/support/model_decorations.h"
#include "render/filament/support/model_lights.h"
#include "render/filament/support/model_renderables.h"
#include "render/filament/support/model_resources.h"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <future>
#include <map>
#include <utility>
#ifdef __APPLE__
#include <CoreFoundation/CoreFoundation.h>
#include <CoreGraphics/CoreGraphics.h>
#define GL_SILENCE_DEPRECATION
#include <OpenGL/OpenGL.h>
#include <pthread.h>
#else
#include <dlfcn.h>
#endif

namespace mujoco_stage
{

namespace
{

constexpr int max_decorations = 10000;

// The lights of the models made for the classic renderer (see Scene::_configure()). In lux
constexpr float scene_light = 150000;  // shared by the lights
constexpr float headlight = 150000;    // what MuJoCo gives to a white headlight
// Of the lights without intensity in a scene where others have it, e.g., the environments of the library. A spot is in candela:
// at some meters, it is seen on a floor that has the light of the environment
constexpr float added_sun = 150000;
constexpr float added_spot = 1500000;
constexpr float studio_light = 30000;  // of make_studio_light()
constexpr float studio_diffuse = 0.35f; // of its light, the part that lights the diffuse colors

float brightness(const float* rgb) { return std::max({rgb[0], rgb[1], rgb[2]}); }

constexpr float glass_roughness = 0.05f;  // of SceneBuilder::MATERIAL::CRYSTAL, which is not a metal

/**
 * @brief solid_thickness returns how much glass the light crosses in a shape: the diameter of a sphere and the side of a
 *        cube, at most its smallest side. In a hollow shape, e.g., a cup, it is about that of its walls.
 */
float solid_thickness(const double& volume, const double& area, const double& smallest_side)
{
    return area > 0 ? static_cast<float>(std::min(6*std::abs(volume)/area, smallest_side)) : 0.0f;
}

float shape_thickness(const mjtGeom& type, const mjtNum size[3])
{
    const double a = size[0], b = size[1], c = size[2];
    switch (type)
    {
    case mjGEOM_SPHERE:    return static_cast<float>(2*a);
    case mjGEOM_CAPSULE:   return static_cast<float>(2*a);
    case mjGEOM_ELLIPSOID: return static_cast<float>(2*std::min({a, b, c}));
    case mjGEOM_CYLINDER:  return solid_thickness(2*a*a*b, 2*a*a + 4*a*b, 2*std::min(a, b));  // both divided by pi
    case mjGEOM_BOX:       return solid_thickness(8*a*b*c, 8*(a*b + b*c + c*a), 2*std::min({a, b, c}));
    default:               return 0;  // a plane or a terrain: what is behind it is seen in its place
    }
}

float mesh_thickness(const mjModel* m, const int& mesh)
{
    const float* vertices = m->mesh_vert + 3*m->mesh_vertadr[mesh];
    const int* faces = m->mesh_face + 3*m->mesh_faceadr[mesh];
    if (m->mesh_vertnum[mesh] == 0)
        return 0;
    double lowest[3], highest[3];
    for (int k = 0; k < 3; k++)
        lowest[k] = highest[k] = vertices[k];
    for (int i = 0; i < 3*m->mesh_vertnum[mesh]; i++)
    {
        lowest[i % 3] = std::min<double>(lowest[i % 3], vertices[i]);
        highest[i % 3] = std::max<double>(highest[i % 3], vertices[i]);
    }
    double volume = 0, area = 0;
    for (int i = 0; i < m->mesh_facenum[mesh]; i++)
    {
        double corner[3], sides[2][3], normal[3];
        for (int k = 0; k < 3; k++)
        {
            corner[k] = vertices[3*faces[3*i] + k];
            sides[0][k] = vertices[3*faces[3*i + 1] + k] - corner[k];
            sides[1][k] = vertices[3*faces[3*i + 2] + k] - corner[k];
        }
        mju_cross(normal, sides[0], sides[1]);
        volume += mju_dot3(corner, normal)/6;
        area += mju_norm3(normal)/2;
    }
    return solid_thickness(volume, area, std::min({highest[0] - lowest[0], highest[1] - lowest[1], highest[2] - lowest[2]}));
}

#ifdef MUJOCO_STAGE_FILAMENT_OPENGL
constexpr bool uses_opengl = true;  // on macOS
#else
constexpr bool uses_opengl = false;
#endif

#ifdef __APPLE__

/**
 * @brief has_opengl returns whether there is a GPU with the OpenGL that Filament needs. It ends the program if there is none.
 */
bool has_opengl()
{
    const CGLPixelFormatAttribute attributes[] = {
        kCGLPFAOpenGLProfile, static_cast<CGLPixelFormatAttribute>(kCGLOGLPVersion_3_2_Core),
        kCGLPFADepthSize, static_cast<CGLPixelFormatAttribute>(24),
        kCGLPFADoubleBuffer, kCGLPFAAccelerated, static_cast<CGLPixelFormatAttribute>(0)};
    CGLPixelFormatObj format = nullptr;
    GLint formats = 0;
    const bool found = CGLChoosePixelFormat(attributes, &format, &formats) == kCGLNoError && format;
    if (format)
        CGLDestroyPixelFormat(format);
    return found;
}

/** @brief largest_screen returns the width and the height, in pixels, that no screen exceeds. */
std::pair<int, int> largest_screen()
{
    std::pair<int, int> size = {1920, 1080};
    CGDirectDisplayID displays[16];
    std::uint32_t count = 0;
    if (CGGetActiveDisplayList(16, displays, &count) != kCGErrorSuccess)
        return size;
    for (std::uint32_t i = 0; i < count; i++)
        if (CGDisplayModeRef mode = CGDisplayCopyDisplayMode(displays[i]))
        {
            size.first = std::max(size.first, static_cast<int>(CGDisplayModeGetPixelWidth(mode)));
            size.second = std::max(size.second, static_cast<int>(CGDisplayModeGetPixelHeight(mode)));
            CGDisplayModeRelease(mode);
        }
    return size;
}

#else

std::pair<int, int> largest_screen() { return {1920, 1080}; }

/**
 * @brief count_vulkan_devices returns how many devices can render with Vulkan (a GPU, or Mesa's software renderer).
 *
 * Filament ends the program if there is none, so it is checked before. The few structures and functions needed are
 * declared here, as Filament also loads Vulkan at runtime: its headers are not needed to build the library.
 */
int count_vulkan_devices()
{
    struct InstanceInfo
    {
        int type = 1;  // VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO
        const void* next = nullptr;
        std::uint32_t flags = 0;
        const void* application = nullptr;
        std::uint32_t layer_count = 0;
        const char* const* layers = nullptr;
        std::uint32_t extension_count = 0;
        const char* const* extensions = nullptr;
    };
    using Instance = void*;
    using CreateInstance = int (*)(const InstanceInfo*, const void*, Instance*);
    using EnumerateDevices = int (*)(Instance, std::uint32_t*, void**);
    using DestroyInstance = void (*)(Instance, const void*);

    void* vulkan = dlopen("libvulkan.so.1", RTLD_NOW | RTLD_LOCAL);
    if (!vulkan)
        return 0;
    const auto create = reinterpret_cast<CreateInstance>(dlsym(vulkan, "vkCreateInstance"));
    const auto enumerate = reinterpret_cast<EnumerateDevices>(dlsym(vulkan, "vkEnumeratePhysicalDevices"));
    const auto destroy = reinterpret_cast<DestroyInstance>(dlsym(vulkan, "vkDestroyInstance"));
    std::uint32_t devices = 0;
    Instance instance = nullptr;
    const InstanceInfo info;
    if (create && enumerate && destroy && create(&info, nullptr, &instance) == 0)
    {
        if (enumerate(instance, &devices, nullptr) != 0)
            devices = 0;
        destroy(instance, nullptr);
    }
    dlclose(vulkan);
    return static_cast<int>(devices);
}

#endif

using Vector = std::array<float, 3>;

Vector operator-(const Vector& a, const Vector& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }

Vector cross(const Vector& a, const Vector& b)
{
    return {a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]};
}

float dot(const Vector& a, const Vector& b) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }

bool normalize(Vector& a)
{
    const float norm = std::sqrt(dot(a, a));
    if (!(norm > 1e-9f))
        return false;
    for (float& x : a)
        x /= norm;
    return true;
}

/**
 * @brief ribbon makes the triangles of a line: a strip that faces the camera, with the same width in the whole image.
 */
void ribbon(const FilamentRenderer::Line& line, const mjrCamera& camera, const int& height,
            std::vector<Vector>& vertices, std::vector<Vector>& normals, std::vector<std::uint32_t>& indices)
{
    const std::size_t n = line.points.size() / 3;
    const Vector eye = {camera.pos[0], camera.pos[1], camera.pos[2]};
    const Vector forward = {camera.forward[0], camera.forward[1], camera.forward[2]};
    // Half the width of the line, in meters, at one meter from the camera (or anywhere, if it is orthographic)
    const float pixel = (camera.frustum_top - camera.frustum_bottom) / std::max(1, height)
                        / (camera.orthographic ? 1.0f : camera.frustum_near);
    const float half_width = 0.5f * std::max(1.0f, line.width) * pixel;

    vertices.clear();
    normals.clear();
    indices.clear();
    auto point = [&](const std::size_t& i) {
        Vector p = {line.points[3*i], line.points[3*i + 1], line.points[3*i + 2]};
        if (!line.on_top)
            return p;
        // Just in front of the camera, where it is seen in the same pixel
        const float near = std::max(0.05f, 1.5f*camera.frustum_near), depth = dot(p - eye, forward);
        if (depth > near)
            for (int k = 0; k < 3; k++)
                p[k] = camera.orthographic ? p[k] - (depth - near)*forward[k] : eye[k] + near/depth*(p[k] - eye[k]);
        return p;
    };
    Vector side = {0, 0, 0};
    for (std::size_t i = 0; i < n; i++)
    {
        const Vector p = point(i);
        const Vector view = p - eye;
        const Vector direction = point(std::min(i + 1, n - 1)) - point(i > 0 ? i - 1 : 0);
        Vector new_side = cross(direction, camera.orthographic ? forward : view);
        if (normalize(new_side))  // otherwise, that of the point before
            side = new_side;
        const float width = half_width * (camera.orthographic ? 1.0f : std::max(0.0f, dot(view, forward)));
        for (const float sign : {-1.0f, 1.0f})
        {
            vertices.push_back({p[0] + sign*width*side[0], p[1] + sign*width*side[1], p[2] + sign*width*side[2]});
            normals.push_back({-forward[0], -forward[1], -forward[2]});
        }
    }
    for (std::uint32_t i = 0; i + 1 < n; i++)
    {
        const std::uint32_t a = 2*i, b = 2*i + 1, c = 2*i + 2, d = 2*i + 3;
        for (const std::uint32_t& k : {a, b, c, b, d, c, a, c, b, b, c, d})  // both sides
            indices.push_back(k);
    }
}

}  // namespace

FilamentRenderer::Shot::~Shot()
{
    if (data_)
        mj_deleteData(data_);
}

//--------------------------------------------------------------------------------------------------
// The objects of Filament
//--------------------------------------------------------------------------------------------------

class FilamentRenderer::Scene
{
public:
    explicit Scene(const mjModel* m) : m_(m)
    {
        mjrfContextConfig config;
        mjrf_defaultContextConfig(&config);
        config.graphics_api = uses_opengl ? mjGRAPHICS_API_OPENGL : mjGRAPHICS_API_VULKAN;
        context_ = mujoco::CreateContext(config);
        if (!context_)
            throw std::runtime_error("Failed to create the graphics context of Filament.");
        mjrfSceneParams params;
        mjrf_defaultSceneParams(&params);
        scene_ = mujoco::CreateScene(context_.get(), params);
        _configure();
        resources_ = std::make_unique<mujoco::ModelResources>(m, context_.get());
        lights_ = std::make_unique<mujoco::ModelLights>(scene_.get(), resources_.get());
        _add_studio_light();
        renderables_ = std::make_unique<mujoco::ModelRenderables>(scene_.get(), resources_.get());
        _find_mapped();
        _find_glass();
        decorations_ = std::make_unique<mujoco::ModelDecorations>(context_.get(), scene_.get(), m, max_decorations);
        if (uses_opengl)
        {
            frame_scene_ = mujoco::CreateScene(context_.get(), params);
            mjrfRenderRequest request;
            mjrf_defaultRenderRequest(&request);
            request.scene = frame_scene_.get();
            request.viewport = {0, 0, 16, 16};
            request.camera.forward[0] = request.camera.up[2] = 1;  // it must be valid, although it sees nothing
            request.camera.frustum_center = 0;
            request.camera.frustum_width = 0.1f;
            request.camera.frustum_bottom = -0.1f;
            request.camera.frustum_top = 0.1f;
            request.camera.frustum_near = 0.1f;
            request.camera.frustum_far = 10;
            request.target = _target(16, 16);
            _render(request);  // now, while the main thread waits for start()
        }
    }

    ~Scene()
    {
        _clear_lines();
    }

    std::vector<unsigned char> render(Shot& shot)
    {
        if (_light_values() != configured_lights_)  // they were changed without loading the model again
            _configure();
        lights_->SetOptions(shot.options);
        lights_->Update(shot.data_);
        if (balance_lights_)
            for (int i = 0; i < m_->nlight; i++)
                if (mjrfLight* light = lights_->GetLight(i))
                    mjrf_setLightIntensity(light, scene_light / m_->nlight * brightness(m_->light_diffuse + 3*i));
        _light_the_others();
        renderables_->SetOptions(shot.options);
        renderables_->MarkAsSelected(shot.selected_type, shot.selected_id);
        renderables_->Update(shot.data_);
        if (shot.selected_children && shot.selected_id > 0)
            _outline_children(shot.selected_id);
        _update_mapped(shot);
        _update_glass();
        const mjrRect viewport = {0, 0, shot.width, shot.height};
        mjvOption decorations = shot.options;
        if (!shot.own_decorations)
        {
            for (int i = 0; i < mjNVISFLAG; i++)
                if (i != mjVIS_FLEXVERT && i != mjVIS_FLEXEDGE && i != mjVIS_FLEXFACE && i != mjVIS_FLEXSKIN)
                    decorations.flags[i] = 0;
            decorations.frame = mjFRAME_NONE;
            decorations.label = mjLABEL_NONE;
            mjv_defaultPerturb(&shot.perturb);
        }
        if (decorations.frame == mjFRAME_SITE)
        {
            const std::vector<mjvGeom> frames = site_frames(m_, shot.data_, decorations);
            shot.geoms.insert(shot.geoms.end(), frames.begin(), frames.end());
            decorations.frame = mjFRAME_NONE;
        }
        decorations_->Update(shot.data_, &decorations, &shot.perturb, &shot.model_camera_, viewport, nullptr, shot.geoms);
        _show_hidden_bodies(shot, false);
        _add_lines(shot);

        mjrfRenderRequest request;
        mjrf_defaultRenderRequest(&request);
        request.scene = scene_.get();
        request.camera = shot.camera;
        request.viewport = viewport;
        request.target = _target(shot.width, shot.height);
        request.draw_mode = shot.wireframe ? mjDRAW_MODE_WIREFRAME : mjDRAW_MODE_DEFAULT;
        request.shadows = shot.shadows;
        request.reflections = shot.reflections;
        request.skybox = shot.skybox;
        request.haze = shot.haze && shot.skybox;

        const std::size_t stride = 3*static_cast<std::size_t>(shot.width);
        std::vector<unsigned char> rgb = _render(request);
        _show_hidden_bodies(shot, true);  // the images of the cameras have them
        if (shot.bottom_up)
            for (int y = 0; y < shot.height/2; y++)
                std::swap_ranges(rgb.begin() + y*stride, rgb.begin() + (y + 1)*stride,
                                 rgb.begin() + (shot.height - 1 - y)*stride);
        return rgb;
    }

private:
    const mjModel* m_;
    bool balance_lights_ = false;
    std::vector<float> configured_lights_;  // of _light_values(), in _configure()
    // In this order: they are destroyed from the last one to the context
    mujoco::UniquePtr<mjrfContext> context_{nullptr, nullptr};
    std::map<std::pair<int, int>, mujoco::UniquePtr<mjrfRenderTarget>> targets_;  // by size
    mujoco::UniquePtr<mjrfScene> scene_{nullptr, nullptr};
    mujoco::UniquePtr<mjrfScene> frame_scene_{nullptr, nullptr};  // empty, see _render()
    std::pair<int, int> frame_size_ = {0, 0};
    std::unique_ptr<mujoco::ModelResources> resources_;
    std::unique_ptr<mujoco::ModelLights> lights_;
    mujoco::UniquePtr<mjrfTexture> studio_texture_{nullptr, nullptr};
    mujoco::UniquePtr<mjrfLight> studio_light_{nullptr, nullptr};
    std::vector<mujoco::UniquePtr<mjrfMesh>> relief_meshes_;
    std::map<int, mujoco::UniquePtr<mjrfTexture>> turned_maps_;  // by the texture of the model
    mujoco::UniquePtr<mjrfTexture> white_texture_{nullptr, nullptr};
    std::unique_ptr<mujoco::ModelRenderables> renderables_;
    std::unique_ptr<mujoco::ModelDecorations> decorations_;

    // A geometry or a site whose material has maps (relief, roughness...)
    struct Mapped
    {
        mjtObj object;
        int id, material;
        mjtGeom type;
        const mjtNum* size;
        int mesh_id;                     // -1 if it is not a mesh
        const mjrfMesh* relief = nullptr;  // see Relief.h
        const mjrfTexture* turned_map = nullptr;
        std::shared_ptr<mjrfRenderable> floor = nullptr;  // of an infinite plane, see _update_floor()
        bool floor_in_scene = false;
    };
    std::vector<Mapped> mapped_;
    std::array<int, 4> relief_state_ = {-1, -1, -1, -1};  // what makes MuJoCo set its shapes again

    // A geometry or a site made of glass, or with a map of the kind whose shader is that of the glass. See _find_glass()
    struct Glass
    {
        mjtObj object;
        int id;
        mjtGeom type;
        const mjtNum* size;
        float mesh_thickness = 0;
        bool glass = true;
        const mjrfTexture* roughness = nullptr;
        const mjrfTexture* metallic = nullptr;
    };
    std::vector<Glass> glass_;
    std::map<std::pair<int, int>, mujoco::UniquePtr<mjrfTexture>> channels_;  // by the texture of the model and the channel

    // The mesh of a line, and its data, which Filament can read until the image is complete
    struct LineMesh
    {
        std::vector<Vector> vertices;
        std::vector<Vector> normals;
        std::vector<std::uint32_t> indices;
        mujoco::UniquePtr<mjrfMesh> mesh{nullptr, nullptr};
        mujoco::UniquePtr<mjrfRenderable> renderable{nullptr, nullptr};
    };
    std::vector<std::unique_ptr<LineMesh>> lines_;

    /**
     * @brief _configure sets the options of the scene that the model has (its headlight, and those of its custom
     *        elements filament.*).
     *
     * If the lights of the model have no intensity (they are made for the classic renderer), MuJoCo gives them one, but
     * the headlight is then the strongest one, and there are no shadows: only the strongest directional light has them,
     * and the headlight has none. The lights are balanced here, unless the model has those custom elements.
     */
    void _configure()
    {
        configured_lights_ = _light_values();
        float strongest = 0;  // of the lights with shadows
        for (int i = 0; i < m_->nlight; i++)
        {
            if (m_->light_intensity[i] > 0)
            {
                strongest = 0;
                break;
            }
            if (m_->light_active[i] && m_->light_castshadow[i])
                strongest = std::max(strongest, scene_light / m_->nlight * brightness(m_->light_diffuse + 3*i));
        }
        balance_lights_ = strongest > 0 && mj_name2id(m_, mjOBJ_NUMERIC, "filament.fallback.scene_light_intensity") < 0
                          && mj_name2id(m_, mjOBJ_NUMERIC, "filament.fallback.head_light_intensity") < 0;
        // Only the structure is copied: it is only read, to change the brightness of the headlight
        mjModel model = *m_;
        float (&diffuse)[3] = model.vis.headlight.diffuse;
        const float strength = headlight * (diffuse[0] + diffuse[1] + diffuse[2]) / 3;
        if (balance_lights_ && strength > 0)
            for (float& x : diffuse)
                x *= std::min(0.5f, 0.6f * strongest / strength);
        // An image is all the light around the scene (e.g., that of an environment of the assets): the headlight, which is on by
        // default for the classic renderer, would only remove the shades
        const bool has_image = std::find(m_->light_type, m_->light_type + m_->nlight, mjLIGHT_IMAGE) != m_->light_type + m_->nlight;
        // A headlight that is off keeps its intensity in Filament, and could still take the shadows of the others
        if (!model.vis.headlight.active || has_image)
        {
            model.vis.headlight.active = 1;
            std::fill(diffuse, diffuse + 3, 0.0f);
        }
        mjrf_configureSceneFromModel(scene_.get(), &model);
    }

    /**
     * @brief _light_the_others gives an intensity to the lights without one in a scene where others have it, e.g., a spot
     *        that is added to an environment. MuJoCo only does it if no light has an intensity, and these would be off.
     */
    void _light_the_others()
    {
        if (std::none_of(m_->light_intensity, m_->light_intensity + m_->nlight, [](const float& x) { return x > 0; }))
            return;
        for (int i = 0; i < m_->nlight; i++)
        {
            mjrfLight* light = lights_->GetLight(i);
            if (light && m_->light_intensity[i] <= 0 && m_->light_type[i] != mjLIGHT_IMAGE)
                mjrf_setLightIntensity(light, m_->light_type[i] == mjLIGHT_DIRECTIONAL ? added_sun : added_spot);
        }
    }

    /**
     * @brief _add_studio_light replaces the environment light that MuJoCo gives to the models made for the classic
     *        renderer. That one is brown, and so dim that the sides without light look dirty. The models with lights
     *        for Filament (with an intensity, or an image), or that configure that light, keep theirs.
     */
    void _add_studio_light()
    {
        for (int i = 0; i < m_->nlight; i++)
            if (m_->light_intensity[i] > 0 || m_->light_type[i] == mjLIGHT_IMAGE)
                return;
        for (const char* name : {"filament.fallback.environment_light_intensity",
                                 "filament.fallback.environment_light_diffuse_scale"})
            if (mj_name2id(m_, mjOBJ_NUMERIC, name) >= 0)
                return;
        static const std::vector<unsigned char> image = make_studio_light();  // Filament reads it later: it is kept

        mjrfTextureConfig config;
        mjrf_defaultTextureConfig(&config);
        config.width = 1;
        config.height = 1;
        config.sampler_type = mjTEXTURE_CUBE;
        config.format = mjPIXEL_FORMAT_KTX;
        config.color_space = mjCOLORSPACE_AUTO;
        studio_texture_ = mujoco::CreateTexture(context_.get(), config);
        if (!studio_texture_)
            return;
        mjrfTextureData data;
        mjrf_defaultTextureData(&data);
        data.bytes = image.data();
        data.num_bytes = static_cast<mjtSize>(image.size());
        mjrf_uploadTexture(studio_texture_.get(), &data);

        mjrfLightParams params;
        mjrf_defaultLightParams(&params);
        params.type = mjLIGHT_IMAGE;
        params.texture = studio_texture_.get();
        params.intensity = studio_light;
        params.image_diffuse_scale = studio_diffuse;
        studio_light_ = mujoco::CreateLight(context_.get(), params);
        if (studio_light_)
            mjrf_addSceneLight(scene_.get(), studio_light_.get());  // a scene has only one: the last one
    }

    // The values of the model that _configure() uses, which can change with it loaded (e.g., set_headlight_intensity())
    std::vector<float> _light_values() const
    {
        const auto& light = m_->vis.headlight;
        std::vector<float> values(light.diffuse, light.diffuse + 3);
        values.push_back(static_cast<float>(light.active));
        values.insert(values.end(), m_->light_diffuse, m_->light_diffuse + 3*m_->nlight);
        values.insert(values.end(), m_->light_intensity, m_->light_intensity + m_->nlight);
        for (int i = 0; i < m_->nlight; i++)
            values.push_back(m_->light_active[i] && m_->light_castshadow[i] ? 1.0f : 0.0f);
        return values;
    }

    mujoco::UniquePtr<mjrfTexture> _make_texture(const int& width, const int& height, const int& channels,
                                                 std::vector<unsigned char>&& pixels)
    {
        mjrfTextureConfig config;
        mjrf_defaultTextureConfig(&config);
        config.width = width;
        config.height = height;
        config.sampler_type = mjTEXTURE_2D;
        config.format = channels == 4 ? mjPIXEL_FORMAT_RGBA8 : mjPIXEL_FORMAT_RGB8;
        config.color_space = mjCOLORSPACE_LINEAR;
        auto texture = mujoco::CreateTexture(context_.get(), config);
        if (!texture)
            return texture;
        auto* kept = new std::vector<unsigned char>(std::move(pixels));  // Filament reads it later
        mjrfTextureData data;
        mjrf_defaultTextureData(&data);
        data.bytes = kept->data();
        data.num_bytes = static_cast<mjtSize>(kept->size());
        data.user_data = kept;
        data.release = [](void* user_data) { delete static_cast<std::vector<unsigned char>*>(user_data); };
        mjrf_uploadTexture(texture.get(), &data);
        return texture;
    }

    const mjrfMesh* _make_relief(const Mapped& item)
    {
        auto* kept = new ReliefMesh(make_relief_mesh(m_, item.type, item.size, item.mesh_id));  // Filament reads it later
        mjrfMeshConfig config;
        mjrf_defaultMeshConfig(&config);
        config.num_attributes = 3;
        config.max_vertices = config.max_indices = static_cast<mjtSize>(kept->positions.size());
        config.attributes[0].usage = mjVERTEX_ATTRIBUTE_USAGE_POSITION;
        config.attributes[0].type = mjVERTEX_ATTRIBUTE_TYPE_FLOAT3;
        config.attributes[1].usage = mjVERTEX_ATTRIBUTE_USAGE_TANGENTS;
        config.attributes[1].type = mjVERTEX_ATTRIBUTE_TYPE_FLOAT4;
        config.attributes[2].usage = mjVERTEX_ATTRIBUTE_USAGE_UV;
        config.attributes[2].type = mjVERTEX_ATTRIBUTE_TYPE_FLOAT2;
        config.index_type = kept->positions.size() >= 65535 ? mjINDEX_TYPE_U32 : mjINDEX_TYPE_U16;
        config.primitive_type = mjMESH_PRIMITIVE_TYPE_TRIANGLES;
        mujoco::UniquePtr<mjrfMesh> mesh{nullptr, nullptr};
        if (!kept->positions.empty())
            mesh = mujoco::CreateMesh(context_.get(), config);
        if (!mesh)
        {
            delete kept;
            return nullptr;
        }
        mjrfMeshData data;
        mjrf_defaultMeshData(&data);
        data.vertices[0] = kept->positions.data();
        data.vertices[1] = kept->tangents.data();
        data.vertices[2] = kept->uvs.data();
        data.num_vertices = data.num_indices = config.max_vertices;  // without indices: the vertices in their order
        data.compute_bounds = true;
        data.user_data = kept;
        data.release = [](void* user_data) { delete static_cast<ReliefMesh*>(user_data); };
        mjrf_uploadMesh(mesh.get(), &data);
        relief_meshes_.push_back(std::move(mesh));
        return relief_meshes_.back().get();
    }

    const mjrfTexture* _turn_map(const int& texture)
    {
        const auto it = turned_maps_.find(texture);
        if (it != turned_maps_.end())
            return it->second.get();
        const int channels = m_->tex_nchannel[texture];
        mujoco::UniquePtr<mjrfTexture> turned{nullptr, nullptr};
        mjtByte* bytes = nullptr;
        int width = 0, height = 0;
        if (channels >= 3 && mj_loadTexture(m_, texture, &bytes, &width, &height, nullptr, nullptr, 0) == 0)
        {
            const std::size_t count = static_cast<std::size_t>(width)*height;
            std::vector<unsigned char> pixels(bytes, bytes + count*channels);
            turn_normal_map(pixels.data(), count, channels);
            turned = _make_texture(width, height, channels, std::move(pixels));
        }
        mju_free(bytes);
        return turned_maps_.emplace(texture, std::move(turned)).first->second.get();
    }

    /**
     * @brief _find_mapped finds the geometries and sites whose material has maps, and makes what MuJoCo's renderer needs
     *        to draw them well: see _update_mapped().
     */
    void _find_mapped()
    {
        std::map<int, const mjrfMesh*> meshes;  // many geometries can have the same one
        auto add = [&](const mjtObj& object, const int& id, const int& material, const int& type, const mjtNum* size,
                       const int& mesh) {
            if (material < 0)
                return;
            const int* textures = m_->mat_texid + mjNTEXROLE*material;
            if (std::none_of(textures, textures + mjNTEXROLE, [](const int& texture) { return texture >= 0; }))
                return;
            Mapped item{object, id, material, static_cast<mjtGeom>(type), size, type == mjGEOM_MESH ? mesh : -1};
            const int normal_map = textures[mjTEXROLE_NORMAL];
            if (normal_map < 0 && textures[mjTEXROLE_RGB] >= 0)
                return;  // MuJoCo's renderer draws it well
            if (normal_map >= 0 && has_relief_mesh(item.type))
            {
                if (item.mesh_id < 0)
                    item.relief = _make_relief(item);
                else if (const auto it = meshes.find(item.mesh_id); it != meshes.end())
                    item.relief = it->second;
                else
                    item.relief = meshes[item.mesh_id] = _make_relief(item);
            }
            if (item.relief && item.type == mjGEOM_PLANE && (size[0] <= 0 || size[1] <= 0))
            {
                mjrfRenderableParams params;
                mjrf_defaultRenderableParams(&params);
                params.cast_shadow = false;
                item.floor = mujoco::CreateRenderable(context_.get(), params);
                if (item.floor)
                    mjrf_setRenderableMesh(item.floor.get(), item.relief, 0, 0);
                else
                    item.relief = nullptr;
            }
            if (normal_map >= 0 && !has_relief_mesh(item.type))
                item.turned_map = _turn_map(normal_map);
            mapped_.push_back(item);
        };
        for (int i = 0; i < m_->ngeom; i++)
            add(mjOBJ_GEOM, i, m_->geom_matid[i], m_->geom_type[i], m_->geom_size + 3*i, m_->geom_dataid[i]);
        for (int i = 0; i < m_->nsite; i++)
            add(mjOBJ_SITE, i, m_->site_matid[i], m_->site_type[i], m_->site_size + 3*i, m_->site_dataid[i]);
        if (!mapped_.empty())
            white_texture_ = _make_texture(1, 1, 3, {255, 255, 255});
    }

    /**
     * @brief _update_mapped corrects, after ModelRenderables::Update(), what MuJoCo's renderer does with the maps: it turns
     *        the relief (see Relief.h), and it only repeats the maps if there is also an image with colors.
     */
    void _update_mapped(const Shot& shot)
    {
        if (mapped_.empty())
            return;
        const auto& quality = m_->vis.quality;
        const bool hulls = shot.options.flags[mjVIS_CONVEXHULL];
        const std::array<int, 4> state = {quality.numstacks, quality.numslices, quality.numquads, hulls};
        const bool set_shapes = state != relief_state_;
        relief_state_ = state;
        for (Mapped& item : mapped_)
        {
            mjrfRenderable* renderable = renderables_->GetRenderable(item.object, item.id);
            if (!renderable)
                continue;
            if (set_shapes && item.relief && !item.floor && !(hulls && item.mesh_id >= 0))
            {
                if (item.mesh_id < 0)
                    mjrf_setRenderableGeomMesh(renderable, mjGEOM_BOX, 1, 1, 1);  // the cylinders have three parts
                mjrf_setRenderableMesh(renderable, item.relief, 0, 0);
                const float size[3] = {1, 1, 1};
                mjrf_setRenderableSize(renderable, size);
            }
            mjrfMaterial material;
            mjrf_getRenderableMaterial(renderable, &material);
            if (item.turned_map)
                material.normal_texture = item.turned_map;
            if (!material.color_texture && white_texture_)
            {
                material.color_texture = white_texture_.get();
                _set_repeat(item, material);
            }
            if (item.relief)
                material.reflectance = 0;  // only MuJoCo's planes and boxes can be mirrors
            mjrf_setRenderableMaterial(renderable, &material);
            if (item.floor)
                _update_floor(item, renderable, material, shot);
        }
    }

    /**
     * @brief _find_glass finds the geometries and sites made of glass (SceneBuilder::MATERIAL::CRYSTAL): those are the values
     *        of its material, so it is also found in the XML files of others.
     *
     * MuJoCo's renderer has no glass that refracts, but it chooses the shader with the maps of the material: that of the
     * transparent ones with a map of three values (ORM) is replaced with resources/filament/glass.mat, and the glass gets a
     * white map. What has such a map and is transparent, but is not glass, gets its values in separate maps, which look
     * the same with the shader of the other transparent materials.
     */
    void _find_glass()
    {
        std::map<int, float> meshes;  // many geometries can have the same one
        auto add = [&](const mjtObj& object, const int& id, const int& material, const int& type, const mjtNum* size,
                       const int& mesh) {
            if (material < 0)
                return;
            Glass item{object, id, static_cast<mjtGeom>(type), size};
            item.glass = m_->mat_metallic[material] == 0.0f && m_->mat_roughness[material] == glass_roughness;
            const int packed = m_->mat_texid[mjNTEXROLE*material + mjTEXROLE_ORM];
            if (!item.glass && packed < 0)
                return;
            if (!item.glass)
            {
                item.roughness = _channel(packed, 1);
                item.metallic = _channel(packed, 2);
            }
            else if (type == mjGEOM_MESH && mesh >= 0)
            {
                if (meshes.find(mesh) == meshes.end())
                    meshes[mesh] = mesh_thickness(m_, mesh);
                item.mesh_thickness = meshes[mesh];
            }
            glass_.push_back(item);
        };
        for (int i = 0; i < m_->ngeom; i++)
            add(mjOBJ_GEOM, i, m_->geom_matid[i], m_->geom_type[i], m_->geom_size + 3*i, m_->geom_dataid[i]);
        for (int i = 0; i < m_->nsite; i++)
            add(mjOBJ_SITE, i, m_->site_matid[i], m_->site_type[i], m_->site_size + 3*i, m_->site_dataid[i]);
        if (!glass_.empty() && !white_texture_)
            white_texture_ = _make_texture(1, 1, 3, {255, 255, 255});
    }

    const mjrfTexture* _channel(const int& texture, const int& channel)
    {
        const auto it = channels_.find({texture, channel});
        if (it != channels_.end())
            return it->second.get();
        const int channels = m_->tex_nchannel[texture];
        mujoco::UniquePtr<mjrfTexture> map{nullptr, nullptr};
        mjtByte* bytes = nullptr;
        int width = 0, height = 0;
        if (channels >= 3 && mj_loadTexture(m_, texture, &bytes, &width, &height, nullptr, nullptr, 0) == 0)
        {
            const std::size_t count = static_cast<std::size_t>(width)*height;
            std::vector<unsigned char> pixels(3*count);
            for (std::size_t i = 0; i < pixels.size(); i++)
                pixels[i] = bytes[i/3*channels + channel];
            map = _make_texture(width, height, 3, std::move(pixels));
        }
        mju_free(bytes);
        return channels_.emplace(std::make_pair(texture, channel), std::move(map)).first->second.get();
    }

    void _update_glass()
    {
        for (const Glass& item : glass_)
        {
            mjrfRenderable* renderable = renderables_->GetRenderable(item.object, item.id);
            if (!renderable)
                continue;
            mjrfMaterial material;
            mjrf_getRenderableMaterial(renderable, &material);
            if (material.decor || (material.color[3] >= 1.0f && !material.opacity_texture))
                continue;  // opaque
            if (item.glass)
            {
                if (!material.orm_texture)
                    material.orm_texture = white_texture_.get();
                material.uv_offset[2] = item.type == mjGEOM_MESH ? item.mesh_thickness : shape_thickness(item.type, item.size);
            }
            else if (material.orm_texture && item.roughness && item.metallic)
            {
                material.occlusion_texture = material.orm_texture;  // its first value
                material.roughness_texture = item.roughness;
                material.metallic_texture = item.metallic;
                material.orm_texture = nullptr;
            }
            mjrf_setRenderableMaterial(renderable, &material);
        }
    }

    /**
     * @brief _update_floor draws the relief of an infinite plane. MuJoCo's renderer draws these planes as a flat disk below
     *        the camera, as large as the horizon, but only 1 m thick for the relief, which is lost. This one, with the same
     *        size in the three axes, is drawn on it. The other one is still there, a bit lower, since the haze of the
     *        horizon is placed with it, and it is the one that is seen from below.
     */
    void _update_floor(Mapped& item, mjrfRenderable* plane, mjrfMaterial material, const Shot& shot)
    {
        const bool is_geom = item.object == mjOBJ_GEOM;
        const mjtNum* position = (is_geom ? shot.data_->geom_xpos : shot.data_->site_xpos) + 3*item.id;
        const mjtNum* axes = (is_geom ? shot.data_->geom_xmat : shot.data_->site_xmat) + 9*item.id;
        double camera[3];  // in the frame of the plane
        for (int i = 0; i < 3; i++)
        {
            camera[i] = 0;
            for (int j = 0; j < 3; j++)
                camera[i] += axes[3*j + i]*(shot.camera.pos[j] - position[j]);
        }
        const bool visible = camera[2] > 0 && !is_hidden(shot.hidden, body_of_object(m_, item.object, item.id))
                             && (is_geom || !is_hidden(shot.hidden_sites, item.id))
                             && (is_geom ? shot.options.geomgroup[m_->geom_group[item.id]] && shot.options.flags[mjVIS_STATIC]
                                         : shot.options.sitegroup[m_->site_group[item.id]]);
        if (visible != item.floor_in_scene)
        {
            if (visible)
                mjrf_addSceneRenderable(scene_.get(), item.floor.get());
            else
                mjrf_removeSceneRenderable(scene_.get(), item.floor.get());
            item.floor_in_scene = visible;
        }
        if (!visible)
            return;

        const float radius = 0.7f*shot.camera.frustum_far;  // that of MuJoCo's disk
        const float lower = static_cast<float>(std::min(0.005, 0.1*camera[2]));
        float center[3], lower_position[3], rotation[9];
        double along[2] = {0, 0};  // the place of the center along the axes of the plane, from the origin of the world
        for (int j = 0; j < 3; j++)
        {
            const double p = position[j] + axes[3*j]*camera[0] + axes[3*j + 1]*camera[1];
            center[j] = static_cast<float>(p);
            lower_position[j] = static_cast<float>(position[j] - lower*axes[3*j + 2]);
            for (int i = 0; i < 2; i++)
                along[i] += axes[3*j + i]*p;
        }
        std::copy(axes, axes + 9, rotation);
        const float size[3] = {radius, radius, radius};
        mjrf_setRenderablePose(plane, lower_position, rotation);
        mjrf_setRenderablePose(item.floor.get(), center, rotation);
        mjrf_setRenderableSize(item.floor.get(), size);
        // The image is still while the disk moves, and it is in the same place as in MuJoCo's
        for (int i = 0; i < 2; i++)
        {
            const double repeat = material.uv_scale[i], place = i == 0 ? along[i] : -along[i];
            material.uv_scale[i] = static_cast<float>(radius*repeat);
            material.uv_offset[i] = static_cast<float>(std::fmod((0.5*place - 0.5*radius)*repeat - 0.5, 1.0));
        }
        mjrf_setRenderableMaterial(item.floor.get(), &material);
    }

    // MarkAsSelected only outlines the body itself. Update restores the materials on the next frame.
    void _outline_children(int root)
    {
        // MuJoCo stores a subtree in depth-first order. Stop at the first sibling or ancestor's sibling.
        for (int b = root + 1; b < m_->nbody && m_->body_parentid[b] >= root; b++)
            for (int i = 0; i < m_->body_geomnum[b]; i++)
                if (mjrfRenderable* geom = renderables_->GetRenderable(mjOBJ_GEOM, m_->body_geomadr[b] + i))
                {
                    mjrfMaterial material;
                    mjrf_getRenderableMaterial(geom, &material);
                    material.selected = true;
                    mjrf_setRenderableMaterial(geom, &material);
                }
    }

    /**
     * @brief _show_hidden_bodies takes the hidden bodies of a shot out of the scene, or brings back those that its options show.
     */
    void _show_hidden_bodies(const Shot& shot, const bool& flag)
    {
        if (shot.hidden.empty() && shot.hidden_sites.empty())
            return;
        auto show = [&](const mjtObj& type, const int& id, const int& group, const mjtByte* groups, const bool& enabled) {
            if (!is_hidden(shot.hidden, body_of_object(m_, type, id)) && !(type == mjOBJ_SITE && is_hidden(shot.hidden_sites, id)))
                return;
            if (flag && !(enabled && groups[std::clamp(group, 0, mjNGROUP - 1)]))
                return;
            for (int part = 0; mjrfRenderable* renderable = renderables_->GetRenderable(type, id, part); part++)
            {
                if (flag)
                    mjrf_addSceneRenderable(scene_.get(), renderable);
                else
                    mjrf_removeSceneRenderable(scene_.get(), renderable);
                if (type != mjOBJ_FLEX)
                    break;
            }
        };
        const mjvOption& options = shot.options;
        auto enabled = [&](const int& body) { return m_->body_weldid[body] != 0 || options.flags[mjVIS_STATIC]; };
        for (int i = 0; i < m_->ngeom; i++)
            show(mjOBJ_GEOM, i, m_->geom_group[i], options.geomgroup, enabled(m_->geom_bodyid[i]));
        for (int i = 0; i < m_->nsite; i++)
            show(mjOBJ_SITE, i, m_->site_group[i], options.sitegroup, enabled(m_->site_bodyid[i]));
        for (int i = 0; i < m_->nskin; i++)
            show(mjOBJ_SKIN, i, m_->skin_group[i], options.skingroup, options.flags[mjVIS_SKIN]);
        for (int i = 0; i < m_->nflex; i++)
            show(mjOBJ_FLEX, i, m_->flex_group[i], options.flexgroup, options.flags[mjVIS_FLEXSKIN]);
    }

    // As ModelRenderables::GetMaterial() does it for the images with colors
    void _set_repeat(const Mapped& item, mjrfMaterial& material) const
    {
        const bool round = item.type == mjGEOM_SPHERE || item.type == mjGEOM_CAPSULE || item.type == mjGEOM_CYLINDER;
        const double size[2] = {item.size[0], round ? item.size[0] : item.size[1]};
        const bool infinite = item.type == mjGEOM_PLANE && (size[0] <= 0 || size[1] <= 0);
        const bool projected = item.type == mjGEOM_HFIELD || (item.mesh_id >= 0 && m_->mesh_texcoordadr[item.mesh_id] < 0);
        for (int i = 0; i < 2; i++)
        {
            double scale = m_->mat_texrepeat[2*item.material + i];
            if (!infinite && size[i] > 0)
            {
                if (projected)
                    scale /= size[i];
                if (m_->mat_texuniform[item.material])
                    scale *= size[i];
            }
            material.uv_scale[i] = static_cast<float>(scale);
            if (projected)
                material.uv_offset[i] = -0.5f;
        }
    }

    /**
     * @brief _render renders a request and returns its image.
     *
     * With OpenGL, MuJoCo creates a hidden window as large as the image, and another one when the size changes. On macOS
     * that needs the main thread, and it would happen in each image if the window and the cameras have different sizes. So
     * the size never changes: it is that of the largest screen, given by one pixel of an empty scene, outside the image.
     */
    std::vector<unsigned char> _render(const mjrfRenderRequest& request)
    {
        std::vector<unsigned char> rgb(3*static_cast<std::size_t>(request.viewport.width)*request.viewport.height);
        mjrfReadRequest read;
        mjrf_defaultReadRequest(&read);
        read.target = request.target;
        read.output = rgb.data();
        read.num_bytes = static_cast<mjtSize>(rgb.size());
        if (!uses_opengl)
        {
            mjrf_waitForFrame(context_.get(), mjrf_render(context_.get(), &request, 1, &read, 1));
            return rgb;
        }
        if (frame_size_.first == 0)
            frame_size_ = largest_screen();
        frame_size_.first = std::max(frame_size_.first, request.viewport.width + 1);
        frame_size_.second = std::max(frame_size_.second, request.viewport.height + 1);
        mjrfRenderRequest requests[2] = {request, request};
        requests[0].scene = frame_scene_.get();
        requests[0].viewport = {frame_size_.first - 1, frame_size_.second - 1, 1, 1};
        requests[0].draw_mode = mjDRAW_MODE_DEFAULT;
        requests[0].shadows = requests[0].reflections = requests[0].skybox = requests[0].haze = false;
        requests[0].post_processing = false;
        mjrf_waitForFrame(context_.get(), mjrf_render(context_.get(), requests, 2, &read, 1));
        return rgb;
    }

    mjrfRenderTarget* _target(const int& width, const int& height)
    {
        const auto it = targets_.find({width, height});
        if (it != targets_.end())
            return it->second.get();
        // Some sizes at the same time (the cameras and the window): a window being resized has many
        if (targets_.size() >= 8)
            targets_.clear();
        mjrfRenderTargetConfig config;
        mjrf_defaultRenderTargetConfig(&config);
        config.width = width;
        config.height = height;
        config.color_format = mjPIXEL_FORMAT_RGB8;
        config.depth_format = mjPIXEL_FORMAT_DEPTH32F;
        auto target = mujoco::CreateRenderTarget(context_.get(), config);
        mjrf_resizeRenderTarget(target.get(), width, height);
        return targets_.emplace(std::pair(width, height), std::move(target)).first->second.get();
    }

    void _clear_lines()
    {
        for (const auto& line : lines_)
            if (line->renderable)
                mjrf_removeSceneRenderable(scene_.get(), line->renderable.get());
        for (const auto& line : lines_)
            line->renderable.reset();  // before its mesh
        lines_.clear();
    }

    void _add_lines(const Shot& shot)
    {
        _clear_lines();
        for (const Line& line : shot.lines)
        {
            if (line.points.size() < 6)
                continue;
            auto item = std::make_unique<LineMesh>();
            ribbon(line, shot.camera, shot.height, item->vertices, item->normals, item->indices);

            mjrfMeshConfig config;
            mjrf_defaultMeshConfig(&config);
            config.num_attributes = 2;
            config.max_vertices = static_cast<mjtSize>(item->vertices.size());
            config.max_indices = static_cast<mjtSize>(item->indices.size());
            config.attributes[0].usage = mjVERTEX_ATTRIBUTE_USAGE_POSITION;
            config.attributes[0].type = mjVERTEX_ATTRIBUTE_TYPE_FLOAT3;
            config.attributes[1].usage = mjVERTEX_ATTRIBUTE_USAGE_NORMAL;
            config.attributes[1].type = mjVERTEX_ATTRIBUTE_TYPE_FLOAT3;
            config.index_type = mjINDEX_TYPE_U32;
            config.primitive_type = mjMESH_PRIMITIVE_TYPE_TRIANGLES;
            item->mesh = mujoco::CreateMesh(context_.get(), config);
            if (!item->mesh)
                continue;
            mjrfMeshData data;
            mjrf_defaultMeshData(&data);
            data.vertices[0] = item->vertices.data();
            data.vertices[1] = item->normals.data();
            data.num_vertices = config.max_vertices;
            data.indices = item->indices.data();
            data.num_indices = config.max_indices;
            data.compute_bounds = true;
            mjrf_uploadMesh(item->mesh.get(), &data);

            mjrfRenderableParams params;
            mjrf_defaultRenderableParams(&params);
            item->renderable = mujoco::CreateRenderable(context_.get(), params);
            mjrf_setRenderableMesh(item->renderable.get(), item->mesh.get(), 0, 0);
            mjrfMaterial material;
            mjrf_defaultMaterial(&material);
            material.decor = true;
            std::copy(line.rgba.begin(), line.rgba.end(), material.color);
            mjrf_setRenderableMaterial(item->renderable.get(), &material);
            mjrf_addSceneRenderable(scene_.get(), item->renderable.get());
            lines_.push_back(std::move(item));
        }
    }
};

//--------------------------------------------------------------------------------------------------
// The thread
//--------------------------------------------------------------------------------------------------

std::string FilamentRenderer::unavailable_reason()
{
#ifdef __APPLE__
    static const bool available = has_opengl();
    return available ? "" : "there is no GPU with OpenGL (e.g., in a virtual machine)";
#else
    static const bool has_vulkan = count_vulkan_devices() > 0;
    return has_vulkan ? "" : "there is no device with Vulkan (install the drivers of the GPU, or "
                             "\"sudo apt install mesa-vulkan-drivers\" to render without one)";
#endif
}

void FilamentRenderer::serve_main_thread()
{
#ifdef __APPLE__
    if (pthread_main_np())
        CFRunLoopRunInMode(kCFRunLoopDefaultMode, 0.001, false);
#endif
}

void FilamentRenderer::start()
{
    if (thread_.joinable())
        return;
    const std::string reason = unavailable_reason();
    if (!reason.empty())
        throw std::runtime_error("Filament cannot be used: " + reason + ".");
    auto started = std::make_shared<std::promise<std::string>>();
    std::future<std::string> result = started->get_future();
    finished_ = false;
    thread_ = std::thread([this, started]() {
        _run([&](const std::string& error) { started->set_value(error); });
        finished_ = true;
    });
    if constexpr (needs_main_thread)
        while (result.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready)
            serve_main_thread();
    const std::string error = result.get();
    if (!error.empty())
    {
        thread_.join();
        throw std::runtime_error(error);
    }
}

void FilamentRenderer::stop()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        running_ = false;
    }
    condition_.notify_all();
    if (!thread_.joinable())
        return;
    if constexpr (needs_main_thread)
        while (!finished_)
        {
            serve_main_thread();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    thread_.join();
}

std::unique_ptr<FilamentRenderer::Shot> FilamentRenderer::take_shot(const mjData* d, const mjvOption& options,
                                                                    const mjvCamera& camera)
{
    std::unique_ptr<Shot> shot(new Shot());
    // The lock is held until the state is copied: stop() waits for it, so the model does not change meanwhile
    std::lock_guard<std::mutex> lock(mutex_);
    if (!running_)
        return nullptr;
    if (free_data_.empty())
        shot->data_ = mj_makeData(m_);
    else
    {
        shot->data_ = free_data_.back();
        free_data_.pop_back();
    }
    if (!shot->data_)
        return nullptr;
    mjv_copyData(shot->data_, m_, d);
    shot->model_count_ = model_count_;
    shot->options = options;
    mjv_defaultPerturb(&shot->perturb);
    shot->model_camera_ = camera;
    shot->camera = mjv_camera2GLCamera(m_, d, &camera);
    fit_near_plane(shot->camera, camera, has_environment(m_));
    return shot;
}

void FilamentRenderer::render(std::unique_ptr<Shot> shot, Callback callback)
{
    if (shot && shot->width > 0 && shot->height > 0)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (running_ && shot->model_count_ == model_count_)
        {
            jobs_.push_back({std::move(shot), std::move(callback)});
            condition_.notify_all();
            return;
        }
    }
    callback({});
}

std::vector<unsigned char> FilamentRenderer::render_now(std::unique_ptr<Shot> shot)
{
    std::promise<std::vector<unsigned char>> image;
    std::future<std::vector<unsigned char>> result = image.get_future();
    render(std::move(shot), [&](std::vector<unsigned char>&& rgb) { image.set_value(std::move(rgb)); });
    return result.get();
}

/**
 * @brief _run is the thread of Filament.
 * @param started Called once, with an error if the scene could not be created.
 */
void FilamentRenderer::_run(const std::function<void(const std::string&)>& started)
{
    std::unique_ptr<Scene> scene;
    try
    {
        scene = std::make_unique<Scene>(m_);
    }
    catch (const std::exception& e)
    {
        started(e.what());
        return;
    }
    {
        std::lock_guard<std::mutex> lock(mutex_);
        running_ = true;
        model_count_++;
    }
    started("");

    std::unique_lock<std::mutex> lock(mutex_);
    while (true)
    {
        condition_.wait(lock, [&]() { return !running_ || !jobs_.empty(); });
        if (!running_)
            break;
        Job job = std::move(jobs_.front());
        jobs_.pop_front();
        lock.unlock();
        std::vector<unsigned char> rgb = scene->render(*job.shot);
        job.callback(std::move(rgb));
        lock.lock();
        free_data_.push_back(std::exchange(job.shot->data_, nullptr));
    }
    std::deque<Job> discarded;
    discarded.swap(jobs_);
    for (mjData* data : free_data_)
        mj_deleteData(data);
    free_data_.clear();
    lock.unlock();
    for (Job& job : discarded)
        job.callback({});
}

}  // namespace mujoco_stage
