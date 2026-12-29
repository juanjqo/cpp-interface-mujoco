/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "Particles.h"
#include "GLFW/glfw3.h"  // the OpenGL 1.1 functions
#include <algorithm>
#include <cmath>

namespace mujoco_stage
{

namespace
{

using Vector = Particles::Vector;

constexpr std::size_t MAX_PUFFS = 3000;
constexpr std::size_t MAX_SPARKS = 3000;
constexpr std::size_t MAX_BURSTS = 1000;      // that wait for a frame, e.g., while the window is not drawn
constexpr float MIN_PUFFS_PER_SECOND = 15;    // faint smoke has fewer puffs, but not so few that they are seen one by one
constexpr float MAX_PUFFS_PER_SECOND = 55;
constexpr float MAX_OPACITY = 0.65f;          // of a puff
constexpr float MAX_SPARKS_PER_BURST = 100;
constexpr double MAX_TIME_PER_FRAME = 0.5;    // more than this is a jump, e.g., in a recording
constexpr float MAX_STEP = 0.02f;
constexpr float FLASH_DURATION = 0.04f;
constexpr float PI = 3.14159265f;

Vector operator+(const Vector& a, const Vector& b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
Vector operator-(const Vector& a, const Vector& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vector operator*(const float& s, const Vector& a) { return {s*a[0], s*a[1], s*a[2]}; }
float dot(const Vector& a, const Vector& b) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }
float norm(const Vector& a) { return std::sqrt(dot(a, a)); }
Vector cross(const Vector& a, const Vector& b)
{
    return {a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]};
}

// A corner of an image that faces the camera, as OpenGL reads it
struct Vertex
{
    float position[3];
    float uv[2];
    GLubyte rgba[4];
};

GLubyte byte(const float& value) { return static_cast<GLubyte>(255*std::clamp(value, 0.0f, 1.0f) + 0.5f); }

void add_quad(std::vector<Vertex>& vertices, const Vector& center, const Vector& x, const Vector& y,
              const std::array<float, 4>& rgba)
{
    static constexpr float CORNERS[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
    for (const auto& c : CORNERS)
    {
        const Vector p = center + c[0]*x + c[1]*y;
        vertices.push_back({{p[0], p[1], p[2]}, {0.5f + 0.5f*c[0], 0.5f + 0.5f*c[1]},
                            {byte(rgba[0]), byte(rgba[1]), byte(rgba[2]), byte(rgba[3])}});
    }
}

void draw_quads(const std::vector<Vertex>& vertices)
{
    if (vertices.empty())
        return;
    glVertexPointer(3, GL_FLOAT, sizeof(Vertex), vertices.data()->position);
    glTexCoordPointer(2, GL_FLOAT, sizeof(Vertex), vertices.data()->uv);
    glColorPointer(4, GL_UNSIGNED_BYTE, sizeof(Vertex), vertices.data()->rgba);
    glDrawArrays(GL_QUADS, 0, static_cast<GLsizei>(vertices.size()));
}

constexpr int TEXTURE_SIZE = 128;

/**
 * @brief make_texture makes the image of the particles, only with opacity. Its left half is a puff of smoke: noise that vanishes
 *        towards the border. Its right half is a round glow.
 */
GLuint make_texture()
{
    std::mt19937 generator(7);
    std::uniform_real_distribution<float> random(0, 1);
    constexpr int N = 32;
    std::vector<float> grid(N*N);
    for (float& value : grid)
        value = random(generator);
    auto noise = [&grid](const float& x, const float& y) {
        const int i = static_cast<int>(x), j = static_cast<int>(y);
        auto smooth = [](const float& t) { return t*t*(3 - 2*t); };
        const float u = smooth(x - i), v = smooth(y - j);
        auto at = [&grid](const int& a, const int& b) { return grid[(b % N)*N + a % N]; };
        return (1 - v)*((1 - u)*at(i, j) + u*at(i + 1, j)) + v*((1 - u)*at(i, j + 1) + u*at(i + 1, j + 1));
    };

    std::vector<GLubyte> pixels(2*TEXTURE_SIZE*TEXTURE_SIZE);
    for (int row = 0; row < TEXTURE_SIZE; row++)
        for (int column = 0; column < TEXTURE_SIZE; column++)
        {
            const float x = (column + 0.5f)/TEXTURE_SIZE, y = (row + 0.5f)/TEXTURE_SIZE;
            const float r = std::hypot(2*x - 1, 2*y - 1);
            const float inside = std::max(0.0f, 1 - r);
            const float clouds = 0.55f*noise(4*x, 4*y) + 0.3f*noise(8*x + 9, 8*y + 5) + 0.15f*noise(16*x + 3, 16*y + 11);
            const float body = std::clamp(1.6f*inside, 0.0f, 1.0f);
            const float puff = body*body*(3 - 2*body)*std::clamp(3.2f*(clouds - 0.32f), 0.0f, 1.0f);
            pixels[row*2*TEXTURE_SIZE + column] = byte(puff);
            pixels[row*2*TEXTURE_SIZE + TEXTURE_SIZE + column] = byte(inside*inside*inside);
        }

    GLuint texture = 0;
    glGenTextures(1, &texture);
    glBindTexture(GL_TEXTURE_2D, texture);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glPushClientAttrib(GL_CLIENT_PIXEL_STORE_BIT);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_ALPHA, 2*TEXTURE_SIZE, TEXTURE_SIZE, 0, GL_ALPHA, GL_UNSIGNED_BYTE, pixels.data());
    glPopClientAttrib();
    return texture;
}

// The halves of the texture, without the pixels of the other one
void use_half(std::vector<Vertex>& vertices, const std::size_t& first, const bool& glow)
{
    constexpr float MARGIN = 1.0f/TEXTURE_SIZE;
    for (std::size_t i = first; i < vertices.size(); i++)
        vertices[i].uv[0] = 0.5f*(MARGIN + (1 - 2*MARGIN)*vertices[i].uv[0]) + (glow ? 0.5f : 0.0f);
}

// A spark cools down: almost white, yellow, orange and dark red
std::array<float, 3> spark_color(const float& age)
{
    static constexpr float COLORS[4][3] = {{1.0f, 0.95f, 0.75f}, {1.0f, 0.78f, 0.25f}, {1.0f, 0.45f, 0.08f}, {0.7f, 0.12f, 0.03f}};
    const float t = 3*std::clamp(age, 0.0f, 0.999f);
    const int i = static_cast<int>(t);
    std::array<float, 3> color;
    for (int k = 0; k < 3; k++)
        color[k] = COLORS[i][k] + (t - i)*(COLORS[i + 1][k] - COLORS[i][k]);
    return color;
}

}  // namespace

//--------------------------------------------------------------------------------------------------
// Called by the program
//--------------------------------------------------------------------------------------------------

bool Particles::add_smoke(const std::string& name, const Smoke& smoke)
{
    std::lock_guard<std::mutex> lock(mutex_);
    return smokes_.try_emplace(name, smoke).second;
}

bool Particles::set_smoke_intensity(const std::string& name, const float& intensity)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = smokes_.find(name);
    if (it == smokes_.end())
        return false;
    it->second.intensity = intensity;
    return true;
}

bool Particles::set_smoke_enabled(const std::string& name, const bool& flag)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = smokes_.find(name);
    if (it == smokes_.end())
        return false;
    it->second.enabled = flag;
    return true;
}

bool Particles::remove_smoke(const std::string& name)
{
    std::lock_guard<std::mutex> lock(mutex_);
    return smokes_.erase(name) > 0;
}

std::map<std::string, Particles::Smoke> Particles::smokes()
{
    std::lock_guard<std::mutex> lock(mutex_);
    return smokes_;
}

void Particles::update_sources(const std::function<bool(Smoke&)>& update)
{
    std::lock_guard<std::mutex> lock(mutex_);
    std::erase_if(smokes_, [&update](auto& s) { return !update(s.second); });
}

void Particles::emit_sparks(const Vector& position, const Vector& direction, const float& intensity, const float& speed)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (intensity > 0 && bursts_.size() < MAX_BURSTS)
        bursts_.push_back({position, (1/norm(direction))*direction, intensity, speed});
}

//--------------------------------------------------------------------------------------------------
// Viewer thread
//--------------------------------------------------------------------------------------------------

void Particles::update(const mjModel* m, const mjData* d, const std::function<const mjtNum*(const Smoke&)>& position_of)
{
    const double elapsed = d->time - time_;
    time_ = d->time;
    std::lock_guard<std::mutex> lock(mutex_);
    if (elapsed < 0 || elapsed > MAX_TIME_PER_FRAME)
    {
        puffs_.clear();
        sparks_.clear();
        flashes_.clear();
        for (auto& [name, smoke] : smokes_)
            smoke.placed = false;
    }
    else if (elapsed > 0)
    {
        for (auto& [name, smoke] : smokes_)
            _emit_smoke(smoke, position_of(smoke), static_cast<float>(elapsed));
        const int steps = static_cast<int>(std::ceil(elapsed/MAX_STEP));
        const float dt = static_cast<float>(elapsed/steps);
        for (int i = 0; i < steps; i++)
        {
            _move_smoke(dt);
            _move_sparks(m, d, dt);
        }
    }
    for (const Burst& burst : bursts_)
        _emit(burst);
    bursts_.clear();
}

void Particles::_emit(const Burst& burst)
{
    // Any two directions that are perpendicular to that of the sparks
    const Vector& z = burst.direction;
    Vector x = cross(z, std::abs(z[2]) < 0.9f ? Vector{0, 0, 1} : Vector{1, 0, 0});
    x = (1/norm(x))*x;
    const Vector y = cross(z, x);
    const int count = std::max(1, static_cast<int>(std::lround(MAX_SPARKS_PER_BURST*burst.intensity)));
    for (int i = 0; i < count && sparks_.size() < MAX_SPARKS; i++)
    {
        const float angle = _random(0, 2*PI), tilt = 1.1f*std::sqrt(_random(0, 1));
        const Vector direction = std::cos(tilt)*z + std::sin(tilt)*(std::cos(angle)*x + std::sin(angle)*y);
        const float speed = burst.speed*_random(0.3f, 1.0f);
        sparks_.push_back({burst.position, speed*direction, 0, _random(0.25f, 0.9f), 0.8f + 0.7f*burst.intensity, 0});
    }
    flashes_.push_back({burst.position, (0.035f + 0.06f*burst.intensity)*std::sqrt(burst.speed)*_random(0.7f, 1.3f), 0});
}

void Particles::_emit_smoke(Smoke& smoke, const mjtNum* position, const float& dt)
{
    if (!position)  // the source was removed
    {
        smoke.placed = false;
        return;
    }
    const Vector now = {static_cast<float>(position[0]), static_cast<float>(position[1]), static_cast<float>(position[2])};
    const Vector before = smoke.placed ? smoke.position : now;
    smoke.position = now;
    smoke.placed = true;
    if (!smoke.enabled || smoke.intensity <= 0)
    {
        smoke.pending = 0;
        return;
    }
    smoke.pending += (MIN_PUFFS_PER_SECOND + smoke.intensity*(MAX_PUFFS_PER_SECOND - MIN_PUFFS_PER_SECOND))*dt;
    for (; smoke.pending >= 1; smoke.pending -= 1)
    {
        if (puffs_.size() >= MAX_PUFFS)
            continue;
        Puff puff;
        puff.position = before + _random(0, 1)*(now - before);  // along what the source moved in this frame
        puff.velocity = {_random(-0.03f, 0.03f), _random(-0.03f, 0.03f), _random(0.2f, 0.35f)};
        const float shade = _random(0.85f, 1.1f);
        for (int k = 0; k < 3; k++)
            puff.rgba[k] = shade*smoke.rgb[k];
        puff.rgba[3] = MAX_OPACITY*smoke.intensity;
        puff.size = smoke.size*_random(0.8f, 1.2f);
        puff.age = 0;
        puff.duration = smoke.duration*_random(0.7f, 1.3f);
        puff.angle = _random(0, 2*PI);
        puff.spin = _random(-0.6f, 0.6f);
        puff.phase = _random(0, 0.6f);
        puffs_.push_back(puff);
    }
}

void Particles::_move_smoke(const float& dt)
{
    const float time = static_cast<float>(std::fmod(time_, 1000.0));
    for (Puff& p : puffs_)
    {
        // The hot air rises, and waves that depend on the place and on the time bend it more and more
        const float turbulence = 0.35f*std::min(1.0f, p.age);
        const Vector air = {turbulence*std::sin(5*p.position[2] + 1.3f*time + p.phase),
                            turbulence*std::sin(4*p.position[2] + 1.7f*time + 2 + p.phase),
                            0.3f};
        p.velocity = p.velocity + std::min(1.0f, 1.5f*dt)*(air - p.velocity);
        p.position = p.position + dt*p.velocity;
        p.angle += dt*p.spin;
        p.age += dt;
    }
    std::erase_if(puffs_, [](const Puff& p) { return p.age >= p.duration; });
}

void Particles::_move_sparks(const mjModel* m, const mjData* d, const float& dt)
{
    const Vector gravity = {static_cast<float>(m->opt.gravity[0]), static_cast<float>(m->opt.gravity[1]),
                            static_cast<float>(m->opt.gravity[2])};
    for (Spark& s : sparks_)
    {
        s.age += dt;
        s.velocity = s.velocity + dt*gravity;
        s.velocity = (1 - std::min(1.0f, 0.8f*dt))*s.velocity;  // the air
        const Vector step = dt*s.velocity;
        // It bounces on what it finds in its way, as it is now
        const mjtNum from[3] = {s.position[0], s.position[1], s.position[2]};
        const mjtNum way[3] = {step[0], step[1], step[2]};
        mjtNum normal[3] = {0, 0, 0};
        const mjtNum distance = norm(step) > 1e-6f ? mj_ray(m, d, from, way, nullptr, 1, -1, nullptr, normal) : -1;
        Vector n = {static_cast<float>(normal[0]), static_cast<float>(normal[1]), static_cast<float>(normal[2])};
        // A spark that starts inside an object (e.g., the tool that makes it) leaves it
        if (distance < 0 || distance > 1 || dot(n, step) >= 0)
        {
            s.position = s.position + step;
            continue;
        }
        s.position = s.position + static_cast<float>(distance)*step + 0.001f*n;
        s.velocity = s.velocity - (1 + _random(0.2f, 0.5f))*dot(s.velocity, n)*n;
        s.velocity = _random(0.4f, 0.8f)*s.velocity;
        s.bounces++;
    }
    std::erase_if(sparks_, [](const Spark& s) { return s.age >= s.duration || s.bounces > 4; });
    for (Flash& f : flashes_)
        f.age += dt;
    std::erase_if(flashes_, [](const Flash& f) { return f.age >= FLASH_DURATION; });
}

void Particles::draw(const mjvScene& scn)
{
    // The views of the depth and of the segmentation replace the colors of the scene
    if ((puffs_.empty() && sparks_.empty() && flashes_.empty()) || scn.flags[mjRND_DEPTH] || scn.flags[mjRND_SEGMENT])
        return;

    Vector eye, forward, up;
    for (int k = 0; k < 3; k++)
    {
        eye[k] = 0.5f*(scn.camera[0].pos[k] + scn.camera[1].pos[k]);
        forward[k] = scn.camera[0].forward[k];
        up[k] = scn.camera[0].up[k];
    }
    const Vector right = cross(forward, up);

    glPushAttrib(GL_ENABLE_BIT | GL_CURRENT_BIT | GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_POLYGON_BIT | GL_LIGHTING_BIT
                 | GL_TEXTURE_BIT);
    glPushClientAttrib(GL_CLIENT_VERTEX_ARRAY_BIT);
    if (!texture_)
        texture_ = make_texture();
    glDisable(GL_LIGHTING);
    glDisable(GL_FOG);
    glDisable(GL_CULL_FACE);
    glDisable(GL_ALPHA_TEST);
    glDisable(GL_TEXTURE_CUBE_MAP);
    for (const GLenum coordinate : {GL_TEXTURE_GEN_S, GL_TEXTURE_GEN_T, GL_TEXTURE_GEN_R, GL_TEXTURE_GEN_Q})
        glDisable(coordinate);
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, texture_);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    glShadeModel(GL_SMOOTH);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);  // also in the wireframe view
    glEnable(GL_BLEND);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_GEQUAL);  // the depth of MuJoCo is reversed: the nearest has the greatest value
    glDepthMask(GL_FALSE);
    glDisableClientState(GL_NORMAL_ARRAY);
    glEnableClientState(GL_VERTEX_ARRAY);
    glEnableClientState(GL_COLOR_ARRAY);
    glEnableClientState(GL_TEXTURE_COORD_ARRAY);
    glMatrixMode(GL_TEXTURE);
    glPushMatrix();
    glLoadIdentity();

    // An image that crosses an object would show the line where they meet. So it is drawn nearer to the camera, by what it
    // measures, and smaller, so that it looks the same
    auto towards_eye = [&eye](const Vector& position, const float& size, float& scale) {
        const Vector to_eye = eye - position;
        const float distance = norm(to_eye);
        const float moved = std::min(size, 0.5f*distance);
        scale = distance > 0 ? 1 - moved/distance : 1;
        return position + (distance > 0 ? moved/distance : 0)*to_eye;
    };

    // The smoke, from the farthest puff to the nearest one
    std::sort(puffs_.begin(), puffs_.end(), [&forward](const Puff& a, const Puff& b) {
        return dot(forward, a.position) > dot(forward, b.position);
    });
    std::vector<Vertex> vertices;
    vertices.reserve(4*(puffs_.size() + 2*sparks_.size() + 2*flashes_.size()));
    for (const Puff& p : puffs_)
    {
        const float t = p.age/p.duration;
        const float size = p.size*(1 + 6*std::sqrt(t)*t + 2*t);
        std::array<float, 4> rgba = p.rgba;
        rgba[3] *= std::min(1.0f, 12*t)*std::pow(1 - t, 1.5f);
        float scale;
        const Vector center = towards_eye(p.position, size, scale);
        const float c = scale*size*std::cos(p.angle), s = scale*size*std::sin(p.angle);
        add_quad(vertices, center, c*right + s*up, c*up - s*right, rgba);
    }
    use_half(vertices, 0, false);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    draw_quads(vertices);

    // The sparks: a line along what each one moves in a moment. They cover what is behind, so that they are also seen in front
    // of something white, and then their glow adds light
    vertices.clear();
    std::vector<Vertex> glow;
    glow.reserve(4*(sparks_.size() + flashes_.size()));
    for (const Spark& spark : sparks_)
    {
        const float t = spark.age/spark.duration;
        const std::array<float, 3> color = spark_color(t);
        const float alpha = std::min(1.0f, 3*(1 - t));
        const Vector to_eye = eye - spark.position;
        const float width = spark.width*std::max(0.0015f, 0.0012f*norm(to_eye));  // not thinner than about a pixel
        Vector along = 0.5f*0.02f*spark.velocity;
        Vector side = cross(along, to_eye);
        if (norm(side) < 1e-9f || norm(along) < width)
        {
            along = width*up;
            side = right;
        }
        side = (width/norm(side))*side;
        const Vector center = spark.position - along;
        add_quad(vertices, center, along + (width/norm(along))*along, side, {color[0], color[1], color[2], alpha});
        add_quad(glow, spark.position, 5*width*right, 5*width*up, {color[0], 0.6f*color[1], 0.4f*color[2], 0.35f*alpha});
    }
    for (const Flash& f : flashes_)
    {
        const float alpha = 1 - f.age/FLASH_DURATION;
        float scale;
        const Vector center = towards_eye(f.position, 4*f.size, scale);
        add_quad(glow, center, 2.2f*scale*f.size*right, 2.2f*scale*f.size*up, {0.45f, 0.65f, 1.0f, 0.45f*alpha});
        add_quad(glow, center, 0.6f*scale*f.size*right, 0.6f*scale*f.size*up, {1, 1, 1, alpha});
    }
    use_half(vertices, 0, true);
    use_half(glow, 0, true);
    draw_quads(vertices);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE);
    draw_quads(glow);

    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);
    glPopClientAttrib();
    glPopAttrib();
}

void Particles::free_textures()
{
    if (texture_)
        glDeleteTextures(1, &texture_);
    texture_ = 0;
}

}  // namespace mujoco_stage
