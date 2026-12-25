/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

#include "DQ_MujocoStudioLight.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <locale>
#include <numbers>
#include <sstream>
#include <string>

namespace DQ_robotics_extensions
{

namespace
{

using Vector = std::array<float, 3>;

constexpr float pi = std::numbers::pi_v<float>;
constexpr int base_size = 128;  // of the sides of the cube, in pixels
constexpr int levels = 5;       // from 128 to 8 pixels

float dot(const Vector& a, const Vector& b) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }

Vector cross(const Vector& a, const Vector& b)
{
    return {a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]};
}

Vector normalized(const Vector& a)
{
    const float norm = std::sqrt(dot(a, a));
    return {a[0]/norm, a[1]/norm, a[2]/norm};
}

float smoothstep(const float& from, const float& to, const float& x)
{
    const float t = std::clamp((x - from)/(to - from), 0.0f, 1.0f);
    return t*t*(3 - 2*t);
}

/** @brief A rectangular lamp that looks at the center of the room. The sizes are those seen at a distance of 1. */
struct SoftBox
{
    Vector direction;  // to its center
    float half_width;
    float half_height;
    float brightness;
};

/** @brief studio returns the color that the room has in a direction (x to the front, y to the left, z up). */
Vector studio(const Vector& d)
{
    static const std::array<SoftBox, 4> boxes = [] {
        std::array<SoftBox, 4> b = {{
            {{0.25f, 0.15f, 1.0f}, 0.75f, 0.45f, 3.5f},  // the ceiling
            {{0.55f, 1.0f, 0.45f}, 0.22f, 0.75f, 2.5f},  // the sides
            {{0.45f, -1.0f, 0.40f}, 0.22f, 0.75f, 2.5f},
            {{-1.0f, 0.10f, 0.55f}, 0.60f, 0.20f, 2.5f}  // the back
        }};
        for (SoftBox& box : b)
            box.direction = normalized(box.direction);
        return b;
    }();

    // The room: the floor is darker than the ceiling
    const float gray = d[2] < 0 ? 0.42f - 0.17f*smoothstep(0, -0.8f, d[2]) : 0.42f + 0.33f*smoothstep(0, 0.9f, d[2]);
    float lamps = 0;
    for (const SoftBox& box : boxes)
    {
        const float depth = dot(d, box.direction);
        if (depth <= 0.05f)
            continue;
        const Vector side = normalized(cross({0, 0, 1}, box.direction));
        const Vector up = cross(box.direction, side);
        const float x = std::abs(dot(d, side))/depth;
        const float y = std::abs(dot(d, up))/depth;
        constexpr float edge = 0.06f;
        lamps += box.brightness*(1 - smoothstep(box.half_width - edge, box.half_width + edge, x))
                               *(1 - smoothstep(box.half_height - edge, box.half_height + edge, y));
    }
    return {0.97f*gray + lamps, 0.99f*gray + lamps, 1.04f*gray + lamps};
}

/** @brief environment is studio() with the axes of Filament (y up). */
Vector environment(const Vector& d) { return studio({d[0], -d[2], d[1]}); }

/** @brief cube_direction returns the direction of a pixel of a cube map: faces +x, -x, +y, -y, +z and -z. */
Vector cube_direction(const int& face, const float& column, const float& row, const int& size)
{
    const float s = 2*(column + 0.5f)/size - 1;
    const float t = 2*(row + 0.5f)/size - 1;
    switch (face)
    {
    case 0: return normalized({1, -t, -s});
    case 1: return normalized({-1, -t, s});
    case 2: return normalized({s, 1, t});
    case 3: return normalized({s, -1, -t});
    case 4: return normalized({s, -t, 1});
    default: return normalized({-s, -t, -1});
    }
}

/** @brief reflection returns what a material reflects in a direction: the mean of the lobe GGX of its roughness. */
Vector reflection(const Vector& d, const float& perceptual_roughness, const int& samples)
{
    if (perceptual_roughness <= 0)
        return environment(d);
    const float alpha = perceptual_roughness*perceptual_roughness;
    const Vector a = normalized(cross(std::abs(d[1]) < 0.9f ? Vector{0, 1, 0} : Vector{1, 0, 0}, d));
    const Vector b = cross(d, a);
    Vector sum = {0, 0, 0};
    float weights = 0;
    for (int i = 0; i < samples; i++)
    {
        const float u = (i + 0.5f)/samples;
        const float angle = 2*pi*std::fmod(i*0.61803399f, 1.0f);
        const float cos2 = (1 - u)/(1 + (alpha*alpha - 1)*u);
        const float cos = std::sqrt(cos2), sin = std::sqrt(1 - cos2);
        const float weight = 2*cos2 - 1;  // the cosine between the light and the normal
        if (weight <= 0)
            continue;
        const float x = 2*cos*sin*std::cos(angle), y = 2*cos*sin*std::sin(angle);
        const Vector color = environment({x*a[0] + y*b[0] + weight*d[0], x*a[1] + y*b[1] + weight*d[1],
                                          x*a[2] + y*b[2] + weight*d[2]});
        for (int k = 0; k < 3; k++)
            sum[k] += weight*color[k];
        weights += weight;
    }
    return {sum[0]/weights, sum[1]/weights, sum[2]/weights};
}

/** @brief pack_float returns a positive number as a float with 5 bits of exponent (for R11F_G11F_B10F). */
std::uint32_t pack_float(const float& value, const int& mantissa_bits)
{
    if (!(value > 6.2e-5f))
        return 0;
    const std::uint32_t bits = std::bit_cast<std::uint32_t>(std::min(value, 60000.0f));
    return (bits - (112u << 23)) >> (23 - mantissa_bits);
}

std::uint32_t pack(const Vector& color)
{
    return pack_float(color[0], 6) | pack_float(color[1], 6) << 11 | pack_float(color[2], 5) << 22;
}

/** @brief diffuse_light returns the spherical harmonics (three bands) of the light that a diffuse surface receives. */
std::array<Vector, 9> diffuse_light()
{
    std::array<Vector, 9> sh{};
    constexpr int size = 32;
    for (int face = 0; face < 6; face++)
        for (int row = 0; row < size; row++)
            for (int column = 0; column < size; column++)
            {
                const Vector d = cube_direction(face, column, row, size);
                const float cosine = std::max({std::abs(d[0]), std::abs(d[1]), std::abs(d[2])});
                const float solid_angle = 4.0f/(size*size)*cosine*cosine*cosine;
                const Vector color = environment(d);
                const auto [x, y, z] = d;
                const float basis[9] = {1, y, z, x, x*y, y*z, 3*z*z - 1, x*z, x*x - y*y};
                // The square of the constant of each function, by the convolution with the cosine
                constexpr float scale[9] = {1/(4*pi), 1/(2*pi), 1/(2*pi), 1/(2*pi), 15/(16*pi), 15/(16*pi), 5/(64*pi),
                                            15/(16*pi), 15/(64*pi)};
                for (int i = 0; i < 9; i++)
                    for (int k = 0; k < 3; k++)
                        sh[i][k] += scale[i]*basis[i]*color[k]*solid_angle;
            }
    return sh;
}

void append(std::vector<unsigned char>& file, const void* data, const std::size_t& size)
{
    const unsigned char* bytes = static_cast<const unsigned char*>(data);
    file.insert(file.end(), bytes, bytes + size);
}

void append(std::vector<unsigned char>& file, const std::uint32_t& value) { append(file, &value, sizeof(value)); }

}  // namespace

std::vector<unsigned char> make_studio_light()
{
    std::string harmonics;
    for (const Vector& c : diffuse_light())
    {
        std::ostringstream line;
        line.imbue(std::locale::classic());
        line << c[0] << ' ' << c[1] << ' ' << c[2] << '\n';
        harmonics += line.str();
    }

    // The metadata: a key and its value, both ended with a zero, and padded to 4 bytes
    std::string entry = std::string("sh") + '\0' + harmonics + '\0';
    const std::uint32_t entry_size = static_cast<std::uint32_t>(entry.size());
    entry.resize((entry.size() + 3)/4*4, '\0');

    std::vector<unsigned char> file;
    constexpr unsigned char identifier[12] = {0xAB, 'K', 'T', 'X', ' ', '1', '1', 0xBB, '\r', '\n', 0x1A, '\n'};
    append(file, identifier, sizeof(identifier));
    constexpr std::uint32_t r11f_g11f_b10f = 0x8C3A, rgb = 0x1907;
    for (const std::uint32_t& value : {0x04030201u, r11f_g11f_b10f, 1u, rgb, r11f_g11f_b10f, r11f_g11f_b10f,
                                       std::uint32_t(base_size), std::uint32_t(base_size), 0u, 0u, 6u,
                                       std::uint32_t(levels), std::uint32_t(4 + entry.size())})
        append(file, value);
    append(file, entry_size);
    append(file, entry.data(), entry.size());

    for (int level = 0; level < levels; level++)
    {
        const int size = base_size >> level;
        // The roughness that Filament reads from this image
        const float roughness = 1 - std::sqrt(1 - static_cast<float>(level)/(levels - 1));
        append(file, static_cast<std::uint32_t>(4*size*size));  // of each face
        for (int face = 0; face < 6; face++)
            for (int row = 0; row < size; row++)
                for (int column = 0; column < size; column++)
                    append(file, pack(reflection(cube_direction(face, column, row, size), roughness, 32 << level)));
    }
    return file;
}

}  // namespace DQ_robotics_extensions
