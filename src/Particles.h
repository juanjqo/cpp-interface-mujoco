/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the smoke and the sparks of the viewer (add_smoke() and emit_sparks()).

#pragma once
#include "mujoco_stage/Simulator.h"
#include "mujoco/mujoco.h"
#include <array>
#include <functional>
#include <map>
#include <mutex>
#include <random>
#include <string>
#include <vector>

namespace mujoco_stage
{

/**
 * @brief Particles moves and draws the smoke and the sparks. They are only drawn: they push nothing, and no sensor sees them.
 *
 * They move with the time of the simulation, so they stop when it is paused. If the time jumps (e.g., a reset), they start again.
 * The program can call the functions of the first group from any thread, and the viewer thread calls the others.
 */
class Particles
{
public:
    using Vector = std::array<float, 3>;

    // Where smoke comes out
    struct Smoke
    {
        std::string source_name;
        Simulator::TRAIL_SOURCE source = Simulator::TRAIL_SOURCE::BODY;
        float size = 0.04f;  // of the puffs when they come out: they grow
        float duration = 2.5f;
        float intensity = 0.4f;  // from 0 to 1
        std::array<float, 3> rgb{};
        bool enabled = true;
        // Of the viewer thread
        bool placed = false;
        Vector position{};  // of the source in the last frame
        float pending = 0;  // fraction of the next puff
    };

    bool add_smoke(const std::string& name, const Smoke& smoke);  // false if the name is used
    bool set_smoke_intensity(const std::string& name, const float& intensity);  // false if it does not exist
    bool set_smoke_enabled(const std::string& name, const bool& flag);  // false if it does not exist
    bool remove_smoke(const std::string& name);
    std::map<std::string, Smoke> smokes();
    void update_sources(const std::function<bool(Smoke&)>& update);  // removes the smoke for which it returns false
    void emit_sparks(const Vector& position, const Vector& direction, const float& intensity, const float& speed);

    /**
     * @brief update moves the particles to the time of the data. The caller must hold the physics lock: the sparks bounce on the
     *        geometries of the model.
     * @param position_of returns where the source of a smoke is, or nullptr if it does not exist.
     */
    void update(const mjModel* m, const mjData* d, const std::function<const mjtNum*(const Smoke&)>& position_of);

    /**
     * @brief draw draws the particles on the scene that mjr_render() just drew, with OpenGL. The objects in front hide them.
     */
    void draw(const mjvScene& scn);

    /**
     * @brief free_textures frees the texture of the smoke. The OpenGL context must be current.
     */
    void free_textures();

private:
    struct Puff
    {
        Vector position, velocity;
        std::array<float, 4> rgba;
        float size, age, duration, angle, spin, phase;
    };
    struct Spark
    {
        Vector position, velocity;
        float age, duration, width;
        int bounces;
    };
    struct Flash
    {
        Vector position;
        float size, age;
    };
    struct Burst
    {
        Vector position, direction;
        float intensity, speed;
    };

    float _random(const float& from, const float& to)
    {
        return std::uniform_real_distribution<float>(from, to)(generator_);
    }
    void _emit(const Burst& burst);
    void _emit_smoke(Smoke& smoke, const mjtNum* position, const float& dt);
    void _move_smoke(const float& dt);
    void _move_sparks(const mjModel* m, const mjData* d, const float& dt);

    std::mutex mutex_;  // of smokes_ and bursts_
    std::map<std::string, Smoke> smokes_;
    std::vector<Burst> bursts_;  // those of the program since the last frame

    // Of the viewer thread
    std::vector<Puff> puffs_;
    std::vector<Spark> sparks_;
    std::vector<Flash> flashes_;
    std::mt19937 generator_{1};
    double time_ = 0;
    unsigned int texture_ = 0;
};

}  // namespace mujoco_stage
