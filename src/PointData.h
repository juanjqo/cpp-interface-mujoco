/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the points of a cloud (Simulator::add_point_cloud()).

#pragma once
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace mujoco_stage
{

/**
 * @brief The points of a cloud, which do not change: another points are another object. So, who draws them or records them does not
 *        need a copy.
 */
struct PointData
{
    PointData() : id(next_id()) {}
    const long id;  // unique
    std::vector<float> positions;      // x, y and z of each one
    std::vector<std::uint8_t> colors;  // red, green and blue of each one, or empty
    std::size_t size() const { return positions.size()/3; }

private:
    static long next_id()
    {
        static std::atomic<long> last{0};
        return ++last;
    }
};
using PointDataPtr = std::shared_ptr<const PointData>;

}  // namespace mujoco_stage
