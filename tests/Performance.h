/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#pragma once

#include <algorithm>

namespace performance
{

// Median nanoseconds per call on the same machine.
struct Timing
{
    double native;
    double stage;

    bool high_overhead() const
    {
        return stage > 1.30 * native && stage - native > 250;
    }

    bool regression(const Timing& previous) const
    {
        // Scale the reference by the change in MuJoCo's own time. Ignore a few nanoseconds of noise.
        const double expected = previous.stage * std::max(1.0, native / previous.native);
        return stage > 1.20 * expected && stage - expected > 25;
    }
};

}  // namespace performance
