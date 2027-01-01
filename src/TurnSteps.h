/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the angle of something that is turned with the mouse, also in whole degrees.

#pragma once
#include <cmath>

namespace mujoco_stage
{

/**
 * @brief TurnSteps follows the angle that the mouse turns, in degrees from where the drag started. With steps, it only has whole degrees: one by
 *        one if the mouse is slow, and multiples of 5 if it is fast.
 *
 * The angle never changes by itself: what is left to the next step is forgotten when the mouse slows down or the steps are left, so
 * that it stays where it is shown.
 */
class TurnSteps
{
public:
    double angle() const { return angle_; }

    /**
     * @brief update adds what the mouse turned.
     * @param change In degrees, since the last time.
     * @param seconds Since the last time.
     * @param with_steps Whether the angle has whole degrees.
     * @return true if the angle changed.
     */
    bool update(const double& change, const double& seconds, const bool& with_steps)
    {
        constexpr double FAST = 40, SLOW = 20;  // degrees per second: two, so that it does not go from one to the other all the time
        constexpr double SMOOTHING = 0.08;      // s: a pixel of the mouse is already about half a degree
        constexpr double STEP = 5;
        if (seconds > 0)
            speed_ += (1 - std::exp(-seconds/SMOOTHING))*(change/seconds - speed_);
        const bool was_fast = is_fast_;
        is_fast_ = std::abs(speed_) > (is_fast_ ? SLOW : FAST);

        const double before = angle_;
        if (!with_steps)
        {
            angle_ += change;
            left_ = 0;
        }
        else
        {
            angle_ = std::round(angle_);  // the steps can start in the middle of a drag
            if (was_fast && !is_fast_)
                left_ = 0;
            left_ += change;
            const double step = is_fast_ ? STEP : 1, now = angle_ + left_, next = step*std::round(now/step);
            if ((next - angle_)*left_ > 0)  // never against the mouse
            {
                left_ = now - next;
                angle_ = next;
            }
        }
        return angle_ != before;
    }

private:
    double angle_ = 0;
    double left_ = 0;   // what the mouse turned since the last step
    double speed_ = 0;  // degrees per second
    bool is_fast_ = false;
};

}  // namespace mujoco_stage
