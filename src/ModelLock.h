/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/


// Internal header (not installed): the lock that lets the program use the model in its threads while the scene is edited.

#pragma once
#include <mutex>
#include <shared_mutex>

namespace mujoco_stage
{

/**
 * @brief The lock of the model as a whole (its elements, their names and ids), which an edit of the scene or another
 *        load replaces.
 *
 * The methods that a program can call from its threads (e.g., those of a controller) hold a Use, all of them at the same
 * time. The main thread holds a Change while it replaces the model, so they wait for the new one.
 *
 * A thread can have a Use inside another one, or inside its Change, which does nothing: a method can call another one.
 * A Change inside a Use would wait forever: the methods that edit or load the scene do not hold a Use.
 */
class ModelLock
{
public:
    class Use
    {
    public:
        explicit Use(ModelLock& lock) : lock_(holder_ == &lock ? nullptr : &lock), previous_(holder_)
        {
            if (!lock_)
                return;
            {
                // A Change that waits keeps the turn, so that it does not wait forever for the threads that never rest
                const std::lock_guard<std::mutex> turn(lock_->turn_);
                lock_->model_.lock_shared();
            }
            holder_ = lock_;
        }
        ~Use()
        {
            if (!lock_)
                return;
            holder_ = previous_;
            lock_->model_.unlock_shared();
        }
        Use(const Use&) = delete;
        Use& operator=(const Use&) = delete;
    private:
        ModelLock* const lock_;  // nullptr: this thread already had it
        const ModelLock* const previous_;
    };

    class Change
    {
    public:
        explicit Change(ModelLock& lock) : lock_(lock), previous_(holder_)
        {
            const std::lock_guard<std::mutex> turn(lock_.turn_);
            lock_.model_.lock();
            holder_ = &lock_;
        }
        ~Change()
        {
            holder_ = previous_;
            lock_.model_.unlock();
        }
        Change(const Change&) = delete;
        Change& operator=(const Change&) = delete;
    private:
        ModelLock& lock_;
        const ModelLock* const previous_;
    };

private:
    std::mutex turn_;
    std::shared_mutex model_;
    inline static thread_local const ModelLock* holder_ = nullptr;  // the one that this thread has
};

}
