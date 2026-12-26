/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/


#include "DQ_MujocoMessages.h"
#include "mujoco/mujoco.h"
#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <string_view>

namespace DQ_robotics_extensions
{

namespace
{
constexpr std::chrono::seconds REPEATED(5);  // the same message within this time is counted, instead of added
constexpr std::size_t MAX_BETWEEN = 16;      // and with at most these messages after it

thread_local MessageLog* thread_log = nullptr;  // of the MessageScope
thread_local bool thread_only_new = false;

// Of all the interfaces of the program. They are never destroyed, since a static interface could end after them.
struct Registry
{
    std::mutex mutex;
    std::vector<MessageLog*> logs;
    bool installed = false;
    std::atomic<mjfLogHandler> previous{nullptr};
};

Registry& registry()
{
    static Registry* const r = new Registry;
    return *r;
}

void dispatch(const DQ_MujocoInterface::MESSAGE& type, const std::string& text, const std::string& details)
{
    if (thread_log)
    {
        thread_log->add(type, text, details, thread_only_new);
        return;
    }
    Registry& r = registry();
    std::lock_guard<std::mutex> lock(r.mutex);
    for (MessageLog* log : r.logs)
        log->add(type, text, details);
}

// MuJoCo warns that its classic renderer skips the textures that only Filament reads (e.g., the light around the scene, in a
// .ktx file). It is expected in a scene made for Filament, unless it cannot be used in this computer.
bool is_expected(const mjLogMessage* message)
{
    return message->level == mjLOG_WARNING
           && std::string_view(message->subject).find("KTX/encoded textures need the Filament renderer") != std::string_view::npos
           && DQ_MujocoInterface::is_renderer_available(DQ_MujocoInterface::RENDERER::FILAMENT);
}

void on_mujoco_message(const mjLogMessage* message)
{
    if (is_expected(message))
        return;
    if (message->level >= mjLOG_WARNING)
    {
        // The time is in another column: "... Time = 0.1230."
        std::string text = message->subject;
        if (const std::size_t time = text.rfind(" Time = "); time != std::string::npos)
        {
            char* end = nullptr;
            std::strtod(text.c_str() + time + 8, &end);
            if (std::string(end) == ".")
                text.resize(time);
        }
        dispatch(message->level == mjLOG_ERROR ? DQ_MujocoInterface::MESSAGE::FAILURE : DQ_MujocoInterface::MESSAGE::WARNING,
                 "MuJoCo: " + text, message->body ? message->body : "");
    }
    // The one of the program, or that of MuJoCo: in the terminal and in MUJOCO_LOG.TXT. It ends the program after an error.
    if (const mjfLogHandler previous = registry().previous)
        previous(message);
}
}  // namespace

MessageLog::MessageLog()
{
    Registry& r = registry();
    std::lock_guard<std::mutex> lock(r.mutex);
    r.logs.push_back(this);
    if (!r.installed)
    {
        // Known before the new handler can be called
        const mjfLogHandler previous = mju_setLogHandler(nullptr);
        r.previous = previous;
        mju_setLogHandler(on_mujoco_message);
        r.installed = true;
    }
}

MessageLog::~MessageLog()
{
    Registry& r = registry();
    std::lock_guard<std::mutex> lock(r.mutex);
    std::erase(r.logs, this);
    if (!r.logs.empty() || !r.installed)
        return;
    const mjfLogHandler current = mju_setLogHandler(r.previous);
    if (current == on_mujoco_message)
        r.installed = false;
    else
        mju_setLogHandler(current);  // the program set another one since then, which may call this one
}

void MessageLog::add(const MESSAGE& type, const std::string& text, const std::string& details, const bool& only_new)
{
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    std::size_t after = 0;
    for (auto it = entries_.rbegin(); it != entries_.rend() && (only_new || after < MAX_BETWEEN); ++it, ++after)
    {
        if (it->type != type || it->text != text || it->details != details)
            continue;
        if (only_new)
            return;
        if (now - it->last_time > REPEATED)
            break;
        it->count++;
        it->last_time = now;
        version_++;
        return;
    }
    Entry entry;
    entry.type = type;
    entry.text = text;
    entry.details = details;
    entry.time = simulation_time_;
    entry.id = ++last_id_;
    entry.clock = std::chrono::system_clock::now();
    entry.last_time = now;
    entries_.push_back(std::move(entry));
    if (entries_.size() > MAX_ENTRIES)
        entries_.pop_front();
    version_++;
}

void MessageLog::clear()
{
    std::lock_guard<std::mutex> lock(mutex_);
    entries_.clear();
    version_++;
}

std::vector<MessageLog::Entry> MessageLog::entries() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return {entries_.begin(), entries_.end()};
}

MessageScope::MessageScope(MessageLog& log, const bool& only_new)
    : previous_(thread_log), previous_only_new_(thread_only_new)
{
    thread_log = &log;
    thread_only_new = only_new;
}

MessageScope::~MessageScope()
{
    thread_log = previous_;
    thread_only_new = previous_only_new_;
}

void report_warning(const std::string& text)
{
    std::cerr << "DQ_MujocoInterface: " << text << std::endl;
    dispatch(DQ_MujocoInterface::MESSAGE::WARNING, text, "");
}

}  // namespace DQ_robotics_extensions
