/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/


#pragma once
#include "dqrobotics_extensions/interfaces/mujoco/DQ_MujocoInterface.h"
#include <atomic>
#include <chrono>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

namespace DQ_robotics_extensions
{

/**
 * @brief The MessageLog class keeps the messages of an interface: those of the program (DQ_MujocoInterface::log_message()),
 *        of the window, of this library and of MuJoCo. The Messages panel of the GUI shows them.
 *
 * All its functions can be called from any thread. No other lock is taken while its mutex is held.
 *
 * MuJoCo has one handler of messages for the whole program. The first log installs one, which calls the previous one too, so
 * that MuJoCo still writes them where it did. A message goes to the log of the MessageScope of its thread. Without one,
 * nobody knows which simulation it is about (e.g., when the program builds a scene), so it goes to all the logs.
 */
class MessageLog
{
public:
    using MESSAGE = DQ_MujocoInterface::MESSAGE;

    struct Entry : DQ_MujocoInterface::LogMessage
    {
        long id = 0;  // they grow
        std::chrono::system_clock::time_point clock;        // of the first time
        std::chrono::steady_clock::time_point last_time;    // it was repeated
    };

    static constexpr std::size_t MAX_ENTRIES = 500;  // the oldest ones are forgotten

    MessageLog();
    ~MessageLog();
    MessageLog(const MessageLog&) = delete;
    MessageLog& operator=(const MessageLog&) = delete;

    /**
     * @brief add adds a message. If the same one was repeated in the last seconds, that one counts it instead.
     * @param only_new Do not add it, nor count it, if the log has it already.
     */
    void add(const MESSAGE& type, const std::string& text, const std::string& details = "", const bool& only_new = false);
    void clear();
    std::vector<Entry> entries() const;
    long version() const { return version_; }  // it changes with the entries

    // The simulation time of the next messages
    void set_simulation_time(const double& time) { simulation_time_ = time; }

private:
    mutable std::mutex mutex_;
    std::deque<Entry> entries_;
    long last_id_ = 0;
    std::atomic<long> version_{0};
    std::atomic<double> simulation_time_{0};
};

/**
 * @brief While a MessageScope exists, the messages of its thread are of a log.
 */
class MessageScope
{
public:
    /// @param only_new Ignore the messages that the log has already (e.g., when a scene is compiled again)
    explicit MessageScope(MessageLog& log, const bool& only_new = false);
    ~MessageScope();
    MessageScope(const MessageScope&) = delete;
    MessageScope& operator=(const MessageScope&) = delete;

private:
    MessageLog* previous_;
    bool previous_only_new_;
};

/// A warning of this library: in the terminal, and in the log of the thread
void report_warning(const std::string& text);

}  // namespace DQ_robotics_extensions
