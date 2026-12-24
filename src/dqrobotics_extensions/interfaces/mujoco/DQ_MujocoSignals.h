/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

#pragma once
#include <atomic>
#include <cstddef>
#include <map>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace DQ_robotics_extensions
{

/**
 * @brief SignalBuffer takes the samples of the signals (the Plots panel of the GUI) from the threads that make them
 *        to the viewer thread: the physics thread samples the joints and the sensors at each step, and the program
 *        gives its own signals (DQ_MujocoInterface::plot()). Adding a sample only copies its values.
 *
 * While it is disabled (nothing draws the signals), it keeps nothing.
 */
class SignalBuffer
{
public:
    // The samples, one after another: the id of the signal, the time, the number of values, and the values. The id 0 is
    // that of CLEAR, without time nor values: the samples before it are not valid any more.
    using Samples = std::vector<double>;
    static constexpr int CLEAR = 0;

    void set_enabled(const bool& flag);
    bool is_enabled() const { return enabled_; }

    void add(const int& id, const double& time, const double* values, const std::size_t& n);
    // A signal of the program: its id is negative, and is given the first time that its name is used
    void add(const std::string& name, const double& time, const double* values, const std::size_t& n);
    void clear();

    // Moves the samples to the given vector, whose memory is used for the next ones
    void take(Samples& samples);
    std::string program_name(const int& id) const;

private:
    mutable std::mutex mutex_;
    std::atomic<bool> enabled_{false};
    Samples samples_;
    std::map<std::string, int> program_ids_;
    std::vector<std::string> program_names_;  // that of the id -1, of the id -2, ...

    void _add(const int& id, const double& time, const double* values, const std::size_t& n);
};

/**
 * @brief SignalHistory has the last samples of a signal, with one or several lines (e.g., one per axis).
 */
class SignalHistory
{
public:
    static constexpr double MAX_TIME = 60;               // s
    static constexpr std::size_t MAX_SAMPLES = 200000;  // with very small timesteps, less than MAX_TIME

    /**
     * @brief add adds a sample. One with the time of the last one replaces it (the simulation is paused), and one with
     *        an earlier time, or another number of lines, starts the history again.
     */
    void add(const double& time, const double* values, const std::size_t& n);
    void clear();

    std::size_t size() const { return times_.size() - first_; }
    std::size_t lines() const { return lines_; }
    double time(const std::size_t& i) const { return times_[first_ + i]; }
    double value(const std::size_t& i, const std::size_t& line) const { return values_[(first_ + i) * lines_ + line]; }

    // The samples from time a to time b: [first, last)
    std::pair<std::size_t, std::size_t> range(const double& a, const double& b) const;
    std::size_t nearest(const double& time) const;  // the history cannot be empty

    /**
     * @brief points gives the points to draw a line from time a to time b. If there are many more samples than
     *        columns of pixels, they are the lowest and the highest one of each column: the peaks are never lost, and
     *        a vibration that is too fast to be seen looks as a band.
     */
    void points(const std::size_t& line, const double& a, const double& b, const int& columns,
                std::vector<double>& times, std::vector<double>& values) const;

private:
    std::size_t lines_ = 0;
    std::size_t first_ = 0;  // the samples before it were removed: their memory is freed from time to time
    std::vector<double> times_;
    std::vector<double> values_;
};

/**
 * @brief The columns of a signal in a CSV file: the name of each line, and the samples.
 */
struct SignalColumns
{
    std::vector<std::string> names;
    SignalHistory history;
};

/**
 * @brief write_signals writes the samples from time a to time b in a CSV file: a row per time, and a column per line.
 *        The cells of the signals without a sample at that time are empty.
 * @throws std::runtime_error If the file cannot be written
 */
void write_signals(const std::string& file, const std::vector<SignalColumns>& signals, const double& a, const double& b);

}  // namespace DQ_robotics_extensions
