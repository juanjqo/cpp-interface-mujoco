/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

#include "DQ_MujocoSignals.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <locale>
#include <stdexcept>

namespace DQ_robotics_extensions
{

//--------------------------------------------------------------------------------------------------
// SignalBuffer
//--------------------------------------------------------------------------------------------------

void SignalBuffer::set_enabled(const bool& flag)
{
    std::lock_guard<std::mutex> lock(mutex_);
    enabled_ = flag;
    if (!flag)
        samples_.clear();
}

void SignalBuffer::_add(const int& id, const double& time, const double* values, const std::size_t& n)
{
    // If the viewer takes no samples for long (e.g., it is stopped), the memory does not grow without end
    static constexpr std::size_t MAX_SIZE = 4000000;  // 32 MB
    if (samples_.size() + 3 + n > MAX_SIZE)
        samples_.clear();
    samples_.push_back(id);
    samples_.push_back(time);
    samples_.push_back(static_cast<double>(n));
    samples_.insert(samples_.end(), values, values + n);
}

void SignalBuffer::add(const int& id, const double& time, const double* values, const std::size_t& n)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (enabled_)
        _add(id, time, values, n);
}

void SignalBuffer::add(const std::string& name, const double& time, const double* values, const std::size_t& n)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!enabled_)
        return;
    const auto [it, is_new] = program_ids_.try_emplace(name, -static_cast<int>(program_names_.size()) - 1);
    if (is_new)
        program_names_.push_back(name);
    _add(it->second, time, values, n);
}

void SignalBuffer::clear()
{
    std::lock_guard<std::mutex> lock(mutex_);
    samples_.clear();
    if (enabled_)
        _add(CLEAR, 0, nullptr, 0);
}

void SignalBuffer::take(Samples& samples)
{
    samples.clear();
    std::lock_guard<std::mutex> lock(mutex_);
    samples.swap(samples_);
}

std::string SignalBuffer::program_name(const int& id) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return program_names_.at(static_cast<std::size_t>(-id - 1));
}


//--------------------------------------------------------------------------------------------------
// SignalHistory
//--------------------------------------------------------------------------------------------------

void SignalHistory::clear()
{
    first_ = 0;
    times_.clear();
    values_.clear();
}

void SignalHistory::add(const double& time, const double* values, const std::size_t& n)
{
    if (n != lines_ || (size() > 0 && time < times_.back()))
        clear();
    lines_ = n;
    if (size() > 0 && time == times_.back())
    {
        std::copy(values, values + n, values_.end() - static_cast<std::ptrdiff_t>(n));
        return;
    }
    times_.push_back(time);
    values_.insert(values_.end(), values, values + n);
    while (size() > MAX_SAMPLES || times_[first_] < time - MAX_TIME)
        first_++;
    if (first_ > 1000 && first_ > times_.size() / 2)
    {
        times_.erase(times_.begin(), times_.begin() + static_cast<std::ptrdiff_t>(first_));
        values_.erase(values_.begin(), values_.begin() + static_cast<std::ptrdiff_t>(first_ * lines_));
        first_ = 0;
    }
}

std::pair<std::size_t, std::size_t> SignalHistory::range(const double& a, const double& b) const
{
    const auto begin = times_.begin() + static_cast<std::ptrdiff_t>(first_);
    const auto first = std::lower_bound(begin, times_.end(), a);
    const auto last = std::upper_bound(first, times_.end(), std::max(a, b));
    return {static_cast<std::size_t>(first - begin), static_cast<std::size_t>(last - begin)};
}

std::size_t SignalHistory::nearest(const double& time) const
{
    const std::size_t next = range(time, time).first;
    if (next == 0)
        return 0;
    if (next == size())
        return size() - 1;
    return time - this->time(next - 1) <= this->time(next) - time ? next - 1 : next;
}

void SignalHistory::points(const std::size_t& line, const double& a, const double& b, const int& columns,
                           std::vector<double>& times, std::vector<double>& values) const
{
    times.clear();
    values.clear();
    auto [first, last] = range(a, b);
    // The line continues to the borders
    if (first > 0)
        first--;
    if (last < size())
        last++;
    auto add = [&](const std::size_t& i) {
        times.push_back(time(i));
        values.push_back(value(i, line));
    };
    const double width = (b - a) / std::max(1, columns);
    if (last - first <= 4 * static_cast<std::size_t>(std::max(1, columns)) || !(width > 0))
    {
        for (std::size_t i = first; i < last; i++)
            if (std::isfinite(value(i, line)))
                add(i);
        return;
    }
    // The columns are at multiples of their width, so that they have the same samples while the plot moves
    const std::size_t none = std::numeric_limits<std::size_t>::max();
    std::size_t low = none, high = none;
    double column = 0;
    auto end_column = [&]() {
        if (low == none)
            return;
        add(std::min(low, high));
        if (low != high)
            add(std::max(low, high));
        low = high = none;
    };
    for (std::size_t i = first; i < last; i++)
    {
        const double v = value(i, line);
        if (!std::isfinite(v))
            continue;
        const double c = std::floor(time(i) / width);
        if (c != column)
        {
            end_column();
            column = c;
        }
        if (low == none || v < value(low, line))
            low = i;
        if (high == none || v > value(high, line))
            high = i;
    }
    end_column();
}


//--------------------------------------------------------------------------------------------------
// CSV
//--------------------------------------------------------------------------------------------------

void write_signals(const std::string& file, const std::vector<SignalColumns>& signals, const double& a, const double& b)
{
    std::ofstream out(file);
    out.imbue(std::locale::classic());  // decimal points, whatever the language of the program
    out.precision(12);
    auto text = [&](const std::string& name) {  // in quotes, as it can have commas
        out << '"';
        for (const char c : name)
            out << (c == '"' ? "\"\"" : std::string(1, c));
        out << '"';
    };
    text("time");
    std::vector<std::pair<std::size_t, std::size_t>> ranges;
    for (const SignalColumns& signal : signals)
    {
        for (const std::string& name : signal.names)
        {
            out << ',';
            text(name);
        }
        ranges.push_back(signal.history.range(a, b));
    }
    out << '\n';

    while (out)
    {
        // The next time of any signal
        double time = std::numeric_limits<double>::infinity();
        for (std::size_t s = 0; s < signals.size(); s++)
            if (ranges[s].first < ranges[s].second)
                time = std::min(time, signals[s].history.time(ranges[s].first));
        if (std::isinf(time))
            break;
        out << time;
        for (std::size_t s = 0; s < signals.size(); s++)
        {
            const SignalHistory& history = signals[s].history;
            std::size_t& i = ranges[s].first;
            const bool has_sample = i < ranges[s].second && history.time(i) == time;
            for (std::size_t line = 0; line < signals[s].names.size(); line++)
            {
                out << ',';
                if (has_sample && line < history.lines() && std::isfinite(history.value(i, line)))
                    out << history.value(i, line);
            }
            if (has_sample)
                i++;
        }
        out << '\n';
    }
    out.close();
    if (!out)
        throw std::runtime_error("Failed to write \"" + file + "\".");
}

}  // namespace DQ_robotics_extensions
