/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

#pragma once
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace DQ_robotics_extensions
{

/**
 * @brief The pixels read from the window: RGB, with rows from bottom to top, as OpenGL gives them.
 */
struct WindowImage
{
    int width = 0;
    int height = 0;
    std::vector<unsigned char> rgb;
};

/**
 * @brief check_capture_file checks that a file can be written: its extension is one of the given ones (in
 *        lower case, e.g., ".png") and its folder exists.
 * @throws std::invalid_argument If not
 */
void check_capture_file(const std::string& file, const std::vector<std::string>& extensions);

/**
 * @brief write_png writes an image in a PNG file.
 * @throws std::runtime_error If the file cannot be written
 */
void write_png(const std::string& file, const WindowImage& image);

/**
 * @brief VideoRecorder writes the frames of the window in a video, with the program ffmpeg: a process that
 *        reads the frames from a pipe, and writes an MP4 (H.264) or a GIF, by the extension of the file.
 *
 * The video plays at the speed of the recording: each frame has its place by the time when it was taken, and
 * fills those that were missed (e.g., the computer could not keep up). A thread writes the frames, so the
 * viewer does not wait for ffmpeg: while the queue of the thread is full, it takes none.
 *
 * If the program ends without finish(), or crashes, ffmpeg still completes the file.
 */
class VideoRecorder
{
public:
    /**
     * @param first An image of the window, with the size of the video: the frames of other sizes (the window was
     *        resized) are fitted in it. It is only written if no frame is added.
     * @throws std::runtime_error If ffmpeg is not installed or cannot be started
     */
    VideoRecorder(const std::string& file, const double& fps, WindowImage&& first);
    ~VideoRecorder();
    VideoRecorder(const VideoRecorder&) = delete;
    VideoRecorder& operator=(const VideoRecorder&) = delete;

    // Viewer thread
    bool wants_frame() const;  // it is time for the next frame, and there is room for it
    WindowImage buffer();      // to be filled for add_frame(): it reuses the memory of the written frames
    void add_frame(WindowImage&& image);

    /**
     * @brief finish writes the frames that are left and waits for ffmpeg to complete the file.
     * @throws std::runtime_error If the video could not be written
     */
    void finish();

    const std::string& file() const { return file_; }

private:
    struct Frame
    {
        std::int64_t index = 0;  // its place in the video
        WindowImage image;
    };

    const std::string file_;
    const double fps_;
    const int width_;
    const int height_;
    WindowImage first_;
    int pipe_ = -1;
    int process_ = -1;

    mutable std::mutex mutex_;
    std::condition_variable condition_;
    std::deque<Frame> queue_;
    std::vector<WindowImage> free_images_;
    bool started_ = false;  // the first frame was taken, at start_
    std::chrono::steady_clock::time_point start_;
    std::int64_t last_index_ = -1;  // of the last frame taken
    std::int64_t frames_ = 0;       // of the whole video, known when it finishes
    bool finishing_ = false;
    std::atomic<bool> failed_{false};
    std::thread thread_;

    std::int64_t _index(const std::chrono::steady_clock::time_point& time) const;
    void _start_ffmpeg();
    void _write_frames();
    void _write(const WindowImage& image);
};

}  // namespace DQ_robotics_extensions
