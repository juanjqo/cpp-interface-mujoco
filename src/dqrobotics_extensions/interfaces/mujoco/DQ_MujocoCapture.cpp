/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

#include "DQ_MujocoCapture.h"
#include "lodepng.h"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <sstream>
#include <stdexcept>
#include <system_error>
#ifndef _WIN32
#include <csignal>
#include <fcntl.h>
#include <pthread.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
#ifdef __APPLE__
#include <crt_externs.h>  // the libraries of macOS cannot use environ
#else
extern char** environ;
#endif
#endif

namespace DQ_robotics_extensions
{

namespace
{

// Frames waiting for ffmpeg. A few are enough for its variations, and they are large (24 MB each in 4K)
const std::size_t MAX_QUEUE = 6;

std::string extension_of(const std::string& file)
{
    std::string extension = std::filesystem::path(file).extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return extension;
}

/**
 * @brief fit scales an image into another size, with its proportions: the rest is black.
 */
void fit(const WindowImage& image, WindowImage& fitted, const int& width, const int& height)
{
    fitted.width = width;
    fitted.height = height;
    fitted.rgb.assign(3 * static_cast<std::size_t>(width) * height, 0);
    const double scale = std::min(static_cast<double>(width) / image.width, static_cast<double>(height) / image.height);
    const int w = std::clamp(static_cast<int>(std::lround(image.width * scale)), 1, width);
    const int h = std::clamp(static_cast<int>(std::lround(image.height * scale)), 1, height);
    const int left = (width - w) / 2;
    const int bottom = (height - h) / 2;

    // Bilinear interpolation between the centers of the pixels
    struct Sample { int a, b; float t; };
    auto samples = [](const int& n, const int& source) {
        std::vector<Sample> s(n);
        for (int i = 0; i < n; i++)
        {
            const float x = std::clamp((i + 0.5f) * source / n - 0.5f, 0.0f, static_cast<float>(source - 1));
            const int a = static_cast<int>(x);
            s[i] = {a, std::min(a + 1, source - 1), x - a};
        }
        return s;
    };
    const std::vector<Sample> columns = samples(w, image.width);
    const std::vector<Sample> rows = samples(h, image.height);
    const std::size_t stride = 3 * static_cast<std::size_t>(image.width);
    for (int y = 0; y < h; y++)
    {
        const unsigned char* row_a = image.rgb.data() + rows[y].a * stride;
        const unsigned char* row_b = image.rgb.data() + rows[y].b * stride;
        unsigned char* out = fitted.rgb.data() + 3 * (static_cast<std::size_t>(bottom + y) * width + left);
        for (int x = 0; x < w; x++)
        {
            const Sample& c = columns[x];
            for (int k = 0; k < 3; k++)
            {
                const float p = row_a[3 * c.a + k] + c.t * (row_a[3 * c.b + k] - row_a[3 * c.a + k]);
                const float q = row_b[3 * c.a + k] + c.t * (row_b[3 * c.b + k] - row_b[3 * c.a + k]);
                *out++ = static_cast<unsigned char>(p + rows[y].t * (q - p) + 0.5f);
            }
        }
    }
}

}  // namespace

void check_capture_file(const std::string& file, const std::vector<std::string>& extensions)
{
    if (std::find(extensions.begin(), extensions.end(), extension_of(file)) == extensions.end())
    {
        std::string message = "The file \"" + file + "\" must end in ";
        for (std::size_t i = 0; i < extensions.size(); i++)
            message += (i > 0 ? " or " : "") + extensions[i];
        throw std::invalid_argument(message + ".");
    }
    const std::filesystem::path folder = std::filesystem::path(file).parent_path();
    std::error_code error;
    if (!folder.empty() && !std::filesystem::is_directory(folder, error))
        throw std::invalid_argument("The folder of the file \"" + file + "\" does not exist.");
}

void write_png(const std::string& file, const WindowImage& image)
{
    // From top to bottom
    const std::size_t stride = 3 * static_cast<std::size_t>(image.width);
    std::vector<unsigned char> rows(image.rgb.size());
    for (int y = 0; y < image.height; y++)
        std::memcpy(rows.data() + y * stride, image.rgb.data() + (image.height - 1 - y) * stride, stride);

    std::vector<unsigned char> png;
    unsigned int error = lodepng::encode(png, rows, image.width, image.height, LCT_RGB, 8);
    if (error == 0)
        error = lodepng::save_file(png, file);
    if (error != 0)
        throw std::runtime_error("Failed to write \"" + file + "\": " + lodepng_error_text(error) + ".");
}

VideoRecorder::VideoRecorder(const std::string& file, const double& fps, WindowImage&& first)
    : file_(file), fps_(fps), width_(first.width), height_(first.height), first_(std::move(first))
{
    _start_ffmpeg();
    thread_ = std::thread(&VideoRecorder::_write_frames, this);
}

VideoRecorder::~VideoRecorder()
{
    try
    {
        finish();
    }
    catch (const std::exception&)
    {
        // finish() was not called, so nobody waits for the video
    }
}

#ifdef _WIN32

void VideoRecorder::_start_ffmpeg()
{
    throw std::runtime_error("Videos cannot be recorded on Windows yet.");
}

void VideoRecorder::_write(const WindowImage&) {}

void VideoRecorder::finish() {}

#else

void VideoRecorder::_start_ffmpeg()
{
    std::ostringstream rate;
    rate.imbue(std::locale::classic());
    rate << fps_;
    const std::string size = std::to_string(width_) + "x" + std::to_string(height_);
    // With "file:", ffmpeg does not take a name such as "a:b.mp4" for an address, nor "-a.mp4" for an option
    const std::string output = "file:" + file_;

    std::vector<std::string> arguments = {"ffmpeg", "-hide_banner", "-loglevel", "error", "-y",
                                          "-f", "rawvideo", "-pixel_format", "rgb24", "-video_size", size,
                                          "-framerate", rate.str(), "-i", "pipe:0"};
    // The rows of the frames are from bottom to top (vflip)
    if (extension_of(file_) == ".gif")
    {
        // A GIF has 256 colors, chosen here from the first frame. Those of the whole video need all its frames in
        // memory, and those of each frame make the file 4 times larger.
        arguments.insert(arguments.end(), {
            "-filter_complex", "vflip,scale='min(960,iw)':-1:flags=area,split[a][b];"
                               "[a]trim=end_frame=1,palettegen[p];"
                               "[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle"});
    }
    else
    {
        // Most players only play this format, whose sizes are even. The colors are those of HD video
        arguments.insert(arguments.end(), {
            "-vf", "vflip,crop=trunc(iw/2)*2:trunc(ih/2)*2:0:0,scale=out_color_matrix=bt709:out_range=tv,format=yuv420p",
            "-c:v", "libx264", "-preset", "veryfast", "-crf", "20",
            "-colorspace", "bt709", "-color_primaries", "bt709", "-color_trc", "bt709", "-movflags", "+faststart"});
    }
    arguments.push_back(output);
    std::vector<char*> argv;
    for (std::string& argument : arguments)
        argv.push_back(argument.data());
    argv.push_back(nullptr);

    // No other process gets the pipe: ffmpeg completes the video when all its copies are closed
    int fds[2];
#ifdef __linux__
    if (pipe2(fds, O_CLOEXEC) != 0)
        throw std::runtime_error(std::string("Failed to create a pipe for ffmpeg: ") + std::strerror(errno) + ".");
    fcntl(fds[1], F_SETPIPE_SZ, 1 << 20);  // larger, to write the frames in fewer parts
#else
    if (pipe(fds) != 0)
        throw std::runtime_error(std::string("Failed to create a pipe for ffmpeg: ") + std::strerror(errno) + ".");
    fcntl(fds[0], F_SETFD, FD_CLOEXEC);
    fcntl(fds[1], F_SETFD, FD_CLOEXEC);
#ifdef F_SETNOSIGPIPE
    // If ffmpeg ends, write() only fails: macOS sends SIGPIPE to the process, not to the thread that writes, so blocking it
    // in that thread (see _write_frames()) is not enough
    fcntl(fds[1], F_SETNOSIGPIPE, 1);
#endif
#endif

    posix_spawn_file_actions_t actions;
    posix_spawn_file_actions_init(&actions);
    posix_spawn_file_actions_adddup2(&actions, fds[0], STDIN_FILENO);
    posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, "/dev/null", O_WRONLY, 0);
    // In its own group, so that Ctrl+C in the terminal does not stop it before the last frames
    posix_spawnattr_t attributes;
    posix_spawnattr_init(&attributes);
    sigset_t no_signals;
    sigemptyset(&no_signals);
    posix_spawnattr_setsigmask(&attributes, &no_signals);
    posix_spawnattr_setpgroup(&attributes, 0);
    posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETPGROUP | POSIX_SPAWN_SETSIGMASK);
#ifdef __APPLE__
    char** environment = *_NSGetEnviron();
#else
    char** environment = environ;
#endif
    pid_t pid = -1;
    const int error = posix_spawnp(&pid, "ffmpeg", &actions, &attributes, argv.data(), environment);
    posix_spawnattr_destroy(&attributes);
    posix_spawn_file_actions_destroy(&actions);
    close(fds[0]);
    if (error != 0)
    {
        close(fds[1]);
        if (error == ENOENT)
            throw std::runtime_error("ffmpeg is needed to record videos and is not installed. Install it with "
                                     "\"sudo apt install ffmpeg\" (Ubuntu) or \"brew install ffmpeg\" (macOS).");
        throw std::runtime_error(std::string("Failed to start ffmpeg: ") + std::strerror(error) + ".");
    }
    pipe_ = fds[1];
    process_ = pid;
}

void VideoRecorder::_write(const WindowImage& image)
{
    const unsigned char* data = image.rgb.data();
    std::size_t left = image.rgb.size();
    while (left > 0 && !failed_)
    {
        const ssize_t written = write(pipe_, data, left);
        if (written > 0)
        {
            data += written;
            left -= static_cast<std::size_t>(written);
        }
        else if (written < 0 && errno != EINTR)
            failed_ = true;  // ffmpeg ended: it wrote why in the terminal
    }
}

void VideoRecorder::finish()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!finishing_)
        {
            finishing_ = true;
            if (started_)  // the last frame lasts until now
                frames_ = std::max(last_index_ + 1, _index(std::chrono::steady_clock::now()));
            else  // it finishes before the viewer draws a frame
                queue_.push_back({0, std::move(first_)});
        }
    }
    condition_.notify_all();
    if (thread_.joinable())
        thread_.join();
    if (process_ < 0)
        return;
    close(pipe_);
    int status = 0;
    while (waitpid(process_, &status, 0) < 0 && errno == EINTR) {}
    process_ = -1;
    if (failed_ || !WIFEXITED(status) || WEXITSTATUS(status) != 0)
        throw std::runtime_error("ffmpeg could not write the video \"" + file_ + "\" (see its error in the terminal).");
}

#endif

/**
 * @brief _index returns the place in the video of a frame taken at the given time.
 *
 * The viewer draws at 60 Hz: with the offset, the limits between two places are not at the time of a frame
 * of the viewer in the usual rates (60, 30 and 20 fps), so its small delays do not repeat and skip frames.
 */
std::int64_t VideoRecorder::_index(const std::chrono::steady_clock::time_point& time) const
{
    return static_cast<std::int64_t>(std::floor(std::chrono::duration<double>(time - start_).count() * fps_ + 0.25));
}

bool VideoRecorder::wants_frame() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return !finishing_ && !failed_ && queue_.size() < MAX_QUEUE
           && (!started_ || _index(std::chrono::steady_clock::now()) > last_index_);
}

WindowImage VideoRecorder::buffer()
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (free_images_.empty())
        return WindowImage();
    WindowImage image = std::move(free_images_.back());
    free_images_.pop_back();
    return image;
}

void VideoRecorder::add_frame(WindowImage&& image)
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now = std::chrono::steady_clock::now();
        if (!started_)
        {
            started_ = true;
            start_ = now;
        }
        if (finishing_ || image.width <= 0 || image.height <= 0)
            return;
        last_index_ = std::max(last_index_ + 1, _index(now));
        queue_.push_back({last_index_, std::move(image)});
    }
    condition_.notify_one();
}

/**
 * @brief _write_frames gives the frames to ffmpeg. It runs in its own thread.
 */
void VideoRecorder::_write_frames()
{
#ifndef _WIN32
    // If ffmpeg ends, write() fails instead of ending the program (on macOS, with F_SETNOSIGPIPE)
    sigset_t signals;
    sigemptyset(&signals);
    sigaddset(&signals, SIGPIPE);
    pthread_sigmask(SIG_BLOCK, &signals, nullptr);
#endif
    WindowImage last;           // the last frame written
    std::int64_t written = 0;   // the number of frames written
    auto repeat_until = [&](const std::int64_t& index) {
        for (; written < index && !last.rgb.empty() && !failed_; written++)
            _write(last);
    };
    while (true)
    {
        Frame frame;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            condition_.wait(lock, [&]() { return finishing_ || !queue_.empty(); });
            if (queue_.empty())
                break;
            frame = std::move(queue_.front());
            queue_.pop_front();
        }
        repeat_until(frame.index);
        if (frame.image.width != width_ || frame.image.height != height_)
        {
            WindowImage fitted;
            fit(frame.image, fitted, width_, height_);
            frame.image = std::move(fitted);
        }
        _write(frame.image);
        written = frame.index + 1;
        std::swap(last, frame.image);
        std::lock_guard<std::mutex> lock(mutex_);
        if (!frame.image.rgb.empty())
            free_images_.push_back(std::move(frame.image));
    }
    repeat_until(frames_);
}

}  // namespace DQ_robotics_extensions
