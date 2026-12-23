/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++17 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

// In its own file because of the macros of windows.h
#include "DQ_MujocoOpenUrl.h"
#ifdef _WIN32
#include <windows.h>
#include <shellapi.h>
#else
#include <spawn.h>
#include <sys/wait.h>
#ifdef __APPLE__
#include <crt_externs.h>  // the libraries of macOS cannot use environ
#else
extern char** environ;
#endif
#endif

namespace DQ_robotics_extensions
{

bool open_url(const char* url)
{
#ifdef _WIN32
    return reinterpret_cast<INT_PTR>(ShellExecuteA(nullptr, "open", url, nullptr, nullptr, SW_SHOWNORMAL)) > 32;
#else
#ifdef __APPLE__
    const char* const opener = "open";
    char** environment = *_NSGetEnviron();
#else
    const char* const opener = "xdg-open";
    char** environment = environ;
#endif
    // The shell starts it in the background and ends at once: the browser can take long to open, or
    // stay until it is closed. The address is an argument ($2), not part of the command.
    const char* const arguments[] = {"sh", "-c", "command -v \"$1\" >/dev/null || exit 1; \"$1\" \"$2\" >/dev/null 2>&1 &",
                                     "sh", opener, url, nullptr};
    pid_t pid;
    if (posix_spawn(&pid, "/bin/sh", nullptr, nullptr, const_cast<char* const*>(arguments), environment) != 0)
        return false;
    int status = 0;
    waitpid(pid, &status, 0);
    return status == 0;
#endif
}

}  // namespace DQ_robotics_extensions
