# Installation

> [!NOTE]
> Non-sudo privileges? Create a custom prefix folder (e.g. `~/opt`) to hold `lib/` and `include/` without needing root.
> See [this guide](https://ros2-tutorial.readthedocs.io/en/latest/cmake/cmake_packages_without_sudo.html) for
> background.

## Prerequisites

| Dependency | How it is obtained |
|---|---|
| [MuJoCo](https://github.com/google-deepmind/mujoco) 4.2.0 | Downloaded and built automatically by CMake (`FetchContent`), and installed together with this library |
| [sas_cpp](https://github.com/MarinhoLab/sas_cpp) (`marinholab_sas_core`) | Its `ThreadManager` runs the physics, viewer and camera threads. The installed package is used if found (`libmarinholab-sas-core` from the SmartArmStack apt repository); otherwise it is downloaded and built automatically, and installed together with this library |
| [DQ Robotics C++](https://github.com/dqrobotics/cpp) | Install manually (see below) |
| Eigen3, GLFW, OpenGL | System packages |
| EGL (optional, Linux) | System package. It renders the cameras in HEADLESS mode (no display needed); without it, cameras need WINDOW mode |
| [ffmpeg](https://ffmpeg.org) (optional) | System package (`sudo apt install ffmpeg` or `brew install ffmpeg`). It is only needed to [record videos](gui.md#screenshots-and-videos), not to build the library |
| [Dear ImGui](https://github.com/ocornut/imgui) 1.93.0 (docking branch), [ImGuizmo](https://github.com/CedricGuillemet/ImGuizmo), [ImOGuizmo](https://github.com/fknfilewalker/imoguizmo) and [ImPlot](https://github.com/epezent/implot) 1.1 | For the GUI (`MUJOCO_STAGE_BUILD_GUI`, ON by default). Downloaded automatically by CMake and built into the library, with their symbols hidden: they are not installed, and projects that use this library need nothing else (they can use their own ImGui) |
| [Filament](https://github.com/google/filament) (optional, Linux and macOS) | For the [realistic images](gui.md#realistic-images) (`MUJOCO_STAGE_BUILD_FILAMENT`, ON by default on Linux and on macOS with Apple silicon). CMake downloads the library of the official release of MuJoCo (30 MB), which is installed with this one. See [Realistic images (Filament)](#realistic-images-filament) |

Ubuntu:

```shell
sudo apt install build-essential cmake git libeigen3-dev libglfw3-dev libgl1-mesa-dev libegl-dev
sudo add-apt-repository ppa:dqrobotics-dev/development
sudo apt update && sudo apt install libdqrobotics
```

macOS:

```shell
brew install cmake eigen glfw
```

Then build and install [DQ Robotics C++](https://github.com/dqrobotics/cpp) from source.

Windows: see [Windows](#windows).

If you're installing any of the above without sudo, install them to the same custom prefix `~/opt`, and see the
non-sudo instructions below.

## Clone the repository

```shell
mkdir -p ~/git && cd ~/git
git clone https://github.com/juanjqo/mujoco_stage.git
cd ~/git/mujoco_stage
```

## Build script

`build.sh` configures and builds everything in the folder `build`, on Linux and macOS, and on Windows in Git Bash. Its other options are
those of CMake, below, which are kept for the next time:

```shell
./build.sh           # the library, the editor, the examples and the tests
./build.sh --test    # and run the tests
./build.sh -DMUJOCO_STAGE_BUILD_EXAMPLES=OFF -DCMAKE_INSTALL_PREFIX=$HOME/opt
```

It does the steps 1 and 2 of the next sections (and 3, with `--test`). Then install it, as in the step 4.

## Sudo users

```shell
# 1. Configure: choose Release, and (optionally) where to install it.
#    Omit -DCMAKE_INSTALL_PREFIX to use the system default (/usr/local on Linux).
#    To build only the library, add -DMUJOCO_STAGE_BUILD_EXAMPLES=OFF -DMUJOCO_STAGE_BUILD_TESTS=OFF
#    To skip the robots library (embedded robot models), add -DMUJOCO_STAGE_BUILD_ROBOTS=OFF
#    To skip only the UMIRobot, whose model is under the GPL, add -DMUJOCO_STAGE_BUILD_UMIROBOT=OFF
#    To build without the GUI of the viewer (Dear ImGui), add -DMUJOCO_STAGE_BUILD_GUI=OFF
#    To skip the editor (mujoco_stage_editor), add -DMUJOCO_STAGE_BUILD_EDITOR=OFF
#    To build without the realistic images (Filament), add -DMUJOCO_STAGE_BUILD_FILAMENT=OFF (see below)
cmake -S . -B build \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX=/usr/local

# 2. Build the library, examples and tests.
cmake --build build -j$(nproc)

# 3. (Optional) Run the tests.
ctest --test-dir build --output-on-failure

# 4. Install the headers, the library, MuJoCo, and the exported CMake package, then refresh the linker cache.
sudo cmake --install build
sudo ldconfig
```

## Non-sudo users

```shell
# 1. Configure: choose Release, and install to your own prefix instead of a system path.
#    To build only the library, add -DMUJOCO_STAGE_BUILD_EXAMPLES=OFF -DMUJOCO_STAGE_BUILD_TESTS=OFF
#    To skip the robots library (embedded robot models), add -DMUJOCO_STAGE_BUILD_ROBOTS=OFF
#    To skip only the UMIRobot, whose model is under the GPL, add -DMUJOCO_STAGE_BUILD_UMIROBOT=OFF
#    To build without the GUI of the viewer (Dear ImGui), add -DMUJOCO_STAGE_BUILD_GUI=OFF
#    To skip the editor (mujoco_stage_editor), add -DMUJOCO_STAGE_BUILD_EDITOR=OFF
#    To build without the realistic images (Filament), add -DMUJOCO_STAGE_BUILD_FILAMENT=OFF (see below)
cmake -S . -B build \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX=$HOME/opt

# 2. Build the library, examples and tests.
cmake --build build -j$(nproc)

# 3. (Optional) Run the tests.
ctest --test-dir build --output-on-failure

# 4. Install the headers, the library, MuJoCo, and the exported CMake package. No sudo needed.
cmake --install build
```

> [!TIP]
> If you skipped exporting `CMAKE_PREFIX_PATH` (along with `LD_LIBRARY_PATH`, `LIBRARY_PATH`, and `CPATH`) in
> `~/.bashrc` (see [this guide](https://ros2-tutorial.readthedocs.io/en/latest/cmake/cmake_packages_without_sudo.html)),
> any project that later does `find_package(mujoco_stage)` needs to be told where to look, since
> `$HOME/opt` isn't a default search path:
>
> ```shell
> cmake -S . -B build -DCMAKE_PREFIX_PATH=$HOME/opt
> ```

On Linux, the icon of the simulator in the dock comes from two files that the installation puts in `share/`. Desktops
do not look for them in `$HOME/opt`, nor in the build folder. To see the icon there, copy them to your user folder:

```shell
install -Dm644 resources/mujoco_stage.desktop -t ~/.local/share/applications
install -Dm644 docs/images/logo.svg ~/.local/share/icons/hicolor/scalable/apps/mujoco_stage.svg
touch ~/.local/share/icons/hicolor   # so that the desktop looks for new icons: without it, it shows a gear
```

The first configure downloads and compiles MuJoCo, so it takes a few minutes. After updating the library (e.g.,
`git pull`), build and install it again.

## Windows

> [!WARNING]
> The support of Windows is experimental: it builds, but the window has not been tested yet. To use the library on Windows
> today, see also [Docker](#docker).

It needs Windows 10, version 1803, or newer, and these programs:

- Visual Studio, with "Desktop development with C++", and CMake
- [Git for Windows](https://gitforwindows.org), whose Git Bash runs the commands below
- [vcpkg](https://github.com/microsoft/vcpkg) in `C:/vcpkg`, with Eigen: `C:/vcpkg/vcpkg install eigen3:x64-windows`

CMake downloads GLFW if it is not installed. Build and install DQ Robotics from source, in a Git Bash opened as administrator:

```shell
git clone https://github.com/dqrobotics/cpp.git dqrobotics && cd dqrobotics
cmake -S . -B build -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake
cmake --build build --config Release --parallel
cmake --install build --config Release
```

If you install it in another folder, give it to `build.sh` with `-DCMAKE_PREFIX_PATH=<folder>`. Then, in the folder of
mujoco_stage:

```shell
./build.sh
cd build/bin/Release && ./demo
```

The programs and the DLL files are in `build/bin/Release`, not in `build/examples`. To install the library, use
`cmake --install build --config Release --prefix <folder>`. The programs that use it need the DLL files of `<folder>/bin` and
`dqrobotics.dll` next to them, or their folders in the `PATH`.

These are not available on Windows yet:

- the [realistic images](gui.md#realistic-images) (Filament)
- the [videos](gui.md#screenshots-and-videos)
- the [cameras](sensors_and_cameras.md) in HEADLESS mode

If Smart App Control is on, Windows can block the programs that you build, since they are not signed.

## Realistic images (Filament)

The [realistic images](gui.md#realistic-images), and the [view mode](visualization.md#view-modes) `REALISTIC` of the window,
are built by default on Linux (x86_64 and arm64) and on macOS (Apple silicon). On Linux they need Vulkan to run, which comes with
the drivers of the GPU. Without it, everything else works. Without a GPU, install the software renderer, which is slower:

```shell
sudo apt install mesa-vulkan-drivers
```

Try the example, whose window opens in the mode `REALISTIC`:

```shell
cd build/examples && ./realistic_images
```

If it says that Filament is not available, or the last button in the top-right corner of the 3D view is disabled, the library
was built without them, or there is no Vulkan. `vulkaninfo --summary` (of the package `vulkan-tools`) lists its devices.

To use it in other projects, install the library again (step 4 above). They need no option: `find_package()` is the same, and
`Simulator::is_renderer_available()` tells them whether Filament can be used.

To install the library without Filament, e.g., to avoid its download (30 MB), configure with the option OFF:

```shell
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMUJOCO_STAGE_BUILD_FILAMENT=OFF
```

The option is kept in the `build` folder. If yours is from version 1.12.0 or before, it is OFF: configure once with
`-DMUJOCO_STAGE_BUILD_FILAMENT=ON`.

### macOS

It needs a Mac with Apple silicon, where the tests pass. Nothing else has to be installed: Filament uses OpenGL there. The
images larger than the screens, and the start of Filament, need the main thread: call `should_close_window()` regularly. To
check it:

```shell
ctest --test-dir build --output-on-failure -R "realistic|image_renderer"
```

## Docker

The compose files of [`docker/`](../docker) build an image with the library installed (Ubuntu 24.04), and run the
[`demo`](../examples/demo.cpp) example.

Ubuntu, without a GPU (the window is drawn in software):

```shell
cd ~/git/mujoco_stage/docker
docker compose up --build
```

Ubuntu, with an NVIDIA GPU and the
[NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html):

```shell
cd ~/git/mujoco_stage/docker
docker compose -f compose.gpu.yaml up --build
```

If the X server refuses the connection, run `xhost +local:root` first.

Windows 11: install [WSL 2](https://learn.microsoft.com/windows/wsl/install) with Ubuntu, and
[Docker Engine](https://docs.docker.com/engine/install/ubuntu/) with its Compose plugin in that Ubuntu (not Docker Desktop).
Then, in the terminal of Ubuntu:

```shell
cd ~/git/mujoco_stage/docker
docker compose -f compose.windows.yaml up --build
```

The window is drawn in software, also with a GPU: WSL only gives OpenGL through Direct3D 12, which is slower here.

macOS (Apple silicon), with Docker Desktop:

```shell
cd ~/git/mujoco_stage/docker
docker compose -f compose.macos.yaml up --build
```

and open the window in the browser, at <http://localhost:6080/vnc.html?autoconnect=true&resize=scale>. It is drawn in
software, because Docker has no access to the GPU of the Mac.

Without a GPU, the window is faster if you turn off Shadow and Reflection in the Visualization panel.

To run another example, give its name, e.g., `docker compose run --rm demo ./gui` (with the same `-f` file).

The [realistic images](gui.md#realistic-images) (Filament) are not in the image by default, which would be larger. To build it
with them, set `FILAMENT=ON` (also with the other `-f` files):

```shell
FILAMENT=ON docker compose run --build --rm demo ./realistic_images
```

Without a GPU, and on macOS and Windows, they are drawn in software, which is slower.

The screenshots and videos taken from the GUI are saved in `docker/captures` of this repository.

## Debian package

`debian/` builds the library as the Debian package `libmujoco-stage` (the library, its headers, the CMake
package and MuJoCo's `libmujoco.so`), the way the [SmartArmStack](https://github.com/SmartArmStack/smart_arm_stack_ROS2)
apt repository builds its C++ libraries. With the prerequisites above, `libmarinholab-sas-core` and `devscripts`
installed:

```shell
bash tools/bump-changelog.sh   # stamps the rolling version YY.MM.NNNN (tools/version.sh)
dpkg-buildpackage -us -uc -b   # the .deb is written to the parent directory
sudo apt install ../libmujoco-stage_*.deb
```

The build downloads MuJoCo, like the CMake build, so it needs network access. The package has the
[realistic images](#realistic-images-filament), and recommends the drivers of Vulkan that they need.
