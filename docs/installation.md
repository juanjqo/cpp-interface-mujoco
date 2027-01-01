# Installation

Three steps: install the dependencies, build the library, and run an example. To try it without installing anything else, see
[Docker](#docker).

## Install the dependencies

<!-- tabs -->

### Ubuntu

```shell
sudo apt install build-essential cmake git libeigen3-dev libglfw3-dev libgl1-mesa-dev libegl-dev
sudo add-apt-repository ppa:dqrobotics-dev/development
sudo apt update && sudo apt install libdqrobotics
```

### macOS

With [Homebrew](https://brew.sh):

```shell
brew install cmake eigen glfw
```

Then build and install [DQ Robotics](https://github.com/dqrobotics/cpp) from source:

```shell
git clone https://github.com/dqrobotics/cpp.git dqrobotics && cd dqrobotics
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
sudo cmake --install build
```

### Windows

> [!WARNING]
> The support of Windows is experimental: it builds, but the window has not been tested yet. To use the library on Windows
> today, see also [Docker](#docker).

It needs Windows 10, version 1803, or newer, and these programs:

- Visual Studio, with "Desktop development with C++", and CMake
- [Git for Windows](https://gitforwindows.org), whose Git Bash runs the commands of this page
- [vcpkg](https://github.com/microsoft/vcpkg) in `C:/vcpkg`, with Eigen: `C:/vcpkg/vcpkg install eigen3:x64-windows`

Then build and install [DQ Robotics](https://github.com/dqrobotics/cpp) from source, in a Git Bash opened as administrator:

```shell
git clone https://github.com/dqrobotics/cpp.git dqrobotics && cd dqrobotics
cmake -S . -B build -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake
cmake --build build --config Release --parallel
cmake --install build --config Release
```

If you install it in another folder, give it to `install.sh`, in the next step, with `-DCMAKE_PREFIX_PATH=<folder>`.

<!-- /tabs -->

CMake downloads the others: see [what each dependency is for](#what-each-dependency-is-for).

## Build and install the library

`install.sh` builds the library and installs it. The first time takes a few minutes, since it downloads and compiles MuJoCo. It asks for your
password at the end, only to install: do not run it with `sudo`. After updating the library (e.g., `git pull`), run it again.

<!-- tabs -->

### Ubuntu

```shell
mkdir -p ~/git && cd ~/git
git clone https://github.com/juanjqo/mujoco_stage.git
cd mujoco_stage
./install.sh
```

### macOS

```shell
mkdir -p ~/git && cd ~/git
git clone https://github.com/juanjqo/mujoco_stage.git
cd mujoco_stage
./install.sh
```

### Windows

```shell
mkdir -p ~/git && cd ~/git
git clone https://github.com/juanjqo/mujoco_stage.git
cd mujoco_stage
./install.sh -DCMAKE_INSTALL_PREFIX=<folder>
```

The programs that use the library need the DLL files of `<folder>/bin` and `dqrobotics.dll` next to them, or their folders in the
`PATH`.

<!-- /tabs -->

You do not have `sudo`? See [Installation without sudo](#installation-without-sudo).

## Run an example

<!-- tabs -->

### Ubuntu

```shell
cd ~/git/mujoco_stage/build/examples && ./demo
```

### macOS

```shell
cd ~/git/mujoco_stage/build/examples && ./demo
```

### Windows

```shell
cd ~/git/mujoco_stage/build/bin/Release && ./demo
```

If Smart App Control is on, Windows can block the programs that you build, since they are not signed. These are not available on
Windows yet:

- the [realistic images](gui.md#realistic-images) (Filament)
- the [videos](gui.md#screenshots-and-videos)
- the [cameras](sensors_and_cameras.md) in HEADLESS mode

<!-- /tabs -->

There are [more examples](examples.md). The rest of this page is optional.

## Options of the build

`install.sh` uses `build.sh`, which only configures and builds everything in the folder `build`: the library, the editor, the examples and the
tests. Both have the same options. Except `--test`, they are those of CMake, which are kept for the next time:

```shell
./build.sh --test    # also run the tests
./install.sh --test  # also run the tests, and install only if all of them pass
./build.sh -DMUJOCO_STAGE_BUILD_EXAMPLES=OFF -DMUJOCO_STAGE_BUILD_TESTS=OFF   # without the examples and the tests
```

With `--test`, it ends with the time of the build and of the tests, to compare computers. To measure a whole build, delete the folder
`build` first: otherwise, only what changed is built.

| Option | What it leaves out |
|---|---|
| `-DMUJOCO_STAGE_BUILD_EXAMPLES=OFF` | The examples |
| `-DMUJOCO_STAGE_BUILD_TESTS=OFF` | The tests |
| `-DMUJOCO_STAGE_BUILD_ROBOTS=OFF` | The [robots library](robots.md) (embedded robot models) |
| `-DMUJOCO_STAGE_BUILD_UMIROBOT=OFF` | Only the [UMIRobot](robots.md#umirobot), whose model is under the GPL |
| `-DMUJOCO_STAGE_BUILD_EDITOR=OFF` | The [editor](gui.md#editor) (`mujoco_stage_editor`) |
| `-DMUJOCO_STAGE_BUILD_FILAMENT=OFF` | The [realistic images](#realistic-images-filament) (Filament) |
| `-DCMAKE_INSTALL_PREFIX=<folder>` | Nothing: it is where to install the library. The default is that of the system (`/usr/local` on Linux) |

The scripts run these commands, which can also be used without them:

```shell
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure   # with --test
sudo cmake --install build && sudo ldconfig  # only install.sh. Without ldconfig on macOS
```

## Installation without sudo

Install the library in a folder of your own, e.g., `~/opt`, instead of a folder of the system:

```shell
./install.sh -DCMAKE_INSTALL_PREFIX=$HOME/opt
```

If you cannot install the dependencies either, install them in the same folder. See
[this guide](https://ros2-tutorial.readthedocs.io/en/latest/cmake/cmake_packages_without_sudo.html) for background.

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
install -Dm644 apps/linux/mujoco_stage.png -t ~/.local/share/icons/hicolor/512x512/apps
rm -f ~/.local/share/icons/hicolor/scalable/apps/mujoco_stage.svg   # the old logo, if you copied it
touch ~/.local/share/icons/hicolor   # so that the desktop looks for new icons: without it, it shows a gear
install -Dm644 resources/mujoco_stage.desktop -t ~/.local/share/applications   # the last one: GNOME reads the icons again after it
```

Do it only if you install the library in a folder of your own: the desktop prefers these copies to the files of `/usr/local`, so an old one
hides the icon of a new version. `./install.sh` warns if a copy is old, and shows the commands to remove it or to update it.

## The editor as an application

The installation adds [`mujoco_stage_editor`](gui.md#editor) to the menu of applications:

- On Linux, search for "mujoco_stage editor". Desktops look for applications in `/usr/local`, but not in a folder of your own. For
  `$HOME/opt`, copy the icon as shown [above](#installation-without-sudo), and then these files (the second one is for the
  double click on recordings):

  ```shell
  install -Dm644 ~/opt/share/applications/mujoco_stage_editor.desktop -t ~/.local/share/applications
  install -Dm644 ~/opt/share/mime/packages/mujoco_stage_editor.xml -t ~/.local/share/mime/packages
  update-mime-database ~/.local/share/mime && update-desktop-database ~/.local/share/applications
  ```

- On macOS, `mujoco_stage_editor.app` is in `/Applications`, or in `~/Applications` if the library is in a folder of your own.
  `-DMUJOCO_STAGE_APPLICATIONS_DIR=<folder>` changes it. The app uses the installed library, so it does not work if you copy it to
  another computer.

## Uninstall

The installation writes the list of its files in `build/install_manifest.txt`. It has only those of the last installation, so look at
their folders before you delete them:

```shell
cut -d/ -f1-4 build/install_manifest.txt | sort | uniq -c
```

Without the `build` folder, build and install the library again with the same options, to have the list. If you installed the library
in a folder of your own, `sudo` is not needed below.

<!-- tabs -->

### Ubuntu

```shell
sudo xargs rm < build/install_manifest.txt
sudo update-desktop-database /usr/local/share/applications
sudo update-mime-database /usr/local/share/mime
sudo ldconfig
```

If you copied files to `~/.local/share` for the icon or the editor, delete them too.

### macOS

```shell
sudo xargs rm < build/install_manifest.txt
sudo rm -rf /Applications/mujoco_stage_editor.app   # or in ~/Applications: what is left of the app
```

### Windows

Delete the folder that you gave to `--prefix`, if it only has this library.

<!-- /tabs -->

This also deletes the MuJoCo that was installed with the library. Some empty folders are left. The editor keeps its recent files and
favorites in `~/.config/mujoco_stage_editor` (macOS: `~/Library/Application Support/mujoco_stage_editor`): delete that folder too if you
do not want them.

## What each dependency is for

| Dependency | How it is obtained |
|---|---|
| [MuJoCo](https://github.com/google-deepmind/mujoco) 4.2.0 | Downloaded and built automatically by CMake (`FetchContent`), and installed together with this library |
| [sas_cpp](https://github.com/MarinhoLab/sas_cpp) (`marinholab_sas_core`) | Its `ThreadManager` runs the physics, viewer and camera threads, and its `Clock`, the loop of the program (`wait_for_next_cycle()`). The installed package is used if found (`libmarinholab-sas-core` from the SmartArmStack apt repository); otherwise it is downloaded and built automatically, and installed together with this library |
| [DQ Robotics C++](https://github.com/dqrobotics/cpp) | Installed in the [first step](#install-the-dependencies) |
| [solver-qpoases](https://github.com/MarinhoLab/solver-qpoases) (`marinholab_solver_qpoases`) | Only for the example [`free_flying_robot`](examples.md): it solves quadratic programs with qpOASES. The installed package is used if found (`libmarinholab-solver-qpoases`, from the same repository as sas_cpp); otherwise it is downloaded and built automatically. It is not installed with this library |
| Eigen3, GLFW, OpenGL | System packages |
| EGL (optional, Linux) | System package. It renders the cameras in HEADLESS mode (no display needed); without it, cameras need WINDOW mode |
| [ffmpeg](https://ffmpeg.org) (optional) | System package (`sudo apt install ffmpeg` or `brew install ffmpeg`). It is only needed to [record videos](gui.md#screenshots-and-videos), not to build the library |
| [Dear ImGui](https://github.com/ocornut/imgui) 1.93.0 (docking branch), [ImGuizmo](https://github.com/CedricGuillemet/ImGuizmo), [ImOGuizmo](https://github.com/fknfilewalker/imoguizmo) and [ImPlot](https://github.com/epezent/implot) 1.1 | For the GUI. Downloaded automatically by CMake and built into the library, with their symbols hidden: they are not installed, and projects that use this library need nothing else (they can use their own ImGui) |
| [Filament](https://github.com/google/filament) (optional, Linux and macOS) | For the [realistic images](gui.md#realistic-images) (`MUJOCO_STAGE_BUILD_FILAMENT`, ON by default on Linux and on macOS with Apple silicon). CMake downloads the library of the official release of MuJoCo (30 MB), which is installed with this one. See [Realistic images (Filament)](#realistic-images-filament) |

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

To use it in other projects, install the library again. They need no option: `find_package()` is the same, and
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
apt repository builds its C++ libraries. With the dependencies above, `libmarinholab-sas-core` and `devscripts`
installed:

```shell
bash tools/bump-changelog.sh   # stamps the rolling version YY.MM.NNNN (tools/version.sh)
dpkg-buildpackage -us -uc -b   # the .deb is written to the parent directory
sudo apt install ../libmujoco-stage_*.deb
```

The build downloads MuJoCo, like the CMake build, so it needs network access. The package has the
[realistic images](#realistic-images-filament), and recommends the drivers of Vulkan that they need.
