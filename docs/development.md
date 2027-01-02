# Development

## Running the tests

```shell
cd ~/git/mujoco_stage
ctest --test-dir build --output-on-failure
```

Most tests run in headless mode. The ones that check the window need a display; on a headless machine, run
`xvfb-run -a -s "-screen 0 1280x1024x24" ctest --test-dir build --output-on-failure`, as the
[CI workflow](../.github/workflows/ci.yml) does. To finish sooner, run several at the same time with
`-LE "window|real_time" --parallel 4`, and then the others, which open a window or need real time, one by one with
`-L "window|real_time"`. If Valgrind is installed, an extra test checks the destructor for reads
of uninitialized memory. The videos are only tested if ffmpeg is installed.

Without a display or OpenGL, add `-LE window` to leave out the tests that open a window. The CI workflow does it on macOS
(Apple silicon) if its machine has no accelerated OpenGL, and the tests with the label `real_time` only give a warning there,
since a virtual machine may not keep real time: run all the tests on a real Mac before a release. The tests of the cameras in
HEADLESS mode only run with EGL, so not on macOS nor Windows. On Windows, `ctest` also needs `-C Release`, and the CI workflow
leaves out the tests that open a window: they have not been run there yet.

## Performance

Use a Release build with tests enabled. Close other CPU-intensive programs and run

```shell
cmake --build build --config Release --target performance
```

The same benchmark runs alone during CTest. Use `ctest --test-dir build -C Release -V -R '^performance$'` to see its output.
On Ubuntu, CI also shows the table and annotates warnings. A slow result never fails the build. Errors such as a model that cannot
load or simulations that disagree still fail the test.

Each row shows median nanoseconds per call over seven runs after warm-up, alternating which implementation runs first.
**Added** and **Overhead** compare mujoco_stage with native MuJoCo on the same machine. **Previous** and **Change**
compare the raw mujoco_stage time with the highest earlier version measured in this build directory.

- **step** compares `trigger_next_simulation_step()` in HEADLESS mode with `mj_step()` from the same home keyframe.
  Each run takes 10,000 steps for the manipulator, 5,000 for the quadruped and 1,000 for the humanoid. The test checks final joint positions.
- **distance** compares 100,000 `get_distance()` queries on two small trees of spheres with `mj_geomDistance()` on known geometry IDs.
  Body checks one pair and Branch checks four. The native loop already knows the pairs. The Stage time includes finding the bodies
  by name, choosing collision geometries and returning the closest points. For short calls, look at the added nanoseconds too.

The benchmark warns when Stage adds **more than 30% and 250 ns** to MuJoCo, or when a call grows by **more than 20% and 25 ns**
compared with the previous version. For the second check, if MuJoCo also slowed down, the previous Stage time is scaled up
by the same factor. Repeat warnings on an idle machine before drawing conclusions.

The first run starts a local history under `build/tests/performance/`. Keep this folder across builds on the same machine.
Runs replace only their own version. The benchmark separates configurations by system, architecture, compiler, build type and
MuJoCo version. Ubuntu CI caches results per runner type and Filament setting. A clean build without history still compares with
MuJoCo. Increment the benchmark format number in `tests/CMakeLists.txt` if a workload changes.

## Building the web page

The web page, [juanjqo.github.io/mujoco_stage](https://juanjqo.github.io/mujoco_stage/), is updated on every push to `main`. It has three
parts:

- **The guides**, made with [Sphinx](https://www.sphinx-doc.org) from the Markdown files of `docs`, which are also read on GitHub. The
  pages that are only in the web page, such as the main one and the gallery of examples, are the `.rst` files.
- **The API reference**, made with [Doxygen](https://www.doxygen.nl) from the comments in the code, and the theme
  [Doxygen Awesome](https://github.com/jothepro/doxygen-awesome-css), which is in `docs/doxygen/doxygen-awesome-css`.

- **The live examples**, in `docs/live`: pages that simulate or replay a scene in the browser, with the
  [official package of MuJoCo](https://www.npmjs.com/package/@mujoco/mujoco) for it, and draw it with [three.js](https://threejs.org).
  The scene is the file that **File > Save** writes. `docs/live/get_packages.sh` downloads both packages, with fixed versions. The
  version of MuJoCo should be that of the library. The view does not load meshes nor textures from files yet.

  `tennis_racket` and `solar_system` are simulated in the browser. The images of the planets are those of
  `examples/models/solar_system_scene`, smaller and in WebP. `dodge_ball` is a recording, because its controller is in C++. If you change that
  example, run it and convert its recording again, with the library installed. The distances of the balls, which the program prints,
  are in `dodge_ball.js`:

  ```shell
  cmake -S tools/web_replay -B build/web_replay
  cmake --build build/web_replay
  build/web_replay/web_replay dodge_ball.mjrec docs/live
  ```

To build it locally (it does not need CMake or the dependencies of the library):

```shell
sudo apt install doxygen python3-venv
cd ~/git/mujoco_stage
docs/build_site.sh
xdg-open build/site/index.html
```

The script installs Sphinx in `build/docs-venv`, not in the system. It fails if Sphinx or Doxygen report any warning, and so do the pull
requests. If your Doxygen gives other warnings, use the version in
[`doxygen-pages.yml`](../.github/workflows/doxygen-pages.yml): `DOXYGEN=<path of doxygen> docs/build_site.sh`.
