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
