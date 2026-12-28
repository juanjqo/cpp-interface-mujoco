# Development

## Running the tests

```shell
cd ~/git/mujoco_stage
ctest --test-dir build --output-on-failure
```

Most tests run in headless mode. The ones that check the window need a display; on a headless machine, run
`xvfb-run -a -s "-screen 0 1280x1024x24" ctest --test-dir build --output-on-failure`, as the
[CI workflow](../.github/workflows/ci.yml) does. If Valgrind is installed, an extra test checks the destructor for reads
of uninitialized memory. The videos are only tested if ffmpeg is installed.

Without a display or OpenGL, add `-LE window` to leave out the tests that open a window. The CI workflow does it on macOS
(Apple silicon) if its machine has no accelerated OpenGL, and the tests with the label `real_time` only give a warning there,
since a virtual machine may not keep real time: run all the tests on a real Mac before a release. The tests of the cameras in
HEADLESS mode only run with EGL, so not on macOS nor Windows. On Windows, `ctest` also needs `-C Release`, and the CI workflow
leaves out the tests that open a window: they have not been run there yet.

## Building the documentation

The documentation of all the classes and methods is at
[juanjqo.github.io/mujoco_stage](https://juanjqo.github.io/mujoco_stage/). It is generated with
[Doxygen](https://www.doxygen.nl) from the comments in the code, and updated on every push to `main`.

To build it locally (it does not need CMake or the dependencies of the library):

```shell
sudo apt install doxygen
cd ~/git/mujoco_stage
doxygen
xdg-open build/docs/index.html
```

Pull requests fail if Doxygen reports any warning. To run the same check (if its result is different, use the version of
Doxygen in [`doxygen-pages.yml`](../.github/workflows/doxygen-pages.yml)):

```shell
( cat Doxyfile; echo "WARN_AS_ERROR = FAIL_ON_WARNINGS" ) | doxygen -
```
