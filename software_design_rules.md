# Software design rules of mujoco_stage

**For AI and human agents who change this repository.** Read this file before you write code. It says what must stay true, whatever
the feature is.

- **MUST**: a change that breaks it is not accepted, unless the maintainer agrees first.
- **SHOULD**: the default. If you do something else, say why.
- **Goal**: where the project is going. It is not done yet: do not build it unless you are asked, but do not make it harder.

If a request goes against a rule, say which one and propose another way before you write code. If the code already breaks a rule, do not copy
it, and do not fix it in an unrelated change: report it.

## 1. What mujoco_stage is

mujoco_stage extends what MuJoCo's `simulate` offers: scenes built in code, robots, real time, an editor, visualization, recording and plugins.
It is a C++ library first. The window and `mujoco_stage_editor` are clients of its API.

When two goals conflict, this is the order:

1. **Correct physics**: the same results as MuJoCo.
2. **Stability**: no crashes, deadlocks or lost work.
3. **Performance**: practically that of MuJoCo.
4. **Ease of use**: short programs, clear names and clear errors.
5. **New features.**

## 2. Performance: zero-cost abstraction

The idea is that of C++ over C: **you do not pay for what you do not use**, and what you use costs about the same as writing it with the C API
of MuJoCo. The window and other features can have a cost, but it must be small, known, and out of the physics whenever possible.

- **P1. MUST:** a step without optional features costs practically the same as `mj_step()`, and gives the same result.
- **P2. MUST:** a feature that is off adds no allocation, copy, lock or thread to the step. A check of a flag is fine.
- **P3. MUST:** the thread that steps the simulation never waits for the window, the cameras, a file or a network. Under `physics_mutex_`, copy what
  you need and work outside, as `Cameras.h`, `Filament.h` and `Recording.h` do.
- **P4. MUST:** no allocation, search by name or output to the terminal in each step. Allocate when the model changes.
- **P5. SHOULD:** prefer the types of the API (DQ, Eigen) at the border, and plain arrays of MuJoCo inside the hot paths. See
  `pose_from_mujoco()` in `src/Simulator.cpp`.
- **P6. MUST:** measure before and after a change in the hot paths: `_physics_tick()`, `_step()`, `_compute_step()`, `_publish_state()`, the getters and the
  commands. Use a Release build, compare with `mj_step()` on the same model, repeat it, and give the numbers.

Reference for P1 (version 2.55.1, 2 January 2027, one Linux computer, HEADLESS, `trigger_next_simulation_step()`, medians of two runs):

| Model | `mj_step()` | Cost added by mujoco_stage |
|---|---|---|
| Generic manipulator | 1.8 µs | 0.11 to 0.16 µs |
| Generic quadruped | 4.8 µs | 0.15 to 0.17 µs |
| Generic humanoid | 30 µs | from nothing measurable to 1.0 µs |

The joint positions were identical after 10 000 steps or more. It does not cover the real-time mode, the window, nor the plugins. Run
`cmake --build build --config Release --target performance` before and after a change. The [benchmark](docs/development.md#performance)
compares steps and distance queries with MuJoCo and the previous measured version. Timing warnings are advisory.

## 3. Platforms

| Priority | Platform | What is expected |
|---|---|---|
| 1 | Ubuntu, and then other GNU/Linux distributions | Everything works |
| 2 | macOS on Apple silicon | Everything works, unless the system itself does not allow it |
| 3 | Windows 11 | Experimental. It builds and passes its CI tests, but some features are missing |

- **S1. MUST:** a feature works on Ubuntu and macOS. If it cannot on one of them, document it and give a clear error, not a crash.
- **S2. MUST:** a change does not break the Windows build.
- **S3. MUST:** keep the code of each system in few places, behind one interface. The public API is the same everywhere, also without an optional part
  (e.g., `is_renderer_available()` tells whether Filament is there).
- **S4. MUST:** windows and events stay in the main thread, as GLFW requires.
- **S5. MUST:** say what you could not test. CI on macOS may have no accelerated OpenGL, and does not check real time strictly. CI on Windows does
  not run the tests of the window. Give the exact commands to test it on a real computer.

## 4. Compatibility with MuJoCo

- **M1. MUST:** any valid MJCF file that `simulate` opens, with the same version of MuJoCo, can be opened here with the same physics.
- **M2. MUST:** the files of `save_model()` and `save_robot()` open in `simulate`, with the version of MuJoCo in `dependencies.cmake` or a later one, and with
  the same physics. `simulate` ignores what only mujoco_stage has.
- **M3. MUST:** store what only mujoco_stage understands as `<custom><text>` elements, with the prefix `mujoco_stage_`. Use `src/SceneTexts.h`. Never invent MJCF
  elements or attributes.
- **M4. MUST:** nothing in those texts changes the physics. If it affects masses, contacts, joints or actuators, use standard MJCF.
- **M5. MUST:** test a change of what is saved with plain MuJoCo (`mj_loadXML()`), and also save, load and compare. `tests/test_interface.cpp` has examples.
- **M6. MUST:** do not patch the physics of MuJoCo. Extend it with its own mechanisms, e.g., engine plugins. A model that uses an engine plugin that is not
  from MuJoCo needs that library in `simulate` too: document it.
- **M7. SHOULD:** use the names and the units of MuJoCo for its concepts.

## 5. The API comes first

**Everything that the GUI does is done with a public method**, so that a program can do the same.

- **A1. MUST:** for a new control, first add the public method, with its getter if it has a state, then its test, and then the control.
- **A2. MUST:** the GUI runs the same code as the method. It draws in the viewer thread, so it sends a request that the main thread runs: see
  `MujocoGui::_call()` and `Requests` in `src/Gui.h`. It never changes the model or the data directly.
- **A3. MUST:** what does not need a window also works in HEADLESS mode.
- **A4. MUST:** the defaults of the editor are in `apps/mujoco_stage_editor.cpp`, set with the public API, and not in the library.
- **A5. MUST:** the public headers do not expose MuJoCo, sas_cpp, GLFW, OpenGL, Dear ImGui nor Filament. They only have the standard library, DQ Robotics and Eigen.
  Internal members go in `Impl`.
- **A6. MUST:** the rate of a loop is explicit: `sim.run(500, callback)`. Do not add a `run()` without a frequency.
- **A7. SHOULD:** a small program stays small. Required arguments first, then those with sensible defaults. Prefer an `enum class` to several `bool`.
- **A8. MUST:** wrong arguments throw `std::invalid_argument`, and other failures `std::runtime_error`. The message says the method, what is wrong and, if possible, what to do.
  Check everything before changing anything, so that a failed call leaves the simulation as it was.
- **A9. MUST:** the documentation says the units, the frame of reference, and from which thread it can be called. Poses are unit dual quaternions.

### Ready for Python

**Goal:** bindings with pybind11. They do not exist, and no dependency on Python is needed now. But each new public signature MUST be easy to bind:

- **B1.** Use `bool`, numbers, `std::string`, `std::vector`, `std::map`, `std::optional`, `enum class`, Eigen, DQ, and structs with public members.
- **B2.** No raw pointers, output arguments, C arrays, `void*`, public templates nor macros as the only way to do something. Return a struct for several values.
  Avoid `std::initializer_list` (`SceneBuilder::set_gravity()` is an old exception).
- **B3.** Return by value what another thread can change. Do not return references or pointers to the data of the simulation.
- **B4.** Overloads must be different for Python too. It has no `float` against `double`, and `bool` is also an `int`.
- **B5.** Callbacks are `std::function`. Say which thread calls them and until when their arguments are valid. A Python callback needs the GIL, and a method that waits
  must be able to release it.
- **B6.** Name the arguments well, with the same names in the header and in the source: they will be the keyword arguments of Python.
- **B7.** Virtual classes, such as `Plugin`, stay small, so that they can have a trampoline. Python in `before_step()` would stop the physics while it runs: there must always be
  an alternative that does not need it.

### Versions and compatibility

- **V1. MUST:** raise the version in the `project()` of `CMakeLists.txt` with each change of the library or its programs: the last number for fixes, and the second one for new features
  or any change of the code of the public headers. Changes only in the documentation do not need it. Check first whether an uncommitted change already raised it.
- **V2. MUST:** when the second number changes, run this and include the file. The test `public_headers` checks it, since plugins depend on it:

  ```shell
  cmake -D UPDATE=ON -P tests/public_headers.cmake
  ```

- **V3. MUST:** do not remove or rename something public, nor change what it does, without the agreement of the maintainer. It needs a new first number and a guide, as
  [docs/migration.md](docs/migration.md).
- **V4. MUST:** the recordings (`.mjrec`) and the scenes of previous versions still open. Do not replace the files of `tests/recordings`: add new ones.

## 6. C++ and style

- **C1. MUST:** C++20 in the sources. The public headers only use C++17, and programs can be C++17. The tests are built in C++17 to check it. The examples can use C++20.
- **C2. MUST:** RAII for memory, threads, locks, contexts and files. No `new` or `delete` without an owner. Pair each `mj_make*`/`mj_load*` with its `mj_delete*`.
- **C3. MUST:** only standard C++, without compiler extensions, except those that a system needs, behind a check of it. It has to build with GCC, Apple Clang and MSVC.
- **C4. SHOULD:** use modern C++ where it makes the code clearer or faster, and not to show it.
- **C5. MUST:** follow the style of the file: 4 spaces, braces on their own line, `snake_case` for functions and variables, `PascalCase` for classes, `UPPER_CASE` for the public enums and
  their values, `member_` for members, and `_method()` for internal methods. Lines of about 140 characters at most.
- **C6. MUST:** each file starts with the license header of the others.
- **C7. MUST:** no `using namespace` in headers nor examples. Declare each name: `using mujoco_stage::Simulator;`.
- **C8. MUST:** do not reformat, rename or move code that is not part of the change.

## 7. Architecture

The comments of `src/Simulator.cpp` (threads and locks) and of the internal headers in `src` explain the structure. Read those of what you will change.

- **D1. MUST:** dependencies go in one direction: applications, examples, robots and plugins → public API → internal classes → MuJoCo. The library never depends on a robot, a
  driver, ROS or the editor.
- **D2. SHOULD:** put a new feature in its own files in `src`, with a small interface that can be tested. `Simulator.cpp` and `Gui.cpp` are already very large: add only the
  connection there.
- **D3. MUST:** choose the smallest way to extend it:

  | You want to add | Put it in |
  |---|---|
  | A driver, a controller, a network connection, a tool | A `Plugin`, in another repository if it is not general |
  | An actuator, a sensor or a shape of the physics | An engine plugin of MuJoCo |
  | A real robot | [mujoco_stage_robots](https://github.com/juanjqo/mujoco_stage_robots) |
  | More models of objects | [mujoco_stage_assets](https://github.com/juanjqo/mujoco_stage_assets). Those that are embedded here stay here |
  | Something most users need | The library, through the public API |

- **D4. MUST:** before you add a resource, know who owns it, which threads use it, what invalidates it, and who stops its users before it is destroyed.
- **D5. MUST:** several simulators can exist at once in a program. No global state that can change, except what a library requires (e.g., GLFW), and then protected.
- **D6. MUST:** use names, and not stored MuJoCo ids or pointers, for what lives longer than a model. An edit can change the ids. Handle removed and renamed elements.
- **D7. MUST:** a new type of element works in all of this: building a scene, `edit_scene()`, rename, duplicate, remove, undo and redo, save and load, reset, and replay.
- **D8. MUST:** a failed edit or load leaves the previous scene working.

### Threads and locks

| Thread | What it does |
|---|---|
| Main | Window events, loading and editing the model, starting and stopping, and the plugins, except `before_step()` |
| Physics | Steps in real time, `before_step()`, and publishes the state |
| Viewer | Draws the window and the GUI |
| Cameras, recording, capture | Work with copies |
| Those of the program | Read and command, with the methods documented for any thread |

- **T1. MUST:** take the locks in the order written in the *Threads* comment of `src/Simulator.cpp`. Read it before you add or take one, and update it if you change it:
  steps of the plugins → `model_lock_` → `viewer_mutex_` → `physics_mutex_` → `state_mutex_` or `command_mutex_`. Those that it calls leaves are held alone at the end.
- **T2. MUST:** do not call code of the user (callbacks, plugins) while holding an internal lock. The only exception is the turn of the steps of the plugins.
- **T3. MUST:** a method for any thread holds `use_model()` while it uses the model. One that changes the model does not hold it: it would wait forever.
- **T4. MUST:** while the simulation runs, getters read the published copy (`read_state()`). If you read a new field of `mjData`, copy it in `_publish_state()`, only if it is needed, and
  measure it.
- **T5. MUST:** every thread has an owner that stops it and waits for it. No detached threads. An exception never leaves a thread.
- **T6. MUST:** a replay and a stepped simulation are deterministic: with the same state and commands, the same result. Do not use the clock or unseeded random numbers in the physics.

## 8. Remote API

**Goal**, for the future: control the simulator from other processes and languages, as the remote API of CoppeliaSim, but with the best performance possible. Do not start it
unless you are asked. To keep it possible:

- **R1.** It is a client of the public API, as the GUI. What it needs and the API lacks is added to the API first.
- **R2.** It is optional, as a plugin or a separate target. If it is off, it costs nothing, and the library does not get its dependencies.
- **R3.** The network and the serialization are never in the physics thread nor under its locks. Commands and states go through bounded buffers, with a clear rule when they are full.
- **R4.** One message can have many values, e.g., the whole state of a robot. No round trip for each joint.
- **R5.** The protocol has a version and does not depend on a language, so that new clients do not change the server.
- **R6.** It supports real time and also lockstep: the client decides when to step, and the results can be repeated.
- **R7.** By default, it only listens on the local computer. Everything that arrives is checked.

## 9. Documentation

- **W1. MUST:** everything public has a Doxygen comment: what it does, its arguments with units, what it throws, its thread, and an example if it helps. Types are documented in the headers, and
  the methods of `Simulator` and `SceneBuilder`, in their `.cpp` file, with only a short comment in the header.
- **W2. MUST:** Doxygen only reads the files in `INPUT` of the `Doxyfile`. If you document public methods in another `.cpp`, add it there.
- **W3. MUST:** update what the user reads in the same change: [docs/api.md](docs/api.md), the guide of the subject in `docs`, and the README if it is an important feature. A new page of `docs` has to
  be in a `toctree`.
- **W4. MUST:** the web page builds without warnings, since they are errors in CI, and it is published from `main`:

  ```shell
  docs/build_site.sh
  ```

- **W5. MUST:** the Markdown files work both on GitHub and in the web page, so use relative links.
- **W6. MUST:** the code, its comments, the GUI, the documentation and the commit messages are in plain English, with short sentences. Comments say why, not what the code already says.
- **W7. SHOULD:** a new feature has an example: a short one in `examples/basics` or a complete one in `examples`. The examples are code that users copy.

## 10. Tests and quality

- **Q1. MUST:** each feature and each fix has a test that fails without it. Add it to `tests/test_interface.cpp`, to the map in its `main()`, and to `tests/CMakeLists.txt`.
- **Q2. SHOULD:** test in HEADLESS mode. Use the label `window` only if it opens a window, and `real_time` only if it compares with the clock.
- **Q3. MUST:** think of these cases, and test those that apply: no model loaded, wrong names and sizes, paused, running, stepped, replay, reset, an edit while it runs, another model,
  two simulators, and destruction with everything active.
- **Q4. MUST:** run the tests before you say that it is finished:

  ```shell
  cmake --build build -j$(nproc)
  ctest --test-dir build --output-on-failure -LE "window|real_time" --parallel 4
  ctest --test-dir build --output-on-failure -L "window|real_time"
  ```

- **Q5. MUST:** do not weaken, skip or delete a test to make CI pass. Do not raise a tolerance without explaining why.
- **Q6. MUST:** report honestly: what you ran, what failed, and what you did not test.

## 11. Dependencies, licenses and security

- **L1. MUST:** do not add a dependency without the agreement of the maintainer. Prefer the standard library and what is already here.
- **L2. MUST:** fix the version or the commit of what CMake downloads, in `dependencies.cmake`. The library works without an internet connection once it is built.
- **L3. MUST:** the code is LGPL-3.0-or-later. Nothing with GPL is linked or embedded here. For third-party code, models, fonts and images, check the license, install it, and add it to
  [docs/third_party.md](docs/third_party.md).
- **L4. MUST:** libraries that are built into this one hide their symbols, so that they do not conflict with those of the program. CI checks it for Dear ImGui.
- **L5. MUST:** treat models, recordings and scenes as files that can be wrong or malicious: check sizes and paths, and never run code because a file asks for it. A scene does not load
  plugins by itself.
- **L6. MUST:** never overwrite or lose the work of the user without asking. No telemetry.

## 12. How to work in this repository

1. Read this file, and the code and the guide of what you will change. Look for a similar feature and follow it.
2. Keep the change small and with one purpose. Ask if there is a real decision of design. Otherwise, choose the simplest way and say it.
3. Do it in this order: public API, implementation, tests, GUI, documentation, example, version.
4. Do not commit, push, publish or open a pull request unless the maintainer asks for it. Give a commit message ready to copy: an imperative first line, and then what changes for the user.
5. Do not add lines about AI tools to commits or pull requests. Keep the descriptions short.

### Before you finish

- [ ] The step is as fast as before, measured if a hot path changed (P1 to P6)
- [ ] It works on Ubuntu and macOS, and does not break Windows, or it says what was not tested (S1 to S5)
- [ ] What is saved opens in plain MuJoCo, with the same physics (M1 to M5)
- [ ] The GUI only uses the public API, and it also works in HEADLESS mode (A1 to A3)
- [ ] The public headers are C++17, without internal types, and easy to bind in Python (A5, B1 to B7, C1)
- [ ] The order of the locks is respected, and threads and resources end well (D4, T1 to T5)
- [ ] There are tests, and all of them pass (Q1 to Q6)
- [ ] The documentation is updated and builds without warnings (W1 to W5)
- [ ] The version and `tests/public_headers.txt` are right (V1, V2)
