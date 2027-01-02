# Contributing to mujoco_stage

Thank you for your interest in mujoco_stage. Bug reports, fixes, documentation and ideas are welcome.

This page says how a change gets into `main`. What the code has to respect is in [software_design_rules.md](software_design_rules.md): read it before you
write code.

## Where to start

| You have | What to do |
|---|---|
| A bug | Open an [issue](https://github.com/juanjqo/mujoco_stage/issues) |
| A small fix, or a change of the documentation | Open a pull request |
| A new feature, a change of the public API or of what something does, or a new dependency | Open an issue first, and wait for an agreement before you write the code |
| The model of a real robot | Go to [mujoco_stage_robots](https://github.com/juanjqo/mujoco_stage_robots) |
| More objects or environments | Go to [mujoco_stage_assets](https://github.com/juanjqo/mujoco_stage_assets) |

A driver, a controller or a connection to a network can be a [plugin](docs/plugins.md) in your own repository. It does not need a change here.

## Reporting a bug

Say:

- The version of mujoco_stage, or the commit, and your system.
- What you did, what you expected, and what happened, with the complete error message.
- The smallest program or XML file that shows it.
- Whether it also happens in MuJoCo's `simulate`, if it is about the physics or about opening a file.

## Making a change

1. Fork the repository, and make a branch from `main`.
2. [Install the dependencies](docs/installation.md), and build it:

   ```shell
   cmake -S . -B build
   cmake --build build -j$(nproc)
   ```

3. Make the change, with its tests and its documentation. Each pull request has only one purpose: leave other fixes and changes of format for another one.
4. Run the tests. [Development](docs/development.md) explains how to do it without a display, and how to build the web page:

   ```shell
   ctest --test-dir build --output-on-failure -LE "window|real_time" --parallel 4
   ctest --test-dir build --output-on-failure -L "window|real_time"
   ```

5. Raise the version in `CMakeLists.txt` if the library or its programs change, as the
   [design rules](software_design_rules.md#versions-and-compatibility) say. The maintainer may adjust it when the change is merged.

Write the commit messages in English: a first line that says what the commit does, such as *Add a sensor of distance*, and then, if it is needed, what changes for
the user.

## Opening a pull request

1. Open it as a draft. In a few lines, say what changes and why, what you tested and on which system, and what you could not test. Link its issue, if there is one.
2. Wait for CI, which builds and tests it on Ubuntu, macOS and Windows, and builds the web page. If something fails, fix it in the same pull request.
3. When everything passes, mark it as ready for review.
4. The maintainer reviews it, and may ask for changes.
5. If it is accepted, the maintainer merges it, usually as a single commit.

One person maintains this project, so a review can take some time. A change can also be rejected although it works, if it does not fit the project or is hard to
maintain. This is why it is better to talk about the large ones first.

## Using AI

You can use AI tools. The person who opens the pull request is responsible for it: understand the change, test it, and answer the questions of the review yourself. Give
[software_design_rules.md](software_design_rules.md) to your agent, and do not let it open issues or pull requests without your review.

## License

mujoco_stage is under the [LGPL-3.0-or-later](LICENSE). By contributing, you agree to publish your contribution under this license, and you confirm that you have the right to do it.

If you include code, models, images or fonts from others, say where they come from and what their license is. Nothing under the GPL can be included in this repository.
