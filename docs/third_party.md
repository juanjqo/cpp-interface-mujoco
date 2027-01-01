# Third-party software and licenses

Copyright (C) 2025-2026 Juan Jose Quiroz Omana. Licensed under the [LGPL-3.0-or-later](../LICENSE), which supplements
the [GPL-3.0](../COPYING).

This project uses [DQ Robotics](https://github.com/dqrobotics/cpp) (LGPL-3.0-or-later) and
[MuJoCo](https://github.com/google-deepmind/mujoco) (Apache-2.0), which is downloaded at
build time and installed with the library; the mouse and scroll handling of the viewer is adapted from MuJoCo's
`sample/basic.cc`. Its threads are run by [sas_cpp](https://github.com/MarinhoLab/sas_cpp) (LGPL-3.0), which prints
its license notice when a thread is created. The example `free_flying_robot` uses
[solver-qpoases](https://github.com/MarinhoLab/solver-qpoases) (LGPL-2.1), with qpOASES (LGPL-2.1), which is not installed with the library. The model of `GenericHumanoidRobot` has the data (not the meshes) of the
G1 model of [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco) (BSD-3-Clause, see
[its license](../cmake/third_party/unitree_mujoco/LICENSE)). It is not a product of Unitree Robotics.

The [assets](scene_builder.md#assets), and the laboratory, the Christmas scene, the solar system and the cup of coffee of the examples, were made for this
project, with the scripts of `tools/laboratory`, `tools/christmas`, `tools/solar_system` and `tools/coffee_cup`, and have its license. Suzanne is the monkey of [Blender](https://www.blender.org).

The capybaras of the logo, of the assistant of the editor and of the web page were designed by Camila Andrea Quiroz Omana, and are licensed
under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/): if you use them, say who designed them. Their
[license](https://github.com/juanjqo/mujoco_stage/blob/main/docs/_static/capybaras/LICENSE.txt) has an example.

The GUI is made with [Dear ImGui](https://github.com/ocornut/imgui), [ImPlot](https://github.com/epezent/implot),
[ImGuizmo](https://github.com/CedricGuillemet/ImGuizmo) and [ImOGuizmo](https://github.com/fknfilewalker/imoguizmo) (all
MIT), which are downloaded at build time and built into the library. Its font is
[Roboto](https://fonts.google.com/specimen/Roboto) (Apache-2.0, see
[its notice](../cmake/third_party/roboto/NOTICE)), from the sources of Dear ImGui. The [texts](visualization.md#texts) of the 3D
view and the [callouts](visualization.md#callouts) have its letters too, also without the GUI. Those of the callouts are drawn with stb_truetype
(MIT or public domain), which is in the sources of Dear ImGui.

The other [fonts](visualization.md#fonts) of the callouts are also built into the library, without changes: Roboto Condensed (Apache-2.0), and
[Liberation Serif](https://github.com/liberationfonts), [Cousine](https://fonts.google.com/specimen/Cousine) and
[Comic Neue](https://github.com/crozynski/comicneue) (SIL Open Font License 1.1). See
[their notices](../cmake/third_party/fonts/NOTICE).

The [realistic images](gui.md#realistic-images), if the library was built with them, are rendered with
[Filament](https://github.com/google/filament) (Apache-2.0), through the library `libmujoco_filament.so` of the official release
of MuJoCo, which is installed with this one, with its license and the notices of its dependencies. The shader of the
glass ([`resources/filament/glass.mat`](https://github.com/juanjqo/mujoco_stage/blob/main/resources/filament/glass.mat)) is one of MuJoCo (Apache-2.0), changed.

The [live examples](https://juanjqo.github.io/mujoco_stage/live/tennis_racket.html) of the web page run MuJoCo in the browser, with
its official package, and draw the scene with [three.js](https://threejs.org) (MIT). Both are downloaded when the page is built, and
their licenses are [published with it](https://github.com/juanjqo/mujoco_stage/blob/main/docs/live/licenses.txt). They are not part of
the library.

The API reference of the web page has the theme [Doxygen Awesome](https://github.com/jothepro/doxygen-awesome-css) 2.5.0 (MIT, see
[its license](https://github.com/juanjqo/mujoco_stage/blob/main/docs/doxygen/doxygen-awesome-css/LICENSE)). It is not part of the library.

The installation includes the licenses, in `share/doc/mujoco_stage`: those of this library, and those
of MuJoCo and of the libraries built into it (`third_party/`: libccd, LodePNG, MarchingCubeCpp, miniz, Qhull,
tinyobjloader and TinyXML-2), of the libraries and the fonts of the GUI and of the callouts, and of the G1 model.
