# The cup of coffee

The paper cup of the example [`free_flying_robot`](../../free_flying_robot.cpp), 0.12 m high: the cup, its sleeve of cardboard and its
lid, with the logo. The origin of the meshes is the center of the cup.

Everything is made with the script of [`tools/coffee_cup`](../../../tools/coffee_cup), without files of others: the letters of the images
are Roboto, the font of the GUI (Apache-2.0). It has the license of mujoco_stage (LGPL-3.0-or-later),
except the capybara of the logo, designed by Camila Andrea Quiroz Omana ([CC BY 4.0](../../../docs/_static/capybaras/LICENSE.txt)).

To make it again (NumPy and Pillow), after building the library, which downloads the font:

```bash
cd tools/coffee_cup
python3 coffee_cup.py ../../examples/models/coffee_cup ../../build/_deps/imgui-src/misc/fonts/Roboto-Medium.ttf
```
