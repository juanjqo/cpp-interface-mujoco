:html_theme.sidebar_secondary.remove:

============
mujoco_stage
============

A C++ toolkit for `MuJoCo <https://mujoco.org>`_ to build scenes, simulate and control robots in real time, and
visualize, record and replay simulations. Poses are unit dual quaternions, with
`DQ Robotics <https://dqrobotics.github.io>`_.

.. raw:: html

   <video class="cover" autoplay muted loop playsinline poster="_static/demo.jpg"
          aria-label="The demo example: a humanoid, two manipulators, two quadrupeds and a mobile manipulator in a warehouse">
     <source src="_static/demo.mp4" type="video/mp4">
   </video>

.. button-ref:: get_started
   :ref-type: doc
   :color: primary
   :shadow:
   :align: center

   Get started

.. rubric:: Try it in your browser
   :heading-level: 2

There is nothing to install: MuJoCo runs in the page.

.. grid:: 1 2 3 3
   :gutter: 3

   .. grid-item-card:: The solar system
      :img-top: _static/solar_system.jpg
      :img-alt: The Sun and the eight planets, with their orbits
      :link: live/solar_system.html

      Fly to the planets, or make them fall into a Sun that is 500 times heavier.

   .. grid-item-card:: Dodging tennis balls
      :img-top: _static/dodge_ball.jpg
      :img-alt: A humanoid bends backwards while tennis balls pass over it
      :link: live/dodge_ball.html

      Replay a simulation in slow motion, and look at it from any side.

   .. grid-item-card:: The tennis racket theorem
      :img-top: _static/tennis_racket.jpg
      :img-alt: Three tennis rackets that float, each one turning about a different axis
      :link: live/tennis_racket.html

      Tap a racket that spins in the air, and see which one turns over.

.. rubric:: What you can do
   :heading-level: 2

.. grid:: 1 2 3 3
   :gutter: 3
   :margin: 0 4 0 0

   .. grid-item-card:: Simulate
      :link: simulation
      :link-type: doc

      In real time, in its own thread, or step by step, with a window or without it.

   .. grid-item-card:: Build scenes
      :link: scene_builder
      :link-type: doc

      Floors, terrains, objects, meshes and robots placed in code, also while the simulation runs.

   .. grid-item-card:: Use robots
      :link: robots
      :link-type: doc

      Generic arms, quadrupeds, humanoids and mobile bases, with their DQ Robotics kinematics.

   .. grid-item-card:: Read sensors and cameras
      :link: sensors_and_cameras
      :link-type: doc

      IMUs, force/torque and touch sensors, rangefinders, and images with depth.

   .. grid-item-card:: Work in the GUI
      :link: gui
      :link-type: doc

      Move the robots, plot signals, record videos, and edit models with ``mujoco_stage_editor``.

   .. grid-item-card:: Draw and measure
      :link: visualization
      :link-type: doc

      Frames, trajectories, centers of mass, contacts, distances and support polygons.

.. figure:: images/editor.jpg
   :alt: The editor, with a yellow quadruped with an arm next to the red wheel of a valve, in an industrial plant
   :target: gui.html#editor

   The editor, with two robots of `mujoco_menagerie <https://github.com/google-deepmind/mujoco_menagerie>`_ in the
   industrial plant of `mujoco_stage_assets <https://github.com/juanjqo/mujoco_stage_assets>`_.

.. warning::
   .. figure:: https://github.com/juanjqo/capybara_toolkit/assets/23158313/2e0dbd2d-9b12-4930-9ffe-511d8270de03
      :alt: A capybara
      :class: dark-light
      :width: 250px
      :align: left

      Capybara designed by Camila Andrea Quiroz Omana, `CC BY 4.0 <https://creativecommons.org/licenses/by/4.0/>`__

   This project is experimental and under active development. Do not use it for production or important demos.

.. toctree::
   :hidden:

   get_started
   guides
   gallery
