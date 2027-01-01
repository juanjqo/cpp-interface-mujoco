========
Examples
========

They are built with the library, in ``build/examples``. These are some of them: see :doc:`all the examples <examples>`.

.. grid:: 1 2 2 2
   :gutter: 3

   .. grid-item-card:: demo
      :img-top: _static/demo.jpg
      :link: https://github.com/juanjqo/mujoco_stage/blob/main/examples/demo.cpp

      Several robots in a warehouse, each one with its controller.

   .. grid-item-card:: flying_kick
      :img-top: _static/flying_kick.jpg
      :link: https://github.com/juanjqo/mujoco_stage/blob/main/examples/flying_kick.cpp

      A humanoid jumps while it turns, and kicks a ball against a wall of cardboard boxes.

   .. grid-item-card:: dodge_ball
      :img-top: _static/dodge_ball.jpg
      :link: https://github.com/juanjqo/mujoco_stage/blob/main/examples/dodge_ball.cpp

      A humanoid driven by torques bends backwards to dodge tennis balls.

      .. raw:: html

         <a class="live" href="live/dodge_ball.html">See it live in your browser</a>

   .. grid-item-card:: laboratory
      :img-top: images/laboratory.jpg
      :link: https://github.com/juanjqo/mujoco_stage/blob/main/examples/laboratory.cpp

      A room made for the realistic images, here with the UMIRobot of mujoco_stage_robots on the bench.

   .. grid-item-card:: welding
      :img-top: _static/welding.jpg
      :link: https://github.com/juanjqo/mujoco_stage/blob/main/examples/welding.cpp

      An arm welds two plates, with sparks and smoke that are only drawn.

   .. grid-item-card:: candles
      :img-top: _static/candles.jpg
      :link: https://github.com/juanjqo/mujoco_stage/blob/main/examples/candles.cpp

      An arm with a torch lights candles, whose flames are only drawn.

   .. grid-item-card:: laser_cutting
      :img-top: _static/laser_cutting.jpg
      :link: https://github.com/juanjqo/mujoco_stage/blob/main/examples/laser_cutting.cpp

      An arm follows a square with a laser that is only drawn, and the piece falls.

   .. grid-item-card:: marker
      :img-top: _static/marker.jpg
      :link: https://github.com/juanjqo/mujoco_stage/blob/main/examples/marker.cpp

      An arm draws roses with a marker on a disc that turns.

   .. grid-item-card:: slicing
      :img-top: _static/slicing.jpg
      :link: https://github.com/juanjqo/mujoco_stage/blob/main/examples/slicing.cpp

      An arm cuts a watermelon in slices, and each one is another object.

   .. grid-item-card:: free_flying_robot
      :img-top: _static/free_flying_robot.jpg
      :link: https://github.com/juanjqo/mujoco_stage/blob/main/examples/free_flying_robot.cpp

      A cup of coffee flies between spheres without touching them, with a quadratic program and dual quaternions.

   .. grid-item-card:: solar_system
      :img-top: _static/solar_system.jpg
      :link: https://github.com/juanjqo/mujoco_stage/blob/main/examples/solar_system.cpp

      The Sun and its eight planets, moved only by Newton's law of universal gravitation.

      .. raw:: html

         <a class="live" href="live/solar_system.html">Try it live in your browser</a>

   .. grid-item-card:: sun_earth_moon
      :img-top: _static/sun_earth_moon.jpg
      :link: https://github.com/juanjqo/mujoco_stage/blob/main/examples/sun_earth_moon.cpp

      How long are a year and a month? The simulation measures them, with the real masses and distances.

   .. grid-item-card:: tennis_racket
      :img-top: _static/tennis_racket.jpg
      :link: https://github.com/juanjqo/mujoco_stage/blob/main/examples/tennis_racket.cpp

      The Dzhanibekov effect: the racket in the middle turns over again and again, although nothing touches it.

      .. raw:: html

         <a class="live" href="live/tennis_racket.html">Try it live in your browser</a>

   .. grid-item-card:: christmas
      :img-top: _static/christmas.jpg
      :link: https://github.com/juanjqo/mujoco_stage/blob/main/examples/christmas.cpp

      A humanoid rides a sled around a Christmas tree, while it snows.

.. admonition:: Was Newton right?
   :class: newton

   The planets of ``solar_system`` and ``sun_earth_moon`` are moved only by his law of universal gravitation, with their real
   masses. The programs measure how long a year is, and compare it with the real one.

.. toctree::
   :hidden:

   All the examples <examples>
