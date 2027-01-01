==============
Basic examples
==============

Short programs, with a single idea each. Copy one, and change it.

They are also in the folder `examples/basics <https://github.com/juanjqo/mujoco_stage/tree/main/examples/basics>`_, and are built with the library. To run one:

.. code-block:: shell

   cd ~/git/mujoco_stage/build/examples
   ./basic_scene

Build a scene
-------------

A scene can be built in the code, without files: a floor, objects, robots, and the assets of the library, such as this table.
The poses are unit dual quaternions: ``1 + 0.5*E_*p`` is a translation ``p``, in meters.

.. literalinclude:: ../examples/basics/scene.cpp
   :language: cpp
   :start-at: #include

.. image:: images/basic_scene.jpg
   :alt: A red ball on a wooden table
   :width: 560px

Make a pendulum
---------------

A joint lets a body move with respect to the one that carries it. Here it is the world.

.. literalinclude:: ../examples/basics/pendulum.cpp
   :language: cpp
   :start-at: #include

Read the state of a robot
-------------------------

The getters can be called at any moment, also while the simulation runs.

.. literalinclude:: ../examples/basics/read_state.cpp
   :language: cpp
   :start-at: #include

It prints something like this, once per second:

.. code-block:: text

   Joints (rad):  0     0.519496      1.20844 0      1.00107  0
   Tip (m): 0.707188i + 0.38023k

Read a sensor, and plot it
--------------------------

An IMU at the end of the pendulum measures how fast it turns. ``plot()`` shows any value of your program in the GUI.

.. literalinclude:: ../examples/basics/sensor.cpp
   :language: cpp
   :start-at: #include

.. image:: images/basic_sensor.jpg
   :alt: A pendulum, and below it a plot of its angular velocity, which is a wave
   :width: 560px

See what a camera sees
----------------------

The images are rendered at their own rate, and are there for your program, e.g., for computer vision.

.. literalinclude:: ../examples/basics/camera.cpp
   :language: cpp
   :start-at: #include

.. image:: images/basic_camera.jpg
   :alt: A chair, and a small window with the image of the camera, which sees it from the front
   :width: 560px

Draw on the scene
-----------------

Frames, lines and texts are only drawn: the robot does not touch them.

.. literalinclude:: ../examples/basics/draw.cpp
   :language: cpp
   :start-at: #include

.. image:: images/basic_draw.jpg
   :alt: A robot arm with a text, a reference frame at its tip, and the orange line that it leaves
   :width: 560px

Change the scene while it runs
------------------------------

Objects and robots can be added and removed without stopping the simulation.

.. literalinclude:: ../examples/basics/edit_scene.cpp
   :language: cpp
   :start-at: #include

.. image:: images/basic_edit_scene.jpg
   :alt: A tower of blue and purple boxes on a table
   :width: 560px

.. _basic-step-by-step:

Simulate step by step, without a window
---------------------------------------

It goes as fast as the computer can, e.g., for tests or to try many parameters.

.. literalinclude:: ../examples/basics/step_by_step.cpp
   :language: cpp
   :start-at: #include

It prints:

.. code-block:: text

   The ball touches the floor after 0.442 s

Record a simulation, and see it again
-------------------------------------

A recording has the model and everything that happened. The replay can go slower, faster or backwards.

.. literalinclude:: ../examples/basics/record.cpp
   :language: cpp
   :start-at: #include

More
----

- The :doc:`guides <guides>` explain each part, e.g., the :doc:`scene builder <scene_builder>`, with its assets, or the :doc:`sensors and cameras <sensors_and_cameras>`.
- The :doc:`gallery <gallery>` has complete examples, such as robots that weld, kick a ball or dodge tennis balls.
