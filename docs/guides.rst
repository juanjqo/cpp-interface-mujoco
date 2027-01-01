======
Guides
======

.. image:: _static/capybaras/notes.webp
   :alt: A capybara with a pencil and a notebook
   :class: capybara dark-light

How to do each thing, with the code. The :doc:`API summary <api>` has all the methods in a table.

.. grid:: 1 2 2 2
   :gutter: 3

   .. grid-item-card:: Simulation and robot state
      :link: simulation
      :link-type: doc

      Real time and stepped simulation, headless mode, joint commands and dynamics, sites, floating bases.

   .. grid-item-card:: Sensors and cameras
      :link: sensors_and_cameras
      :link-type: doc

      Reading sensors and images, and adding them to a scene.

   .. grid-item-card:: Scene builder
      :link: scene_builder
      :link-type: doc

      Building a scene in code, and editing it while it runs.

   .. grid-item-card:: Robots library
      :link: robots
      :link-type: doc

      The generic robots, their kinematics, and embedding your own models.

   .. grid-item-card:: The window of your simulation
      :link: window_options
      :link-type: doc

      What your program can show: visual aids, panels, camera views, and Cappy.

   .. grid-item-card:: GUI and editor
      :link: gui
      :link-type: doc

      The panels, moving and adding objects, plots, screenshots and videos.

   .. grid-item-card:: Frames, trajectories and measurements
      :link: visualization
      :link-type: doc

      Reference frames, trails, smoke, flames, confetti, lasers, arrows, texts, callouts, zones, ghosts, point clouds, center of mass, contacts, distances, support polygon.

   .. grid-item-card:: Plugins
      :link: plugins
      :link-type: doc

      Adding your own parts to a simulator, e.g., the connection to a robot driver.

.. toctree::
   :hidden:
   :caption: Guides

   simulation
   sensors_and_cameras
   scene_builder
   robots
   window_options
   gui
   visualization
   plugins

.. toctree::
   :hidden:
   :caption: Reference

   api
   migration
   development
   third_party
