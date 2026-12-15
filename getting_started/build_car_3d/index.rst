.. _doc_build_3d:

Building the RoboRacer 3D car
=============================

The RoboRacer 3D is a retrofit of the :ref:`RoboRacer car <doc_build_car>`. It replaces the NVIDIA Jetson Xavier NX and the 2D lidar with two parts from Stereolabs:

* the **ZED Box Mini**, a compact computer with an NVIDIA Jetson Orin module inside
* the **ZED X Mini**, a stereo depth camera. It connects to the ZED Box Mini through a GMSL cable (Gigabit Multimedia Serial Link, a high-speed serial link for cameras).

The chassis, the VESC (the motor controller) and the power board stay. The platform deck is new. At the end of this guide, you have a car with a ZED X Mini camera on the front of the platform deck.

.. figure:: img/car_complete.jpg
   :align: center
   :width: 600

   The completed RoboRacer 3D.

Before you start, get the parts and tools in :ref:`Parts and tools <doc_3d_parts>`.

The build has four parts:

#. :ref:`Lower-level chassis <doc_3d_lower_level>`: the same as in the standard build.
#. :ref:`Autonomy elements <doc_3d_autonomy_elements>`: the camera mount, the cooler for the ZED Box Mini and the 12 V power cable.
#. :ref:`Upper-level chassis <doc_3d_upper_level>`: the VESC, the ZED Box Mini and the camera on the platform deck.
#. :ref:`Putting it all together <doc_3d_all_together>`: the platform deck on the chassis, the power board, the cables and the battery.

.. toctree::
   :maxdepth: 1
   :caption: Building the RoboRacer 3D car
   :name: sec-build-3d
   :hidden:

   parts
   lower_level_chassis
   autonomy_elements
   upper_level_chassis
   all_together

.. danger::
   **LIPO (LITHIUM POLYMER) BATTERY SAFETY WARNING**

   The car uses a LiPo battery. A LiPo battery keeps a large quantity of energy in a small volume. If you use it incorrectly, it can cause a fire.

   * Charge the battery only while you monitor it. Put it in a fireproof bag on a surface that does not burn.
   * Disconnect the battery from the car when you do not use the car.
   * If the battery makes popping sounds, swells, smells of burning or makes smoke, disconnect it immediately.
   * Do not short-circuit the battery leads.
   * Do not connect the battery with the polarity reversed. This damages the VESC and the power board, and possibly the ZED Box Mini.

.. note::
   If you have build or setup questions, post to the `RoboRacer Slack <https://join.slack.com/t/robo-racer/shared_invite/zt-42lsbf50y-_3YPNLl_d3s~wPylAOMg0g>`_.
