.. _doc_3d_all_together:

4. Putting It All Together
==========================

In this part, you attach the platform deck to the chassis, install the power board, connect the cables and install the battery. Connect the battery last.

Platform deck
-------------

**1. Get the parts.**

You need 4 M3x10 mm screws and 4 M3 flat washers.

.. figure:: img/deck_chassis_parts.jpg
   :align: center

   Screws and washers.

**2. Attach the front of the platform deck.**

Put the platform deck on the chassis, with the camera at the front. Attach the front of the platform deck to the chassis with an M3x10 mm screw and a flat washer.

.. figure:: img/deck_chassis_front.jpg
   :align: center

   Front screw of the platform deck.

**3. Install the second front screw.**

Repeat step 2 for the other side.

.. figure:: img/deck_chassis_front_screws.jpg
   :align: center

   Front screws of the platform deck (circled).

**4. Attach the rear of the platform deck.**

Attach the rear of the platform deck to the standoffs of the chassis with an M3x10 mm screw and a flat washer. Repeat this step for the other side.

.. figure:: img/deck_chassis_rear.jpg
   :align: center

   Rear screw of the platform deck.

Power board
-----------

**5. Get the parts.**

You need the power board with the 12 V power cable and 3 M3x6 mm screws.

.. figure:: img/powerboard_parts.jpg
   :align: center

   Power board with the power cable, and the screws.

**6. Attach the power board.**

Put the power board on the three standoffs around the VESC. Attach it with an M3x6 mm screw.

.. figure:: img/powerboard_screw.jpg
   :align: center

   Attaching the power board.

**7. Install the other screws.**

Repeat step 6 for the other two corners.

.. figure:: img/powerboard_screws.jpg
   :align: center

   Power board screws (circled).

**8. Connect the ZED Box Mini to the power cable.**

Push the terminal block of the power cable into the ``DC IN 12V`` connector on the ZED Box Mini.

.. figure:: img/zedbox_power.jpg
   :align: center

   Power cable in the ``DC IN 12V`` connector (boxed).

Cables
------

**9. Connect the motor.**

Connect the three motor wires to the three wires of the VESC. For the order of the wires, see *Connecting the Brushless Motor to the VESC* in :ref:`Putting it all together <doc_build_all_together>` of the standard build.

.. figure:: img/motor_wires.jpg
   :align: center

   Motor wires connected to the VESC wires (boxed).

**10. Connect the servo.**

Connect the servo cable to the ``PPM`` port on the VESC. For the PPM cable and its polarity, see *Attaching the PPM Cable* in :ref:`Putting it all together <doc_build_all_together>` of the standard build.

.. figure:: img/servo_ppm.jpg
   :align: center

   Servo cable in the ``PPM`` port (circled).

**11. Connect the VESC to the ZED Box Mini.**

Connect the USB connector of the VESC cable to a USB port on the ZED Box Mini.

.. figure:: img/zedbox_usb.jpg
   :align: center

   VESC cable in a USB port of the ZED Box Mini (boxed).

**12. (Optional) Install the Wi-Fi antennas.**

If your ZED Box Mini has built-in Wi-Fi, attach the Wi-Fi antennas.

.. figure:: img/antennas.jpg
   :align: center

   Wi-Fi antennas on the ZED Box Mini.

Battery
-------

**13. Connect the balance lead extension cable.**

Connect the balance lead extension cable to the balance lead of the battery.

.. figure:: img/battery_balance_extension.jpg
   :align: center

   Battery with the balance lead extension cable.

**14. Install the battery.**

Slide the battery into the chassis below the platform deck, as shown.

.. figure:: img/battery_insert.jpg
   :align: center

   Installing the battery.

**15. Connect the battery to the VESC.**

Connect the battery to the ``XT90`` connector of the VESC. If the battery has a different connector, use an adapter.

.. danger::
   **Make sure that the polarity is correct.** If you connect the battery with the polarity reversed, it damages the VESC and the power board.

.. figure:: img/battery_connect.jpg
   :align: center

   Battery connected to the VESC (boxed).

**16. Connect the balance lead to the power board.**

Connect the balance lead extension cable to the balance connector on the power board.

.. figure:: img/battery_balance_powerboard.jpg
   :align: center

   Balance lead extension cable at the power board (boxed).

The RoboRacer 3D is complete.

.. figure:: img/car_complete.jpg
   :align: center

   The completed RoboRacer 3D.

.. todo::
   Add the next steps: the software setup for the ZED Box Mini.
