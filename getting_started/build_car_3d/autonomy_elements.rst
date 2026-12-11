.. _doc_3d_autonomy_elements:

2. Autonomy Elements
====================

In this part, you prepare three assemblies:

* the camera with its mount
* the ZED Box Mini with its cooler
* the 12 V power cable for the ZED Box Mini

Some steps use heat-set inserts. A heat-set insert is a brass insert with an internal thread. You push it into a 3D-printed part with a hot soldering iron. The plastic melts around the insert and holds it.

Camera and camera mount
-----------------------

**1. Get the parts.**

You need the ZED X Mini, the 3D-printed camera mount and 2 M3x8 mm screws.

.. figure:: img/camera_parts.jpg
   :align: center

   ZED X Mini, camera mount and screws.

**2. Install the heat-set inserts.**

Install 2 M3 heat-set inserts in the camera mount, at the positions shown.

.. figure:: img/camera_mount_inserts.jpg
   :align: center

   Heat-set inserts in the camera mount (circled).

**3. Put the mount on the camera.**

Put the camera mount on the ZED X Mini. Align the holes in the mount with the mounting holes of the camera.

.. figure:: img/camera_mount_place.jpg
   :align: center

   Camera mount on the ZED X Mini.

**4. Attach the mount.**

Attach the camera mount to the camera with an M3x8 mm screw.

.. figure:: img/camera_mount_screw.jpg
   :align: center

   First screw (circled).

**5. Install the second screw.**

Install the second M3x8 mm screw on the other side.

.. figure:: img/camera_mount_screws.jpg
   :align: center

   Both screws (circled).

The camera assembly is complete.

.. figure:: img/camera_assembly.jpg
   :align: center

   ZED X Mini with the camera mount.

ZED Box Mini and cooler
-----------------------

**6. Get the parts for the cooler.**

You need the 3D-printed fan mount, the 3D-printed fan guard, the fan and 4 M3x30 mm screws.

.. figure:: img/cooler_parts.jpg
   :align: center

   Fan mount, fan, fan guard and screws.

**7. Install the heat-set inserts.**

Install 4 M3 heat-set inserts in the fan mount, at the positions shown.

.. figure:: img/cooler_inserts.jpg
   :align: center

   Heat-set inserts in the fan mount (circled).

**8. Stack the parts.**

Put the fan on the fan mount. Put the fan guard on the fan. Align the mounting holes of the three parts.

.. figure:: img/cooler_stack.jpg
   :align: center

   Fan mount, fan and fan guard.

**9. Attach the parts.**

Attach the fan guard and the fan to the fan mount with the 4 M3x30 mm screws.

.. figure:: img/cooler_screws.jpg
   :align: center

   Cooler screws (circled).

**10. Get the parts to attach the cooler.**

You need the ZED Box Mini, the cooler assembly and 2 M2x8 mm screws.

.. figure:: img/zedbox_cooler_parts.jpg
   :align: center

   ZED Box Mini, cooler assembly and screws.

**11. Attach the cooler.**

Put the cooler assembly on the ZED Box Mini. Align the holes in the sides of the fan mount with the holes in the sides of the ZED Box Mini. Attach the cooler with the 2 M2x8 mm screws, one on each side.

.. caution::
   If a screw does not go in fully, do not use force.

.. figure:: img/zedbox_cooler_screw.jpg
   :align: center

   M2 screw in the side of the cooler.

**12. Connect the fan.**

Connect the fan cable to the ``FAN`` connector on the ZED Box Mini.

.. figure:: img/zedbox_fan_connector.jpg
   :align: center

   Fan cable in the ``FAN`` connector.

12 V power cable
----------------

The ZED Box Mini accepts an input voltage of 10.5 V to 13.5 V. The power board supplies 19 V. A DC-DC converter changes the 19 V of the power board to 12 V for the ZED Box Mini.

**13. Get the parts.**

You need the DC-DC converter, red and black 18 AWG wire, heat-shrink tubing, a barrel jack cable or a pigtail cable, and the power board (not shown).

.. figure:: img/dcdc_parts.jpg
   :align: center

   18 AWG wire, DC-DC converter, heat-shrink tubing and barrel jack cable.

**14. Prepare the barrel jack cable.**

Cut one barrel jack off the cable. If you have a pigtail cable, skip this step.

The cable can have more than two wires. Use a multimeter in continuity mode to find which wires connect to which part of the barrel jack. The center of the barrel jack is positive (+). The outer part is negative (−). More than one wire can connect to the same part.

.. figure:: img/dcdc_cut_cable.jpg
   :align: center

   Barrel jack cable with one barrel jack cut off.

**15. Solder the input wires.**

Solder the positive wires to ``VIN`` and the negative wires to ``GND`` on the input side of the DC-DC converter.

The solder jumpers below the voltage labels set the output voltage of this converter. Make sure that the ``12V`` jumper is closed.

.. figure:: img/dcdc_input.jpg
   :align: center

   Input wires on ``VIN`` and ``GND``, and the closed ``12V`` jumper (circled).

**16. Measure the output voltage.**

Connect the barrel jack to the power board and supply power to the power board. Measure the voltage between ``VOUT`` and ``GND`` on the output side of the DC-DC converter. Make sure that the voltage is between 11.6 V and 12.4 V (12 V ± 3 %). A small difference from 12 V is normal: the converter and the multimeter both have a tolerance. If the voltage is outside this range, do not connect the converter to the ZED Box Mini. The ZED Box Mini accepts 10.5 V to 13.5 V. Disconnect the power when you are done.

.. figure:: img/dcdc_measure.jpg
   :align: center

   Output voltage of the DC-DC converter.

**17. Solder the output wires.**

Solder the red 18 AWG wire to ``VOUT`` and the black 18 AWG wire to ``GND`` on the output side of the DC-DC converter.

.. figure:: img/dcdc_output.jpg
   :align: center

   Output wires on the DC-DC converter.

**18. Cover the converter.**

Put heat-shrink tubing over the DC-DC converter and shrink it with a heat gun. The tubing protects the converter and prevents short circuits.

.. figure:: img/dcdc_heatshrink.jpg
   :align: center

   DC-DC converter in heat-shrink tubing.

**19. Attach the terminal block.**

Attach the 2-pin pluggable terminal block that comes with the ZED Box Mini to the 18 AWG wires. Make sure that the red wire goes to the ``+`` terminal of the ``DC IN 12V`` connector on the ZED Box Mini.

.. figure:: img/dcdc_terminal_block.jpg
   :align: center

   Terminal block on the 18 AWG wires.

The power cable is complete. The barrel jack connects to the power board, and the terminal block connects to the ZED Box Mini.

.. figure:: img/dcdc_complete.jpg
   :align: center

   Power cable and power board.

.. todo::
   Add the part number of the DC-DC converter.
