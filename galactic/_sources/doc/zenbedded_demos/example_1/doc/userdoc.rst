:github_url: https://github.com/ros-controls/zenbedded_demos/blob/{REPOS_FILE_BRANCH}/example_1/doc/userdoc.rst

.. _example_1_servo_joint:

======================
Example 1: Servo Joint
======================

A minimal end-to-end demo driving a hobby servo from ROS 2 over Zenoh. It demonstrates both
**Tier 1** (native ROS 2 CDR messages) and **Tier 2** (packed numeric schema for
``ros2_control``) on an ESP32-S3 running Zephyr RTOS.

Both tiers sweep the servo position between ``0`` and ``pi`` radians by default using the same
host-side sweep profile, but through different mediums:

- **Tier 1** publishes ``control_msgs/msg/JointCommand`` directly to the firmware topic.
- **Tier 2** drives the stock ``joint_trajectory_controller/JointTrajectoryController`` action
  interface through ``zenbedded_hardware_interface``.

.. code-block:: text

   ┌──────────────────────────────────────┐                       ┌──────────────────────────────────────────────┐
   │ ESP32-S3 (Zephyr)                    │   Zenoh (tcp/7447)    │ Host PC (ROS 2)                              │
   │                                      │ <───────────────────> │                                              │
   │ • example_1_tier1 (ROS 2 CDR)        │  Wi-Fi / USB CDC ECM  │ • example_1_tier1_sweep / rqt_plot           │
   │ • example_1_tier2 (packed schema)    │                       │ • ros2_control + JTC + example_1_tier2_sweep │
   │ • PWM servo (GPIO4)                  │                       │ • zenbedded_hardware_interface               │
   └──────────────────────────────────────┘                       └──────────────────────────────────────────────┘

Wiring (ESP32-S3 DevKitC)
-------------------------

.. list-table::
   :header-rows: 1
   :widths: 45 55

   * - Servo
     - ESP32-S3
   * - Signal (orange/yellow)
     - GPIO4
   * - VCC (red)
     - 5V (external recommended)
   * - GND (brown/black)
     - GND (common)

.. image:: pinout.jpg
   :alt: ESP32-S3 servo wiring pinout
   :width: 480

Firmware
--------

Tier 1 uses typed ROS 2 ``JointCommand``/``JointState`` messages; Tier 2 uses the packed
``ros2_control`` interface schema. The ``cdc-ecm`` and ``wifi`` snippets select the Zenoh
transport and can be used with either tier. Both firmware apps try USB CDC ECM first when it is
enabled, then Wi-Fi.

Tier 1 build with USB CDC ECM:

.. code-block:: bash

   west build -b esp32s3_devkitc/esp32s3/procpu zenbedded_demos/example_1/example_1_tier1 -p always -S cdc-ecm
   west flash

Tier 2 build with Wi-Fi:

.. code-block:: bash

   west build -b esp32s3_devkitc/esp32s3/procpu zenbedded_demos/example_1/example_1_tier2 -p always -S wifi
   west flash

For Wi-Fi builds, set credentials in the Zephyr shell:

.. code-block:: text

   wifi cred add -s "<SSID>" -k 1 -p "<PASS>"
   wifi cred auto_connect

Set ``CONFIG_ZENBEDDED_ZENOH_LOCATOR="<HOST_IP>:7447"`` in the firmware ``prj.conf`` and
``zenoh_endpoint`` to ``tcp/<HOST_IP>:7447`` in ``example_1_ros/urdf/example_1.urdf``, where
``<HOST_IP>`` is the host running the Zenoh router.

Host Setup
----------

Start the Zenoh router:

.. code-block:: bash

   export RMW_IMPLEMENTATION=rmw_zenoh_cpp
   ros2 run rmw_zenoh_cpp rmw_zenohd

Build and source the workspace:

.. code-block:: bash

   cd <ros2_ws>
   colcon build --packages-select zenbedded_example_1 zenbedded_hardware_interface
   source install/setup.bash
   export RMW_IMPLEMENTATION=rmw_zenoh_cpp

Running the Demo
----------------

Both launches sweep between ``0`` and ``pi`` radians by default.

Tier 1 publishes ``JointCommand`` directly and plots command/state:

.. code-block:: bash

   ros2 launch zenbedded_example_1 example_1_tier1.launch.xml

Tier 2 uses ``ros2_control``, ``zenbedded_hardware_interface``, and a JTC action client:

.. code-block:: bash

   ros2 launch zenbedded_example_1 example_1_tier2.launch.xml

Launch Arguments
~~~~~~~~~~~~~~~~

.. list-table::
   :header-rows: 1
   :widths: 25 20 55

   * - Argument
     - Default
     - Description
   * - ``use_sweep``
     - ``true``
     - Run the automatic 0 to ``pi`` sweep node
   * - ``use_rqt_plot``
     - ``true``
     - Launch ``rqt_plot`` for command/state visualization

Manual Control
--------------

Disable automatic sweeping with ``use_sweep:=false`` for manual commands. Run each launch in one
terminal, then the command below in a second terminal.

Manual Tier 1 command (radians):

.. code-block:: bash

   ros2 launch zenbedded_example_1 example_1_tier1.launch.xml use_sweep:=false

.. code-block:: bash

   ros2 topic pub -1 /zenbedded/example_1/cmd control_msgs/msg/JointCommand "{header: {frame_id: 'servo_joint'}, joint_names: ['servo_joint'], interface_name: 'position', values: [1.57]}"

Manual Tier 2 command (radians, via JTC):

.. code-block:: bash

   ros2 launch zenbedded_example_1 example_1_tier2.launch.xml use_sweep:=false

.. code-block:: bash

   ros2 action send_goal /servo_position_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: ['servo_joint'], points: [{positions: [1.57], time_from_start: {sec: 1}}]}}"
