^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package massrobotics_amr_sender
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.0.2 (2026-12-10)
------------------
* Drop the unused ``python3-pep8`` test dependency. It has no RHEL rosdep
  rule, which kept bloom from generating RHEL 8 packages.
  (`#105 <https://github.com/inorbit-ai/ros_amr_interop/issues/105>`_)

2.0.1 (2026-12-01)
------------------
* Ship the BSD-3-Clause license text with the package, and use the SPDX
  license identifier. (`#100 <https://github.com/inorbit-ai/ros_amr_interop/issues/100>`_)

2.0.0 (2026-11-14)
------------------
* Fixed the ``EulerZYX`` call for PyKDL on ROS 2 Humble. (`#77 <https://github.com/inorbit-ai/ros_amr_interop/issues/77>`_)
* README link and lint fixes. (`#78 <https://github.com/inorbit-ai/ros_amr_interop/issues/78>`_, `#79 <https://github.com/inorbit-ai/ros_amr_interop/issues/79>`_)

1.1.1 (2022-10-28)
------------------
* Fixed ROS buildfarm job (`#29 <https://github.com/inorbit-ai/ros_amr_interop/issues/29>`_)

1.1.0 (2022-10-17)
------------------
* Updated schema to match the latest version of the AMR interop standard (May 2022) (`#24 <https://github.com/inorbit-ai/ros_amr_interop/issues/24>`_)

  * Renamed planarDatum to planarDatumUUID
  * Removed planarDatum from velocity

* Added schema checking for all sent messages (`#15 <https://github.com/inorbit-ai/ros_amr_interop/issues/15>`_)
* Added support for errorcodes (`#14 <https://github.com/inorbit-ai/ros_amr_interop/issues/14>`_)

1.0.0 (2021-06-25)
------------------
* Adding bits for first release (`#7 <https://github.com/inorbit-ai/ros_amr_interop/issues/7>`_)

0.0.2 (2021-06-24)
-------------------
* Changed package name to ``massrobotics_amr_sender``
* Changed repository folder organization

0.0.1 (2021-06-23)
-------------------
* Added support for Identity and Status reports
* Added support for several ROS2 messages

  * ``geometry_msgs/TwistStamped``
  * ``sensor_msgs/BatteryState``
  * ``geometry_msgs/PoseStamped``
  * ``nav_msgs/Path``
  * ``std_msgs/String``
  * ``std_msgs/Float32``
  * ``std_msgs/Float64``

* Added unit tests for all message callbacks
* Added ``3-Clause BSD License``
