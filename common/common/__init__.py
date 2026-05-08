"""DooB-E common utilities and base classes for ROS2 nodes.

Modules are not pre-imported here so that submodules without ROS dependency
(``interfaces``, ``object_selector``, ``coord_transform``, ``status_emitter``)
can be tested without rclpy installed.

Use explicit imports::

    from common.doobe_node import DoobENode               # needs rclpy
    from common.status_emitter import StatusEmitter        # pure
    from common.interfaces import RobotStatus, Command, VisionData, ...
    from common.object_selector import parse_selector, object_is_excluded
    from common.coord_transform import coordinates_to_mm, transform_camera_to_base
"""
