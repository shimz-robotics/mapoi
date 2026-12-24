"""Start the demo's navigation bridge once Nav2 can accept goals (#483)."""

import os
import sys
import time

from mapoi_interfaces.msg import NavigationBackendStatus
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, LivelinessPolicy, QoSProfile
from std_srvs.srv import Trigger


def wait_for_nav2(node):
    # Lyrical uses one lifecycle manager for localization and navigation.
    manager = 'nav2' if os.environ['ROS_DISTRO'] == 'lyrical' else 'navigation'
    service = f'lifecycle_manager_{manager}/is_active'
    client = node.create_client(Trigger, service)
    # Without an initial status the UI falls back to subscriber counts, which
    # can change before the new bridge has discovered the Nav2 action servers.
    qos = QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
        liveliness=LivelinessPolicy.MANUAL_BY_TOPIC, liveliness_lease_duration=Duration(seconds=5))
    status = node.create_publisher(NavigationBackendStatus, 'mapoi/nav/backend_status', qos)
    waiting = NavigationBackendStatus(
        backend_type='nav2', backend_ready=False, reason='not ready: Nav2 startup')
    node.get_logger().info(f'Waiting for Nav2 activation via {service}.')
    while rclpy.ok():
        status.publish(waiting)
        if not client.wait_for_service(timeout_sec=0.5):
            continue
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=1.0)
        if not future.done():
            future.cancel()
        elif not future.cancelled() and not future.exception() and future.result().success:
            return True
        time.sleep(0.2)
    return False


def main():
    # The waiting node and the bridge must use the same namespace and remaps.
    rclpy.init(args=sys.argv[1:])
    try:
        node = rclpy.create_node('mapoi_demo_startup')
        try:
            if not wait_for_nav2(node) or not rclpy.ok():
                return
        finally:
            node.destroy_node()
    except (KeyboardInterrupt, ExternalShutdownException):
        return
    except RuntimeError:
        # SIGTERM can invalidate the context between ok() and a ROS call.
        if rclpy.ok():
            raise
        return
    finally:
        rclpy.try_shutdown()
    # Keep the launch PID and normal signal handling after activation.
    os.execv(sys.argv[1], sys.argv[1:])


if __name__ == '__main__':
    main()
