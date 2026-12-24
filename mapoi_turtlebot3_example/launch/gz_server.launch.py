"""Start the Gazebo server and keep its clock alive for Nav2 shutdown (#475)."""

import os
from pathlib import Path
import signal
from tempfile import TemporaryDirectory
from threading import Event
from uuid import uuid4

from ament_index_python.packages import (
    get_package_prefix, get_package_share_directory, PackageNotFoundError,
)
from launch import LaunchDescription
from launch.actions import (
    EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler,
    SetLaunchConfiguration, Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.events.process import SignalProcess
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap
from launch_ros.ros_adapters import get_ros_node
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy import get_rmw_implementation_identifier


def _use_local_models(context):
    # The upstream world uses Fuel URLs even when Gazebo's model path contains
    # both models. Only adapt the bundled demo, never a custom world (#480).
    source = Path(LaunchConfiguration('world').perform(context))
    share = Path(get_package_share_directory('turtlebot3_gazebo'))
    if source != share / 'worlds' / 'turtlebot3_world.world':
        return
    fuel = 'https://fuel.gazebosim.org/1.0/OpenRobotics/models/'
    world = source.read_text(encoding='utf-8')
    local = world.replace(fuel + 'Ground Plane', 'model://ground_plane')
    local = local.replace(fuel + 'Sun', 'model://sun')
    if local == world:
        return
    directory = TemporaryDirectory(prefix='mapoi_world_')
    target = Path(directory.name) / source.name
    target.write_text(local, encoding='utf-8')
    return [
        SetLaunchConfiguration('world', str(target)),
        RegisterEventHandler(OnShutdown(on_shutdown=lambda event, context: directory.cleanup())),
    ]


def _server_exited(event, context):
    # A second Shutdown would try to destroy the launch ROS adapter twice.
    if not context.is_shutdown:
        return [Shutdown(reason=f'Gazebo server exited ({event.returncode})')]


def _stop_gui(gui):
    # Gazebo Jetty launches its GUI via a shell. Signalling just the parent
    # leaves the window open. Only signal the session created for this GUI.
    details = gui.process_details
    if (details and details.get('pid') and details['cmd'][:2] == ['setsid', '--']
            and gui.return_code is None):
        try:
            os.killpg(details['pid'], signal.SIGINT)
        except ProcessLookupError:
            pass  # The window was already closed.


def _rviz_preload(context):
    # On Lyrical, RViz can unload the RMW while a DDS thread is still running
    # (ros2/rmw_implementation#301). Keep the selected implementation loaded
    # for this process only. Respect an existing loader configuration.
    existing = context.environment.get('LD_PRELOAD', '')
    if existing:
        return existing
    rmw = get_rmw_implementation_identifier()
    if rmw not in ('rmw_fastrtps_cpp', 'rmw_cyclonedds_cpp'):
        return existing
    try:
        library = Path(get_package_prefix(rmw)) / 'lib' / f'lib{rmw}.so'
    except PackageNotFoundError:
        return existing
    if library.is_file() and not any(c.isspace() or c == ':' for c in str(library)):
        return str(library)
    return existing


def _order_shutdown(context, gui):
    # Nav2 on Lyrical waits on simulation time while deactivating its costmaps.
    # Keep the server, clock bridge and Nav2 out of the terminal's SIGINT group.
    # The enclosing launch group limits the prefix and remap to this demo.
    node = get_ros_node(context)
    service = f'/mapoi_demo_{uuid4().hex}/manage_nodes'
    client = node.create_client(ManageLifecycleNodes, service)

    def stop(event, context):
        _stop_gui(gui)
        if not event.due_to_sigint:
            return  # Server loss. There is no clock left to wait for.
        try:
            if client.service_is_ready():
                done = Event()
                request = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.SHUTDOWN)
                future = client.call_async(request)
                future.add_done_callback(lambda _: done.set())
                if (not done.wait(7.0) or future.cancelled() or future.exception()
                        or not future.result().success):
                    get_logger('mapoi_demo').warning('Nav2 did not confirm shutdown before Gazebo exit.')
        except RuntimeError as exc:
            get_logger('mapoi_demo').warning(f'Nav2 shutdown request failed: {exc}')

        # Noninteractive launch already forwards SIGINT to every process.
        if not context.noninteractive:
            return [EmitEvent(event=SignalProcess(
                signal_number=signal.SIGINT,
                process_matcher=lambda action: bool(action.process_details
                    and action.process_details.get('pid')
                    and action.process_details['cmd'][:2] == ['setsid', '--']),
            ))]

    return [
        SetLaunchConfiguration('launch-prefix', 'setsid --'),
        SetLaunchConfiguration(
            'launch-prefix-filter', '^(gz|parameter_bridge|component_container|rviz2)$'),
        SetRemap(src='/lifecycle_manager_nav2/manage_nodes', dst=service),
        SetLaunchConfiguration('rviz_preload', _rviz_preload(context)),
        RegisterEventHandler(OnShutdown(on_shutdown=stop)),
    ]


def generate_launch_description():
    # A closed or unavailable GUI must not bring down the server (#294).
    gui = ExecuteProcess(
        cmd=['gz', 'sim', '-g', '-v2'], name='gazebo_gui', output='screen',
        condition=IfCondition(LaunchConfiguration('gazebo_gui', default='true')),
    )
    return LaunchDescription([
        OpaqueFunction(function=_use_local_models),
        OpaqueFunction(
            function=_order_shutdown, args=[gui],
            condition=IfCondition(LaunchConfiguration('shutdown_nav2_first', default='false')),
        ),
        # Run gz directly so signals reach the server even without a terminal.
        ExecuteProcess(
            cmd=['gz', 'sim', '-r', '-s', '-v2', LaunchConfiguration('world')],
            name='gazebo', output='screen', on_exit=_server_exited,
        ),
        gui,
    ])
