"""Gazebo と Nav2 の終了順序をプロセスを起動せずに検査する (#475)。"""

from concurrent.futures import Future
from pathlib import Path
import runpy
import signal
from types import SimpleNamespace
from unittest.mock import Mock

from launch import LaunchContext
from launch.actions import Shutdown
from launch.events import Shutdown as ShutdownEvent
from nav2_msgs.srv import ManageLifecycleNodes
import pytest


LAUNCH = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'launch' / 'gz_server.launch.py'))


def test_only_default_world_uses_bundled_models(monkeypatch, tmp_path):
    localize = LAUNCH['_use_local_models']
    monkeypatch.setitem(localize.__globals__, 'get_package_share_directory', lambda _: str(tmp_path))
    context = LaunchContext()
    world = tmp_path / 'worlds' / 'turtlebot3_world.world'
    world.parent.mkdir()
    fuel = 'https://fuel.gazebosim.org/1.0/OpenRobotics/models/'
    original = f'<uri>{fuel}Ground Plane</uri><uri>{fuel}Sun</uri><uri>model://turtlebot3_world</uri>'
    world.write_text(original)
    context.launch_configurations['world'] = str(tmp_path / 'custom.world')
    assert localize(context) is None
    context.launch_configurations['world'] = str(world)
    configure, cleanup = localize(context)
    configure.execute(context)
    copy = Path(context.launch_configurations['world'])
    assert copy.read_text() == (
        '<uri>model://ground_plane</uri><uri>model://sun</uri><uri>model://turtlebot3_world</uri>')
    assert world.read_text() == original
    cleanup.event_handler.handle(ShutdownEvent(), context)
    assert not copy.exists()


def test_server_exit_requests_shutdown_only_once():
    exited = LAUNCH['_server_exited']
    event = SimpleNamespace(returncode=1)
    assert isinstance(exited(event, SimpleNamespace(is_shutdown=False))[0], Shutdown)
    assert exited(event, SimpleNamespace(is_shutdown=True)) is None


@pytest.mark.parametrize('mode', ['tty', 'batch', 'server_lost', 'request_error'])
def test_shutdown_orders_nav2_and_forwards_interrupt(monkeypatch, mode):
    order = LAUNCH['_order_shutdown']
    context = LaunchContext(noninteractive=mode == 'batch')
    node = Mock()
    monkeypatch.setitem(order.__globals__, 'get_ros_node', lambda _: node)
    client = node.create_client.return_value
    future = Future()
    future.set_result(ManageLifecycleNodes.Response(success=True))
    client.call_async.return_value = future
    if mode == 'request_error':
        client.call_async.side_effect = RuntimeError('disconnected')

    gui = SimpleNamespace(process_details=None)
    handler = order(context, gui)[-1].event_handler
    assert node.create_client.call_args.args[1].startswith('/mapoi_demo_')
    actions = handler.handle(ShutdownEvent(due_to_sigint=mode != 'server_lost'), context)
    if mode == 'server_lost':
        client.call_async.assert_not_called()
        assert not actions
        return
    assert client.call_async.call_args.args[0].command == ManageLifecycleNodes.Request.SHUTDOWN
    if mode == 'batch':
        assert not actions  # launch forwards SIGINT itself.
        return
    assert actions[0].event.signal == signal.SIGINT
    match = actions[0].event.process_matcher
    cmd = ['setsid', '--', 'gz']
    assert match(SimpleNamespace(process_details={'pid': 42, 'cmd': cmd}))
    assert not match(SimpleNamespace(process_details={'cmd': cmd}))
    assert not match(SimpleNamespace(process_details={'pid': 42, 'cmd': ['gz']}))


def test_only_signal_running_gui_session(monkeypatch):
    stop = LAUNCH['_stop_gui']
    killpg = Mock()
    monkeypatch.setitem(stop.__globals__, 'os', SimpleNamespace(killpg=killpg))
    gui = SimpleNamespace(process_details={'pid': 42, 'cmd': ['gz']}, return_code=None)
    stop(gui)
    gui.process_details['cmd'] = ['setsid', '--', 'gz']
    stop(gui)
    gui.return_code = 0
    stop(gui)
    killpg.assert_called_once_with(42, signal.SIGINT)


def test_rviz_keeps_selected_middleware_only(monkeypatch, tmp_path):
    preload = LAUNCH['_rviz_preload']
    context = SimpleNamespace(environment={})
    monkeypatch.setitem(preload.__globals__, 'get_package_prefix', lambda _: str(tmp_path))
    monkeypatch.setitem(preload.__globals__, 'get_rmw_implementation_identifier',
                        lambda: 'rmw_fastrtps_cpp')
    lib = tmp_path / 'lib' / 'librmw_fastrtps_cpp.so'
    assert preload(context) == ''
    lib.parent.mkdir()
    lib.touch()
    assert preload(context) == str(lib)
    missing = Mock(side_effect=LAUNCH['PackageNotFoundError']('missing RMW package'))
    monkeypatch.setitem(preload.__globals__, 'get_package_prefix', missing)
    assert preload(context) == ''
    context.environment['LD_PRELOAD'] = 'existing.so'
    assert preload(context) == 'existing.so'
    missing.assert_called_once_with('rmw_fastrtps_cpp')
