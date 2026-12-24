"""Test demo readiness without starting Nav2 (#483)."""

from concurrent.futures import Future
from pathlib import Path
import runpy
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from rclpy.qos import DurabilityPolicy, LivelinessPolicy


START = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'launch' / 'start_nav2_bridge.py'))


@pytest.mark.parametrize('distro', ['humble', 'jazzy', 'lyrical'])
def test_bridge_starts_only_after_activation(monkeypatch, distro):
    main = START['main']
    ros = Mock()
    node = ros.create_node.return_value
    client = node.create_client.return_value
    client.wait_for_service.side_effect = [False, True, True, True]
    pending, inactive, active = Future(), Future(), Future()
    inactive.set_result(SimpleNamespace(success=False))
    active.set_result(SimpleNamespace(success=True))
    client.call_async.side_effect = [pending, inactive, active]
    command = ['/example/mapoi_nav2_bridge', '--ros-args', '-r', '__ns:=/robot1',
               '-p', 'waypoint_arrival_mode:=mapoi']
    execute = Mock()
    monkeypatch.setitem(main.__globals__, 'rclpy', ros)
    monkeypatch.setitem(main.__globals__, 'time', Mock())
    monkeypatch.setitem(main.__globals__, 'sys', SimpleNamespace(argv=['startup', *command]))
    monkeypatch.setitem(main.__globals__, 'os', SimpleNamespace(
        environ={'ROS_DISTRO': distro}, execv=execute))
    main()
    ros.init.assert_called_once_with(args=command)
    manager = 'nav2' if distro == 'lyrical' else 'navigation'
    assert node.create_client.call_args.args[1] == f'lifecycle_manager_{manager}/is_active'
    assert pending.cancelled()
    _, topic, qos = node.create_publisher.call_args.args
    assert topic == 'mapoi/nav/backend_status'
    assert qos.durability == DurabilityPolicy.TRANSIENT_LOCAL
    assert qos.liveliness == LivelinessPolicy.MANUAL_BY_TOPIC
    assert qos.liveliness_lease_duration.nanoseconds == 5_000_000_000
    calls = node.create_publisher.return_value.publish.call_args_list
    assert len(calls) == 4 and all(not call.args[0].backend_ready for call in calls)
    node.destroy_node.assert_called_once()
    ros.try_shutdown.assert_called_once()
    execute.assert_called_once_with(command[0], command)


@pytest.mark.parametrize('shutting_down', [True, False])
def test_shutdown_during_startup_never_runs_bridge(monkeypatch, shutting_down):
    main = START['main']
    ros = Mock()
    ros.ok.return_value = not shutting_down
    execute = Mock()
    monkeypatch.setitem(main.__globals__, 'rclpy', ros)
    monkeypatch.setitem(main.__globals__, 'os', SimpleNamespace(execv=execute))
    monkeypatch.setitem(main.__globals__, 'wait_for_nav2', Mock(side_effect=RuntimeError('ROS')))
    if shutting_down:
        main()
    else:
        with pytest.raises(RuntimeError, match='ROS'):
            main()
    execute.assert_not_called()
    ros.try_shutdown.assert_called_once()
