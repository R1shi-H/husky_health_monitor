import math
import subprocess
from pathlib import Path
from types import SimpleNamespace as Msg

import pytest
import yaml

from husky_health_monitor import probes
from husky_health_monitor.checks import (ERROR, IDLE, OK, WAITING, WARN, ConfigError, Context,
                                         GraphInfo, ModeIndicator, build_groups, build_mode,
                                         effective_level, get_field, resolve_name)

NS = 'a300_00095'
CONFIG = Path(__file__).resolve().parent.parent / 'config' / 'a300_00095.yaml'


def make(spec, group='Test'):
    return build_groups({'groups': [{'name': group, 'checks': [spec]}]}, NS)[0][1][0]


def feed(check, hz, seconds, start=0.0, msg=None):
    """Deliver messages at hz for seconds; returns the time of the last one."""
    t = start
    for i in range(int(hz * seconds)):
        t = start + i / hz
        check.on_message(t, msg)
    return t


def graph(**publishers):
    return GraphInfo(topics={t: ['x/msg/Y'] for t in publishers}, publishers=publishers)


def test_shipped_config_builds():
    config = yaml.safe_load(CONFIG.read_text())
    groups = build_groups(config, config['robot_namespace'])
    ids = [c.id for _, checks in groups for c in checks]
    assert len(ids) == len(set(ids))
    assert any(c.topic == '/a300_00095/platform/bms/state' for _, checks in groups for c in checks)
    by_name = {c.name: c for _, checks in groups for c in checks}
    assert 'Wi-Fi' not in by_name
    assert by_name['Steam Deck 3'].topic == '/a300_00095/operators/steamdeck_3/joy'
    assert by_name['GPS navigation'].unit == 'gps-nav.service'
    mode = build_mode(config, config['robot_namespace'])
    assert mode.default_name == 'Manual'
    assert [r.name for r in mode.rules] == ['GPS navigation', 'GPS nav paused', 'Target tracking']
    gps = mode.rules[0]
    gps.on_message(0.0, Msg(data='{"state": "ROTATING", "message": "turning to goal"}'))
    assert mode.current(0.1, 0.0)[0]['name'] == 'GPS navigation'
    gps.on_message(1.0, Msg(data='{"state": "IDLE", "message": "waiting for goal"}'))
    assert mode.current(1.1, 1.0)[0]['name'] == 'Manual'  # the paused rule never got data
    assert by_name['Internet'].warn_ms == 1000  # 5G modem round trips reach 500 ms


def test_describe_does_not_shadow_live_fields():
    # The dashboard reads id/name/level/value/detail/metric from the same row as describe()
    config = yaml.safe_load(CONFIG.read_text())
    live = {'id', 'name', 'level', 'value', 'detail', 'metric'}
    for _, checks in build_groups(config, config['robot_namespace']):
        for check in checks:
            assert not live & check.describe().keys(), check.name


def test_resolve_name():
    assert resolve_name('platform/odom', NS) == '/a300_00095/platform/odom'
    assert resolve_name('/tf', NS) == '/tf'
    assert resolve_name('*atak*', NS) == '*atak*'


def test_get_field_paths():
    msg = Msg(status=Msg(status=2), buttons=[0, 1, 0])
    assert get_field(msg, 'status.status') == 2
    assert get_field(msg, 'buttons[1]') == 1


def test_rate_ok_warn_error():
    check = make({'name': 'IMU', 'type': 'rate', 'topic': 'imu', 'expected_hz': 100})
    last = feed(check, 100, 6)
    result = check.evaluate(Context(now=last + 0.01))
    assert result.level == OK and result.value == '100 Hz'

    slow = make({'name': 'IMU', 'type': 'rate', 'topic': 'imu', 'expected_hz': 100})
    last = feed(slow, 70, 6)
    assert slow.evaluate(Context(now=last + 0.01)).level == WARN

    slower = make({'name': 'IMU', 'type': 'rate', 'topic': 'imu', 'expected_hz': 100})
    last = feed(slower, 30, 6)
    result = slower.evaluate(Context(now=last + 0.01))
    assert result.level == ERROR and 'rate' in result.detail


def test_stale_and_missing():
    check = make({'name': 'GPS', 'type': 'rate', 'topic': 'fix', 'expected_hz': 5})
    assert check.evaluate(Context(now=1.0, in_grace=True)).level == WAITING
    no_pub = check.evaluate(Context(now=20.0, graph=graph()))
    assert (no_pub.level, no_pub.value) == (ERROR, 'NO PUBLISHER')
    no_data = check.evaluate(Context(now=20.0, graph=graph(**{'/a300_00095/fix': 1})))
    assert no_data.value == 'NO DATA'

    last = feed(check, 5, 3)
    stale = check.evaluate(Context(now=last + 5))
    assert (stale.level, stale.value) == (ERROR, 'STALE')


def test_missing_label_and_level():
    check = make({'name': 'Joy', 'topic': 'joy', 'timeout_s': 2, 'ok_label': 'CONNECTED',
                  'missing_label': 'DISCONNECTED', 'missing_level': 'warn'})
    last = feed(check, 20, 2)
    assert check.evaluate(Context(now=last + 0.1)).value == 'CONNECTED'
    result = check.evaluate(Context(now=last + 3))
    assert (result.level, result.value) == (WARN, 'DISCONNECTED')


def test_idle_topic():
    check = make({'name': 'cmd_vel', 'topic': 'cmd_vel', 'idle_ok': True, 'ok_label': 'ACTIVE',
                  'timeout_s': 1})
    assert check.evaluate(Context(now=30.0)).level == IDLE
    last = feed(check, 20, 2)
    assert check.evaluate(Context(now=last + 0.1)).value == 'ACTIVE'
    assert check.evaluate(Context(now=last + 5)).value == 'IDLE'


def test_latched_topic_never_stale():
    check = make({'name': 'Desc', 'topic': 'robot_description', 'timeout_s': 1})
    check.transient_local = True
    check.on_message(0.0)
    assert check.evaluate(Context(now=100.0)).level == OK


@pytest.mark.parametrize('pct, level', [(0.78, OK), (0.25, WARN), (0.10, ERROR), (78.0, OK)])
def test_battery_levels(pct, level):
    check = make({'name': 'Battery', 'type': 'battery', 'topic': 'bms/state', 'timeout_s': 10})
    check.on_message(0.0, Msg(percentage=pct, voltage=25.6, current=-3.0, power_supply_status=2))
    result = check.evaluate(Context(now=1.0))
    assert result.level == level
    assert result.value == f'{pct * 100 if pct <= 1 else pct:.0f}%'


def test_stale_value_check_leaves_trend_gap():
    battery = make({'name': 'Battery', 'type': 'battery', 'topic': 'bms/state', 'timeout_s': 10})
    battery.on_message(0.0, Msg(percentage=0.8, voltage=25.6, current=-3.0))
    stale = battery.evaluate(Context(now=30.0))
    assert stale.value == 'STALE' and stale.metric is None

    rate = make({'name': 'IMU', 'topic': 'imu', 'expected_hz': 100})
    feed(rate, 100, 1)
    assert rate.evaluate(Context(now=30.0)).metric == 0.0


def test_battery_without_percentage_reports_voltage():
    check = make({'name': 'Battery', 'type': 'battery', 'topic': 'bms/state'})
    check.on_message(0.0, Msg(percentage=float('nan'), voltage=25.1, current=float('nan')))
    result = check.evaluate(Context(now=1.0))
    assert (result.level, result.value) == (WARN, '25.1 V')


def test_navsat_fix_quality():
    check = make({'name': 'GPS', 'type': 'navsat', 'topic': 'fix', 'expected_hz': 5})
    last = feed(check, 5, 3, msg=Msg(status=Msg(status=2)))
    assert check.evaluate(Context(now=last + 0.1)).value == '5.0 Hz · RTK FIXED'
    check.on_message(last + 0.2, Msg(status=Msg(status=-1)))
    assert check.evaluate(Context(now=last + 0.3)).level == WARN


def test_bool_estop():
    check = make({'name': 'E-stop', 'type': 'bool', 'topic': 'estop', 'ok_value': False,
                  'true_label': 'ENGAGED', 'false_label': 'RELEASED'})
    check.on_message(0.0, Msg(data=False))
    assert check.evaluate(Context(now=1.0)).value == 'RELEASED'
    check.on_message(1.0, Msg(data=True))
    result = check.evaluate(Context(now=1.5))
    assert (result.level, result.value) == (WARN, 'ENGAGED')


def test_field_thresholds():
    check = make({'name': 'Temp', 'type': 'field', 'topic': 'mcu/temp', 'field': 'pcb',
                  'unit': ' °C', 'warn_above': 60, 'error_above': 75})
    for value, level in ((40.0, OK), (65.0, WARN), (80.0, ERROR)):
        check.on_message(0.0, Msg(pcb=value))
        assert check.evaluate(Context(now=0.1)).level == level


def test_diagnostics_array_uses_leaves():
    check = make({'name': 'Diag', 'type': 'diagnostics', 'topic': 'diagnostics_agg'})
    status = [Msg(name='/Platform', level=b'\x01', message=''),
              Msg(name='/Platform/Motors', level=b'\x01', message='hot'),
              Msg(name='/Sensors/IMU', level=b'\x00', message='OK')]
    check.on_message(0.0, Msg(status=status))
    result = check.evaluate(Context(now=0.1))
    assert result.level == WARN
    assert [item['name'] for item in result.items] == ['/Platform/Motors']


def test_diagnostics_exclude_does_not_promote_parents():
    check = make({'name': 'Diag', 'type': 'diagnostics', 'topic': 'diagnostics_agg',
                  'exclude': ['*MCU Firmware Version*']})
    status = [Msg(name='/Platform', level=b'\x01', message=''),
              Msg(name='/Platform/MCU', level=b'\x01', message=''),
              Msg(name='/Platform/MCU/updater: MCU Firmware Version', level=b'\x01',
                  message='New firmware available'),
              Msg(name='/Platform/Battery', level=b'\x00', message='OK')]
    check.on_message(0.0, Msg(status=status))
    result = check.evaluate(Context(now=0.1))
    assert (result.level, result.value) == (OK, 'OK')


def test_bool_idle_level():
    check = make({'name': 'Wi-Fi', 'type': 'bool', 'topic': 'wifi', 'false_label': 'DISCONNECTED',
                  'bad_level': 'idle'})
    check.on_message(0.0, Msg(data=False))
    result = check.evaluate(Context(now=0.1))
    assert (result.level, result.value) == (IDLE, 'DISCONNECTED')
    with pytest.raises(ConfigError):
        make({'name': 'Bad', 'type': 'diagnostics', 'topic': 'd', 'stale_level': 'idle'})


def test_node_patterns():
    check = make({'name': 'ATAK', 'type': 'node', 'node': '*atak*'})
    found = check.evaluate(Context(now=10, graph=GraphInfo(nodes={'/a300_00095/atak_bridge'})))
    assert found.level == OK
    lost = check.evaluate(Context(now=10, graph=GraphInfo(nodes={'/a300_00095/other'})))
    assert (lost.level, lost.value) == (ERROR, 'NOT RUNNING')

    relative = make({'name': 'CM', 'type': 'node', 'node': 'controller_manager'})
    ok = relative.evaluate(Context(now=10, graph=GraphInfo(nodes={'/a300_00095/controller_manager'})))
    assert ok.level == OK


def test_ros_graph_flags_empty_graph():
    check = make({'name': 'Graph', 'type': 'ros_graph', 'min_nodes': 3})
    lonely = GraphInfo(nodes={'/me'}, own_node='/me')
    result = check.evaluate(Context(now=20, graph=lonely))
    assert result.level == ERROR and 'ROS_SUPER_CLIENT' in result.detail


def test_system_check():
    check = make({'name': 'CPU', 'type': 'system', 'metric': 'cpu'})
    assert check.evaluate(Context(now=0, system={'cpu': 50.0})).level == OK
    assert check.evaluate(Context(now=0, system={'cpu': 90.0})).level == WARN
    assert check.evaluate(Context(now=0, system={})).level == IDLE


def test_interface_check():
    check = make({'name': 'Tailscale', 'type': 'interface', 'interface': 'tailscale0'})
    up = {'interfaces': {'tailscale0': {'up': True, 'ipv4': '100.64.0.10'}}}
    assert check.evaluate(Context(now=0, system=up)).value == '100.64.0.10'
    down = {'interfaces': {'tailscale0': {'up': False, 'ipv4': ''}}}
    assert check.evaluate(Context(now=0, system=down)).value == 'DOWN'


def test_non_critical_errors_only_warn():
    check = make({'name': 'Cam', 'topic': 'cam', 'expected_hz': 10, 'critical': False})
    result = check.evaluate(Context(now=30, graph=graph()))
    assert result.level == ERROR
    assert effective_level(check, result) == WARN


@pytest.mark.parametrize('spec, message', [
    ({'name': 'X', 'type': 'bogus'}, 'unknown check type'),
    ({'name': 'X', 'type': 'rate'}, 'need a topic'),
    ({'type': 'rate', 'topic': 't'}, 'has no name'),
    ({'name': 'X', 'type': 'system', 'metric': 'gpu'}, 'metric must be'),
])
def test_config_errors(spec, message):
    with pytest.raises(ConfigError, match=message):
        make(spec)


def test_navsat_custom_fix_labels_and_min_status():
    check = make({'name': 'GPS', 'type': 'navsat', 'topic': 'fix', 'min_status': 2,
                  'fix_labels': {2: 'RTK'}})
    check.on_message(0.0, Msg(status=Msg(status=1)))
    result = check.evaluate(Context(now=0.1))
    assert (result.level, result.value) == (WARN, 'RTK FLOAT')
    check.on_message(0.2, Msg(status=Msg(status=2)))
    assert check.evaluate(Context(now=0.3)).value == 'RTK'


def quaternion(roll, pitch, yaw):
    cr, sr = math.cos(math.radians(roll) / 2), math.sin(math.radians(roll) / 2)
    cp, sp = math.cos(math.radians(pitch) / 2), math.sin(math.radians(pitch) / 2)
    cy, sy = math.cos(math.radians(yaw) / 2), math.sin(math.radians(yaw) / 2)
    return Msg(w=cr * cp * cy + sr * sp * sy, x=sr * cp * cy - cr * sp * sy,
               y=cr * sp * cy + sr * cp * sy, z=cr * cp * sy - sr * sp * cy)


def odometry(roll, pitch, yaw):
    return Msg(pose=Msg(pose=Msg(orientation=quaternion(roll, pitch, yaw))))


def test_orientation_reports_yaw_roll_pitch():
    check = make({'name': 'IMU', 'type': 'orientation', 'topic': 'odom', 'warn_tilt_deg': 25,
                  'heading': 'enu'})
    check.on_message(0.0, odometry(-1.0, 2.0, 90.0))
    result = check.evaluate(Context(now=0.1))
    assert (result.level, result.value) == (OK, 'yaw 90°')
    assert result.detail == 'roll -1.0° · pitch +2.0°'
    assert result.metric == pytest.approx(2.0)


def test_orientation_tilt_and_empty_quaternion():
    check = make({'name': 'IMU', 'type': 'orientation', 'topic': 'odom',
                  'warn_tilt_deg': 25, 'error_tilt_deg': 35})
    check.on_message(0.0, odometry(0.0, 30.0, 0.0))
    assert check.evaluate(Context(now=0.1)).level == WARN
    check.on_message(0.2, odometry(40.0, 0.0, 0.0))
    assert check.evaluate(Context(now=0.3)).level == ERROR
    check.on_message(0.4, Msg(pose=Msg(pose=Msg(orientation=Msg(x=0.0, y=0.0, z=0.0, w=0.0)))))
    assert check.evaluate(Context(now=0.5)).value == 'NO ORIENTATION'


def test_bool_any_value_is_never_a_fault():
    check = make({'name': 'Tracking', 'type': 'bool', 'topic': 'object_tracking/enabled',
                  'ok_value': 'any', 'true_label': 'ENABLED', 'false_label': 'DISABLED',
                  'idle_ok': True, 'idle_label': 'NOT RUNNING'})
    assert check.evaluate(Context(now=30, graph=graph())).value == 'NOT RUNNING'
    for value, label in ((True, 'ENABLED'), (False, 'DISABLED')):
        check.on_message(1.0, Msg(data=value))
        assert check.evaluate(Context(now=1.1)).level == OK
        assert check.evaluate(Context(now=1.1)).value == label


def test_idle_detail_counts_publishers():
    check = make({'name': 'Steam Deck', 'topic': 'operators/steamdeck_1/joy', 'idle_ok': True,
                  'idle_label': 'NOT CONNECTED', 'timeout_s': 2})
    result = check.evaluate(Context(now=30, graph=graph(**{'/a300_00095/operators/steamdeck_1/joy': 1})))
    assert (result.level, result.value) == (IDLE, 'NOT CONNECTED')
    assert '1 publisher' in result.detail


SYSTEMD = {'LoadState': 'loaded', 'Result': 'success', 'StatusText': '',
           'ActiveEnterTimestamp': 'Mon 2026-11-02 16:43:05 EST'}


@pytest.mark.parametrize('active, sub, level, value', [
    ('active', 'running', OK, 'ACTIVE'),
    ('activating', 'start', WARN, 'ACTIVATING'),
    ('failed', 'failed', ERROR, 'FAILED'),
    ('inactive', 'dead', ERROR, 'INACTIVE'),
])
def test_systemd_states(active, sub, level, value):
    check = make({'name': 'ATAK', 'type': 'systemd', 'unit': 'mors@atak_bridge'})
    assert check.unit == 'mors@atak_bridge.service'
    assert check.evaluate(Context(now=0)).level == WAITING
    check.record({**SYSTEMD, 'ActiveState': active, 'SubState': sub})
    result = check.evaluate(Context(now=1))
    assert (result.level, result.value) == (level, value)
    if active == 'active':
        assert 'since 2026-11-02 16:43' in result.detail


def test_systemd_missing_unit_and_status_text():
    check = make({'name': 'Tailscale', 'type': 'systemd', 'unit': 'tailscaled.service',
                  'missing_level': 'warn'})
    check.record({'LoadState': 'not-found', 'ActiveState': 'inactive'})
    assert check.evaluate(Context(now=1)).value == 'NOT FOUND'
    check.record({**SYSTEMD, 'ActiveState': 'active', 'SubState': 'running',
                  'StatusText': 'Connected; user@; 100.64.0.10'})
    assert 'Connected; user@; 100.64.0.10' in check.evaluate(Context(now=2)).detail
    check.record(None, 'could not run systemctl')
    assert check.evaluate(Context(now=3)).value == 'UNKNOWN'


def fake_systemctl(load_state):
    def run(cmd, **kwargs):
        return subprocess.CompletedProcess(cmd, 0, f'LoadState={load_state}\nActiveState=inactive\n', '')
    return run


def test_probe_simulates_missing_units_in_local_test_mode(monkeypatch):
    monkeypatch.setattr(probes.subprocess, 'run', fake_systemctl('not-found'))
    monkeypatch.delenv(probes.SIMULATE_ENV, raising=False)
    monkeypatch.delenv(probes.FAILED_ENV, raising=False)
    props, _ = probes.systemd_state('mors@camera_streams.service')
    assert props['LoadState'] == 'not-found'

    monkeypatch.setenv(probes.SIMULATE_ENV, '1')
    props, _ = probes.systemd_state('mors@camera_streams.service')
    assert props['ActiveState'] == 'active' and 'simulated' in props['StatusText']

    monkeypatch.setenv(probes.FAILED_ENV, 'mors@atak_bridge')
    props, _ = probes.systemd_state('mors@atak_bridge.service')
    assert props['ActiveState'] == 'failed'


def test_probe_never_fakes_installed_units(monkeypatch):
    monkeypatch.setattr(probes.subprocess, 'run', fake_systemctl('loaded'))
    monkeypatch.setenv(probes.SIMULATE_ENV, '1')
    props, _ = probes.systemd_state('tailscaled.service')
    assert props['ActiveState'] == 'inactive'


def test_systemd_status_ok_reads_tailscale_state():
    check = make({'name': 'Tailscale', 'type': 'systemd', 'unit': 'tailscaled',
                  'status_ok': ['Connected'], 'missing_level': 'warn'})
    running = {**SYSTEMD, 'ActiveState': 'active', 'SubState': 'running'}
    check.record({**running, 'StatusText': 'Connected; user@; 100.64.0.10 fd7a::1'})
    result = check.evaluate(Context(now=1))
    assert (result.level, result.value) == (OK, 'CONNECTED')
    assert '100.64.0.10' in result.detail
    check.record({**running, 'StatusText': "Stopped; run 'tailscale up' to log in"})
    result = check.evaluate(Context(now=2))
    assert (result.level, result.value) == (WARN, 'STOPPED')
    check.record({**running, 'StatusText': ''})
    assert check.evaluate(Context(now=3)).value == 'ACTIVE'


def test_rate_hysteresis_stops_flapping():
    check = make({'name': 'Lidar', 'topic': 'cloud', 'expected_hz': 5})  # warn below 4 Hz
    last = feed(check, 3.8, 20)
    assert check.evaluate(Context(now=last + 0.01)).level == WARN
    # 4.1 Hz is above the threshold but not clearly: stays a warning instead of flapping
    last = feed(check, 4.1, 20, start=last + 1)
    result = check.evaluate(Context(now=last + 0.01))
    assert result.level == WARN and 'recovering' in result.detail
    last = feed(check, 4.6, 20, start=last + 1)
    assert check.evaluate(Context(now=last + 0.01)).level == OK
    # and from healthy, 4.1 Hz is fine
    last = feed(check, 4.1, 20, start=last + 1)
    assert check.evaluate(Context(now=last + 0.01)).level == OK


def test_orientation_identity_means_not_initialized():
    check = make({'name': 'IMU', 'type': 'orientation', 'topic': 'odom'})
    check.on_message(0.0, odometry(0.0, 0.0, 0.0))
    result = check.evaluate(Context(now=0.1))
    assert (result.level, result.value) == (ERROR, 'NOT INITIALIZED')
    check.on_message(0.2, odometry(0.0, 0.0, 0.01))
    assert check.evaluate(Context(now=0.3)).level == OK


def test_transient_local_stream_is_still_rate_checked():
    # platform/odom on the A300 streams at 50 Hz with transient-local QoS
    check = make({'name': 'Odom', 'topic': 'platform/odom', 'expected_hz': 50})
    check.transient_local = True
    last = feed(check, 50, 6)
    assert not check.latched
    result = check.evaluate(Context(now=last + 0.01))
    assert (result.level, result.value) == (OK, '50 Hz')
    stale = check.evaluate(Context(now=last + 5))
    assert stale.value == 'STALE'


@pytest.mark.parametrize('enu_yaw, compass', [
    (90, 'heading 0° N'), (0, 'heading 90° E'), (-90, 'heading 180° S'), (180, 'heading 270° W'),
    (45, 'heading 45° NE'),
])
def test_orientation_compass_heading(enu_yaw, compass):
    check = make({'name': 'IMU', 'type': 'orientation', 'topic': 'odom'})
    check.on_message(0.0, odometry(0.0, 1.0, enu_yaw))
    assert check.evaluate(Context(now=0.1)).value == compass


@pytest.mark.parametrize('status, level', [(2, OK), (1, WARN), (0, ERROR), (-1, ERROR)])
def test_gps_status_colors(status, level):
    check = make({'name': 'GPS', 'type': 'navsat', 'topic': 'fix',
                  'status_levels': {2: 'ok', 1: 'warn', 0: 'error', -1: 'error'}})
    check.on_message(0.0, Msg(status=Msg(status=status)))
    result = check.evaluate(Context(now=0.1))
    assert result.level == level
    if level != OK:
        assert result.detail


def ps4(axes):
    return Msg(axes=axes, buttons=[0] * 13)


@pytest.mark.parametrize('axes, level, value', [
    ([0.0, 0.0, 1.0, 0.0, 0.0, 1.0], OK, 'CONNECTED'),             # triggers at rest
    ([0.3, -0.2, -0.5, 0.0, 0.0, 1.0], OK, 'CONNECTED'),           # one trigger pressed
    ([0.0] * 8, IDLE, 'NOT CONNECTED'),                            # joy node, no controller
    ([], IDLE, 'NOT CONNECTED'),
])
def test_ps4_connection_from_trigger_axes(axes, level, value):
    check = make({'name': 'PS4', 'type': 'joystick', 'topic': 'joy_teleop/joy', 'timeout_s': 2})
    check.on_message(0.0, ps4(axes))
    result = check.evaluate(Context(now=0.1))
    assert (result.level, result.value) == (level, value)


def imu_msg(az, wz=0.001):
    return Msg(linear_acceleration=Msg(x=0.0, y=0.0, z=az), angular_velocity=Msg(x=0.0, y=0.0, z=wz))


def test_imu_checks_the_readings():
    check = make({'name': 'IMU 0', 'type': 'imu', 'topic': 'imu', 'expected_hz': 50})
    last = feed(check, 50, 3, msg=imu_msg(9.8))
    result = check.evaluate(Context(now=last + 0.01))
    assert (result.level, result.value) == (OK, '50 Hz')

    zeros = make({'name': 'IMU 0', 'type': 'imu', 'topic': 'imu', 'expected_hz': 50})
    last = feed(zeros, 50, 3, msg=imu_msg(0.0, 0.0))
    assert zeros.evaluate(Context(now=last + 0.01)).value == 'ALL ZEROS'

    wrong_units = make({'name': 'IMU 0', 'type': 'imu', 'topic': 'imu', 'expected_hz': 50})
    last = feed(wrong_units, 50, 3, msg=imu_msg(1.0))  # g instead of m/s^2
    assert wrong_units.evaluate(Context(now=last + 0.01)).level == WARN


def test_imu_gravity_is_smoothed():
    check = make({'name': 'IMU 0', 'type': 'imu', 'topic': 'imu', 'expected_hz': 50})
    last = feed(check, 50, 3, msg=imu_msg(9.8))
    check.on_message(last + 0.02, imu_msg(25.0))  # one bump while driving
    assert check.evaluate(Context(now=last + 0.03)).level == OK


def test_doodle_radio_interface_by_prefix():
    check = make({'name': 'Doodle', 'type': 'interface', 'interface': 'enx00301a*',
                  'require_ipv4': False, 'ok_label': 'CONNECTED',
                  'missing_label': 'NOT CONNECTED', 'missing_level': 'warn'})
    present = {'interfaces': {'br0': {'up': True, 'ipv4': '10.0.0.1'},
                              'enx00301a000001': {'up': True, 'ipv4': ''}}}
    assert check.evaluate(Context(now=0, system=present)).value == 'CONNECTED'
    absent = {'interfaces': {'br0': {'up': True, 'ipv4': '10.0.0.1'}}}
    result = check.evaluate(Context(now=0, system=absent))
    assert (result.level, result.value) == (WARN, 'NOT CONNECTED')
    simulated = {**absent, 'simulate_missing': True}
    assert check.evaluate(Context(now=0, system=simulated)).level == OK


def test_orientation_frozen_is_an_error():
    check = make({'name': 'IMU', 'type': 'orientation', 'topic': 'odom', 'frozen_s': 2})
    last = feed(check, 10, 3, msg=odometry(1.0, 2.0, 30.0))
    result = check.evaluate(Context(now=last + 0.01))
    assert (result.level, result.value) == (ERROR, 'FROZEN')
    check.on_message(last + 0.1, odometry(1.0, 2.0, 30.1))
    assert check.evaluate(Context(now=last + 0.2)).level == OK


def test_orientation_has_no_tilt_warning_unless_configured():
    check = make({'name': 'IMU', 'type': 'orientation', 'topic': 'odom'})
    check.on_message(0.0, odometry(0.0, 40.0, 10.0))
    assert check.evaluate(Context(now=0.1)).level == OK


def test_imu_frozen_and_gravity_check_off():
    check = make({'name': 'IMU 0', 'type': 'imu', 'topic': 'imu', 'expected_hz': 50,
                  'gravity_check': False, 'frozen_s': 2})
    last = feed(check, 50, 3, msg=imu_msg(1.0))  # odd gravity is fine with the check off...
    result = check.evaluate(Context(now=last + 0.01))
    assert (result.level, result.value) == (ERROR, 'FROZEN')  # ...but identical readings aren't
    check.on_message(last + 0.02, imu_msg(1.01))
    assert check.evaluate(Context(now=last + 0.03)).level == OK


def counters(sent, recv, packets_sent=0, packets_recv=0):
    return {'up': True, 'ipv4': '', 'bytes_sent': sent, 'bytes_recv': recv,
            'packets_sent': packets_sent, 'packets_recv': packets_recv}


def test_traffic_rates():
    check = make({'name': 'Tailscale traffic', 'type': 'traffic', 'interface': 'tailscale0'})
    first = check.evaluate(Context(now=0, system={'interfaces': {'tailscale0': counters(0, 0)}}))
    assert (first.level, first.value) == (OK, 'MEASURING')
    # 2 s later: 500 kB sent (2 Mbps), 2.5 kB received (10 kbps)
    later = {'interfaces': {'tailscale0': counters(500_000, 2_500, 400, 20)}}
    result = check.evaluate(Context(now=2, system=later))
    assert (result.level, result.value) == (OK, '↑ 2.0 Mbps · ↓ 10 kbps')
    assert result.metric == pytest.approx(2.0)
    assert '200 packets/s' in result.detail


def test_traffic_missing_interface_and_limits():
    check = make({'name': 'Radio traffic', 'type': 'traffic', 'interface': 'enx00301a*',
                  'warn_tx_mbps': 1})
    gone = check.evaluate(Context(now=0, system={'interfaces': {'eth0': counters(0, 0)}}))
    assert (gone.level, gone.value) == (IDLE, 'NO INTERFACE')
    check.evaluate(Context(now=1, system={'interfaces': {'enx00301aaabbcc': counters(0, 0)}}))
    busy = {'interfaces': {'enx00301aaabbcc': counters(1_000_000, 0)}}  # 8 Mbps
    assert check.evaluate(Context(now=2, system=busy)).level == WARN
    # Counters going backwards (radio re-plugged) start a new measurement
    replugged = {'interfaces': {'enx00301aaabbcc': counters(10, 0)}}
    assert check.evaluate(Context(now=3, system=replugged)).value == 'MEASURING'


def test_ping_reports_loss():
    check = make({'name': 'Internet', 'type': 'ping', 'host': '1.1.1.1', 'warn_ms': 1000})
    for rtt in (40.0, None, 500.0, 60.0):
        check.record(rtt)
    result = check.evaluate(Context(now=0))
    assert (result.level, result.value) == (OK, '60 ms')
    assert '25% loss over the last 4 pings' in result.detail


def snapshot():
    groups = [{'name': name, 'checks': [{'name': f'{name} check {i}', 'value': 'OK', 'level': 'ok',
                                         'detail': ''} for i in range(n)]}
              for name, n in (('Power', 2), ('Drive', 5), ('Sensors', 4), ('Network', 3),
                              ('Computer', 4))]
    groups[0]['checks'][1].update(level='warn', value='ENGAGED', detail='e-stop pressed')
    return {'robot': 'a300_00095', 'hostname': 'husky', 'time': 0, 'groups': groups,
            'graph': {'nodes': 7, 'topics': 25},
            'overall': {'level': 'warn', 'label': 'WARNING',
                        'counts': {'ok': 13, 'idle': 0, 'warn': 1, 'error': 0}}}


def test_cli_columns_follow_terminal_width():
    from husky_health_monitor.cli import render
    wide = render(snapshot(), color=False, width=120).splitlines()
    narrow = render(snapshot(), color=False, width=70).splitlines()
    assert wide[1].startswith('⚠ WARNING')  # overall status on top
    assert len(wide) < len(narrow)
    assert any('POWER' in line and 'SENSORS' in line for line in wide)
    for text in (wide, narrow):
        assert all(f'Computer check {i}' in '\n'.join(text) for i in range(4))
        assert max(len(line) for line in text) <= (120 if text is wide else 70)
    # Notes only with details, and only under warnings or errors
    assert 'e-stop pressed' not in '\n'.join(wide)
    assert 'e-stop pressed' in render(snapshot(), color=False, details=True, width=120)
    # A wide screen (like the robot's maximized terminal) gets three columns
    widest = render(snapshot(), color=False, width=190).splitlines()
    assert len(widest) < len(wide)


ROUTES = """Iface\tDestination\tGateway \tFlags\tRefCnt\tUse\tMetric\tMask\t\tMTU\tWindow\tIRTT
wlp3s0\t00000000\t0101A8C0\t0003\t0\t0\t600\t00000000\t0\t0\t0
br0\t00000000\t0100000A\t0003\t0\t0\t100\t00000000\t0\t0\t0
br0\t0083A8C0\t00000000\t0001\t0\t0\t100\t00FFFFFF\t0\t0\t0
"""


def test_default_gateway_from_routing_table(tmp_path, monkeypatch):
    routes = tmp_path / 'route'
    routes.write_text(ROUTES)
    assert probes.default_gateway(route_file=routes) == '10.0.0.1'  # lowest metric
    assert probes.default_gateway('wlp3s0', route_file=routes) == '192.168.1.1'
    assert probes.default_gateway('eth9', route_file=routes) is None
    assert probes.ping_target('1.1.1.1') == '1.1.1.1'


def test_ping_gateway_reports_target_and_missing_route():
    check = make({'name': '5G router', 'type': 'ping', 'host': 'default_gateway',
                  'interface': 'br0', 'warn_ms': 100, 'missing_level': 'warn'})
    check.record(0.4, '10.0.0.1')
    result = check.evaluate(Context(now=0))
    assert (result.level, result.value) == (OK, '0.4 ms')  # not rounded down to 0
    assert result.detail.startswith('10.0.0.1 (default gateway)')
    check.record(None, '')
    gone = check.evaluate(Context(now=1))
    assert (gone.level, gone.value) == (WARN, 'NO ROUTE') and 'through br0' in gone.detail


def test_mode_first_active_rule_wins():
    mode = ModeIndicator({'default': {'name': 'Manual'}, 'rules': [
        {'name': 'GPS navigation', 'topic': 'gps_nav/active', 'color': 'blue'},
        {'name': 'Target tracking', 'topic': 'object_tracking/enabled', 'color': 'violet'},
    ]}, NS)
    gps, tracking = mode.rules
    current, previous = mode.current(0.0, 100.0)
    assert current['name'] == 'Manual' and previous is None  # first call isn't a change
    assert 'no data yet' in current['detail']

    tracking.on_message(1.0, Msg(data=True))
    gps.on_message(1.0, Msg(data=False))
    current, previous = mode.current(1.1, 101.0)
    assert (current['name'], current['color'], previous) == ('Target tracking', 'violet', 'Manual')
    assert current['since'] == 101.0

    gps.on_message(2.0, Msg(data=True))  # both on: the first rule listed wins
    current, previous = mode.current(2.1, 102.0)
    assert (current['name'], previous) == ('GPS navigation', 'Target tracking')

    current, previous = mode.current(3.0, 103.0)  # unchanged: no event, same start time
    assert previous is None and current['since'] == 102.0


def test_mode_rule_values():
    mode = ModeIndicator({'rules': [
        {'name': 'GPS navigation', 'topic': 'mode', 'equals': ['gps', 'GPS_NAVIGATION']},
        {'name': 'Docking', 'topic': 'status', 'field': 'state', 'equals': 3, 'timeout_s': 2},
    ]}, NS)
    gps, docking = mode.rules
    gps.on_message(0.0, Msg(data='gps_navigation'))  # strings ignore case
    assert mode.current(0.1, 0.0)[0]['name'] == 'GPS navigation'
    gps.on_message(1.0, Msg(data='MANUAL'))
    docking.on_message(1.0, Msg(state=3))
    assert mode.current(1.1, 1.0)[0]['name'] == 'Docking'
    assert mode.current(5.0, 5.0)[0]['name'] == 'Manual'  # docking data went stale
    with pytest.raises(ConfigError):
        ModeIndicator({'rules': [{'name': 'X', 'topic': 't', 'color': 'red'}]}, NS)


def test_cli_shows_mode():
    from husky_health_monitor.cli import render
    snap = snapshot()
    assert 'MODE' not in render(snap, color=False, width=120)
    snap['mode'] = {'name': 'GPS navigation', 'color': 'blue', 'detail': '', 'since': 0}
    lines = render(snap, color=False, width=120).splitlines()
    assert lines[2].startswith('MODE GPS NAVIGATION')


def test_mode_rule_reads_json_status():
    mode = ModeIndicator({'rules': [{'name': 'GPS navigation', 'topic': 'gps_nav/status',
                                     'json_key': 'state', 'equals': ['NAVIGATING']}]}, NS)
    rule = mode.rules[0]
    rule.on_message(0.0, Msg(data='{"state": "IDLE", "distance": null}'))
    assert mode.current(0.1, 0.0)[0]['name'] == 'Manual'
    rule.on_message(1.0, Msg(data='{"state": "navigating", "distance": 42.0}'))
    current = mode.current(1.1, 1.0)[0]
    assert current['name'] == 'GPS navigation' and 'data.state = navigating' in current['detail']
    rule.on_message(2.0, Msg(data='not json'))  # a bad message just doesn't match
    assert mode.current(2.1, 2.0)[0]['name'] == 'Manual'
