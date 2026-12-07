#!/usr/bin/env bash
# Usage: bash record_aiw_bag.sh {check [topics...]|start [topics...]|status|stop|verify BAG_DIR}
# check로 센서와 좌표계를 확인하고 start로 녹화를 시작한다. stop은 파일을 닫고 검증까지 기다린다.
# 여러 로봇이 같은 주행을 기록할 때는 각 로봇에서 같은 EXPERIMENT_RUN_ID와 기준 서버 IP를 지정한다.
#   EXPERIMENT_RUN_ID=indoor_01 EXPECTED_NTP_SERVER=192.168.50.190 bash record_aiw_bag.sh start
set -eo pipefail
umask 022   # 컨테이너(root)가 만든 bag 을 호스트 사용자(robotis)가 읽고 scp 로 가져갈 수 있게 한다 (원본은 077)
script_path=$(realpath -- "${BASH_SOURCE[0]}")
# 이식할 때 로봇 이름·DDS 도메인을 아래 DOMAINS와 맞추고 DEFAULT_TOPICS·SENSORS도 함께 편집한다.
BAG_ROBOT_ID=Walker   # ROBOTIS AI Worker FFW-SG2
BAG_DOMAIN_ID=30
BAG_DISK_UUID=''   # Scout 전용. Walker는 컨테이너의 /workspace/bags(호스트 ~/ai_worker/docker/workspace/bags)에 저장한다.
BAG_SPLIT_BYTES=0  # 0이면 start~stop당 MCAP 파일 하나. 파일 내부 4 MiB 압축 청크와 별개다.
case "${1:-}" in
  check|start)
    if [[ -n "${ROBOT_ID:-}" && "$ROBOT_ID" != "$BAG_ROBOT_ID" ]]; then
      printf 'ROBOT_ID=%s does not match this script (%s). Use the matching robot script.
' "$ROBOT_ID" "$BAG_ROBOT_ID" >&2
      exit 1
    fi
    # AI Worker 컨테이너(ai_worker)의 ROS 2 Jazzy와 ros2_ws를 불러온다. 로봇 노드가 쓰는 RMW와 같아야 토픽이 보인다.
    # 지금 이 로봇의 터미널들은 rmw_zenoh_cpp를 쓴다. 다른 RMW로 돌리면 RMW_IMPLEMENTATION=...을 앞에 붙여 실행한다.
    source /opt/ros/jazzy/setup.bash
    source /root/ros2_ws/install/setup.bash
    export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_zenoh_cpp}"
    # 컨테이너에는 chronyc 가 없다. 호스트의 chronyc(aarch64)를 /workspace/aiw/bin 에 복사해 두었고, 컨테이너가 호스트 네트워크를
    # 쓰므로 호스트 chronyd(127.0.0.1:323)에 읽기 명령이 닿는다. 시간 동기 점검이 이 chronyc 를 쓴다.
    export PATH="/workspace/aiw/bin:$PATH"
    # setup 파일도 도메인을 지정할 수 있어 마지막에 덮어쓴다. 발행 노드도 같은 DDS 도메인을 써야 한다.
    export ROBOT_ID="$BAG_ROBOT_ID" ROS_DOMAIN_ID="$BAG_DOMAIN_ID"
    ;;
esac
exec python3 - "$script_path" "$BAG_ROBOT_ID" "$BAG_DOMAIN_ID" "$BAG_DISK_UUID" "$BAG_SPLIT_BYTES" "$@" <<'RECORDER_PYTHON'
"""Linux, Python >= 3.8, ROS 2."""
from collections import Counter
from functools import partial
import csv
import fcntl
import hashlib
import ipaddress
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time
import uuid

DOMAINS = {'Go2': 0, 'Husky_1': 1, 'Husky_2': 2, 'Scout': 3,
           'Walker': 30, 'AMR_1': 5, 'AMR_2': 6, 'AMR_3': 7}
# DEFAULT_TOPICS는 기록할 절대 이름이다. check/start 뒤에 이름을 직접 쓰면 기본 목록 전체를 대체한다.
# Go2의 위치 후보는 이 로봇의 ROS 목록에서 확인한 이름이다. 실제 송신 여부는 SLAM 등 실행 상태에 달려 있다.
DEFAULT_TOPICS = {
    'Go2': ['/tf', '/tf_static', '/livox/imu', '/livox/lidar', '/odom', '/lowstate', '/sportmodestate',
            '/utlidar/robot_odom', '/utlidar/robot_pose', '/uslam/frontend/odom',
            '/uslam/localization/odom', '/lio_sam_ros2/mapping/odometry'],
    'Scout': ['/tf', '/tf_static', '/ouster/imu', '/ouster/points', '/odom', '/oak/thermal/image_raw'],
    # AI Worker(FFW-SG2): TF·오도메트리·관절, 좌우 라이다와 합친 스캔, 헤드 카메라(ZED Mini, 압축 영상),
    # 그리고 Nav2/SLAM을 켰을 때만 나오는 지도·위치·경로·속도 명령. 발행자가 없는 토픽은 경고만 나오고 기록은 계속된다.
    'Walker': ['/tf', '/tf_static', '/odom', '/joint_states', '/scan_left', '/scan_right', '/scan',
            '/zed/zed_node/left/image_rect_color/compressed', '/zed/zed_node/left/camera_info',
            '/zed/zed_node/right/image_rect_color/compressed', '/zed/zed_node/right/camera_info', '/zed/zed_node/imu/data',
            '/map', '/amcl_pose', '/goal_pose', '/plan', '/cmd_vel'],
}
# SENSORS에는 주행에 꼭 필요한 토픽을 둔다. 선택한 목록에 이 중 하나도 없으면 선택한 토픽 전부를 필수로 본다.
SENSORS = {'Go2': ['/livox/imu', '/livox/lidar'], 'Scout': ['/ouster/imu', '/ouster/points'],
           'Walker': ['/scan_left', '/scan_right', '/odom']}
MOTION_SAMPLE_SECONDS = 3
TF_AND_ODOM_TYPES = {'tf2_msgs/msg/TFMessage', 'nav_msgs/msg/Odometry'}
# MCAP 플러그인이 녹화 중 약 4 MiB 단위로 LZ4 압축한다. 청크 CRC와 메시지 인덱스도 파일 안에 남긴다.
MCAP_YAML = '''noChunking: false
noChunkCRC: false
noMessageIndex: false
noSummary: false
chunkSize: 4194304
compression: "Lz4"
compressionLevel: "Fast"
forceCompression: true
'''
# 정적 TF는 시작할 때 한 번만 보낼 수 있다. 살아 있는 발행자가 보관한 변환도 받도록 transient_local로 구독한다.
# 다른 로봇이 /robot/tf_static처럼 이름을 바꿔 쓰면 그 절대 이름도 같은 QoS로 등록한다.
QOS_YAML = '''/tf_static:
  history: keep_last
  depth: 100
  reliability: reliable
  durability: transient_local
'''


def save(path, value):
    path = Path(path)
    temp = path.with_name(path.name + '.tmp-' + str(os.getpid()))
    temp.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    os.replace(temp, path)


def read_json(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def command(args, timeout=3, extra_env=None):
    started = time.time_ns()
    mono = time.monotonic_ns()
    try:
        p = subprocess.run(args, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                           text=True, errors='replace', timeout=timeout,
                           env={**os.environ, 'LC_ALL': 'C', **(extra_env or {})})
        result = {'exit_code': p.returncode, 'stdout': p.stdout, 'stderr': p.stderr}
    except (OSError, subprocess.TimeoutExpired) as error:
        result = {'exit_code': None, 'error': str(error)}
    return {'command': args, 'started_epoch_ns': started, 'duration_ns': time.monotonic_ns() - mono, **result}


def boot_id():
    return Path('/proc/sys/kernel/random/boot_id').read_text().strip()


def process_identity(pid):
    try:
        parts = Path('/proc/{}/stat'.format(int(pid))).read_text().rsplit(')', 1)[1].split()
        return {'pid': int(pid), 'ticks': parts[19], 'state': parts[0], 'boot_id': boot_id()}
    except (OSError, ValueError, IndexError):
        return None


def alive(identity):
    if not identity:
        return False
    current = process_identity(identity['pid'])
    return bool(current and current['state'] not in ('Z', 'X')
                and current['ticks'] == str(identity['ticks'])
                and current['boot_id'] == identity.get('boot_id', current['boot_id']))


def experiment_context(robot):
    # 공통 실험 ID로 로봇별 bag을 짝짓고 기대 NTP 서버와 실제 선택 서버를 비교한다.
    # EXPECTED_NTP_SERVER는 비교용 IP다. chronyd가 접속할 서버는 각 호스트의 chrony 설정에서 지정한다.
    run_id = os.environ.get('EXPERIMENT_RUN_ID', '')
    server = os.environ.get('EXPECTED_NTP_SERVER', '192.168.50.190' if robot in ('Go2', 'Walker') else '')
    if run_id and not re.fullmatch(r'[A-Za-z0-9_-]+', run_id):
        raise RuntimeError('EXPERIMENT_RUN_ID must contain only letters, digits, _ or -')
    if server:
        server = str(ipaddress.ip_address(server))
    return {'experiment_run_id': run_id, 'expected_ntp_server': server}


def time_sample(phase, robot, domain, previous=None, extended=False, context=None):
    # epoch는 다른 호스트와 시각을 비교할 때 쓴다. monotonic은 한 호스트의 같은 부팅 내에서
    # 흐른 시간만 재므로, 두 시계의 경과 시간 차이로 시계 점프나 절전 구간을 찾을 수 있다.
    before = time.monotonic_ns()
    epoch = time.time_ns()
    after = time.monotonic_ns()
    mono = (before + after) // 2
    sample = {'phase': phase, 'robot_id': robot, 'ros_domain_id': domain,
              'epoch_ns': epoch, 'monotonic_ns': mono, 'boot_id': boot_id(),
              'clock_read_uncertainty_ns': (after - before + 1) // 2,
              **(context if context is not None else experiment_context(robot))}
    if previous and previous['boot_id'] == sample['boot_id']:
        sample['realtime_minus_monotonic_delta_ns'] = (
            sample['epoch_ns'] - previous['epoch_ns'] - mono + previous['monotonic_ns'])
    # tracking은 호스트 시계의 오차 추정치, sources는 선택 기준원과 응답 상태다. -n -c는 숫자·CSV 출력이다.
    # 각 조회의 원문·종료 상태도 남겨서 나중에 서버 변경이나 chronyd 응답 실패를 구분할 수 있다.
    sample['tracking'] = command(['chronyc', '-n', '-c', 'tracking'])
    sample['sources'] = command(['chronyc', '-n', '-c', 'sources'])
    sample['activity'] = command(['chronyc', 'activity'])
    if extended:
        # 시작 전과 종료 후에는 기준원별 통계·서비스 상태까지 저장한다. 녹화 중에는 짧은 조회만 반복한다.
        sample['tracking_text'] = command(['chronyc', '-n', 'tracking'])
        sample['sources_text'] = command(['chronyc', '-n', 'sources', '-v'])
        sample['sourcestats'] = command(['chronyc', '-n', 'sourcestats', '-v'])
        # ntpdata can require local chrony socket privileges. Preserve errors; never sudo.
        sample['ntpdata'] = command(['chronyc', '-n', 'ntpdata'])
        sample['chrony_service'] = command(['systemctl', 'show', 'chrony.service', '-p', 'ActiveState', '-p', 'MainPID', '-p', 'ExecMainStartTimestampMonotonic', '-p', 'NRestarts'])
    sample['query_duration_ns'] = time.monotonic_ns() - before
    sample['clock_metrics'], sample['time_issues'] = assess_time(sample, previous)
    return sample


def chrony_rows(sample, key):
    result = sample[key]
    if result['exit_code'] != 0:
        raise ValueError('chronyc ' + key + ' unavailable')
    return list(csv.reader(result['stdout'].splitlines()))


def assess_time(sample, previous=None):
    metrics = {'selected_source': None, 'estimated_utc_error_bound_ms': None}
    issues = []
    try:
        rows = chrony_rows(sample, 'tracking')
        if len(rows) != 1 or len(rows[0]) != 14:
            raise ValueError('unrecognised chronyc tracking CSV layout')
        values = rows[0]
        correction, last, rms, delay, dispersion = (1000 * float(values[i]) for i in (4, 5, 6, 10, 11))
        if not all(math.isfinite(v) for v in (correction, last, rms, delay, dispersion)):
            raise ValueError('non-finite chrony tracking value')
        metrics.update(ref_id=values[0], stratum=int(values[2]), leap=values[13],
                       system_correction_ms=correction, last_offset_ms=last, rms_offset_ms=rms,
                       root_delay_ms=delay, root_dispersion_ms=dispersion)
        if values[0].upper() in ('00000000', '7F7F0101'):
            issues.append('no external reference selected')
        elif values[13] not in ('Normal', 'Insert second', 'Delete second') or not 0 < metrics['stratum'] < 16:
            issues.append('chrony reports not synchronised')
        else:
            # 최상위 기준 시각과 이 호스트 사이의 추정 오차 상한(ms). 센서 자체 시각이나 두 로봇의 실측 시차는 별도다.
            metrics['estimated_utc_error_bound_ms'] = abs(correction) + dispersion + delay / 2
        if abs(correction) >= 1:
            issues.append('remaining host clock correction >= 1 ms')
    except (ValueError, csv.Error) as error:
        issues.append(str(error))
    try:
        selected = next((r for r in chrony_rows(sample, 'sources') if len(r) >= 7 and r[1] == '*'), None)
        if selected is None:
            issues.append('no selected source in chronyc sources')
        else:
            source = selected[2] if selected[0] == '#' else str(ipaddress.ip_address(selected[2]))
            metrics.update(selected_source=source, reach_octal=selected[5], last_rx_s=int(selected[6]))
            if int(selected[5], 8) == 0 or metrics['last_rx_s'] > max(90, 3 * 2 ** int(selected[4])):
                issues.append('selected source has no recent replies')
            if sample.get('expected_ntp_server') and source != sample['expected_ntp_server']:
                issues.append('selected source differs from expected server ' + sample['expected_ntp_server'])
            old_source = (previous or {}).get('clock_metrics', {}).get('selected_source')
            if old_source and old_source != source:
                issues.append('selected source changed from ' + old_source + ' to ' + source)
    except (ValueError, csv.Error) as error:
        issues.append(str(error))
    if previous:
        if previous['boot_id'] != sample['boot_id']:
            issues.append('boot ID changed between time samples')
        else:
            uncertainty = sample['clock_read_uncertainty_ns'] + previous.get('clock_read_uncertainty_ns', 0)
            if abs(sample['realtime_minus_monotonic_delta_ns']) >= 1_000_000 + uncertainty:
                issues.append('wall clock diverged from monotonic time by >= 1 ms (clock step or suspend)')
    return metrics, issues


def storage(robot, disk_uuid, split_bytes):
    if robot == 'Scout':
        if not disk_uuid:
            raise RuntimeError('Scout SSD UUID is required')
        found = command(['findmnt', '-J', '-S', 'UUID=' + disk_uuid,
                         '-o', 'TARGET,SOURCE,OPTIONS,FSTYPE'], timeout=5)
        mounts = json.loads(found.get('stdout') or '{}').get('filesystems', [])
        if found['exit_code'] != 0 or len(mounts) != 1:
            raise RuntimeError('Cannot locate a unique Scout SSD mount for UUID=' + disk_uuid)
        mount = mounts[0]
        if command(['mountpoint', '-q', mount['target']])['exit_code'] != 0:
            raise RuntimeError('Scout SSD is not a mount point')
        expected = command(['readlink', '-f', '/dev/disk/by-uuid/' + disk_uuid])
        actual = command(['readlink', '-f', mount['source']])
        if expected['exit_code'] != 0 or actual['exit_code'] != 0 or not expected.get('stdout', '').strip() or expected['stdout'] != actual['stdout']:
            raise RuntimeError('Mounted device does not match the configured Scout SSD UUID')
        if 'ro' in mount['options'].split(','):
            raise RuntimeError('Scout SSD is read-only')
        dest = Path(mount['target']) / 'Scout_bags'
        details = mount
    else:
        # 홈 디스크를 쓰는 로봇은 ~/<로봇 이름>_bags에 저장한다. 전용 외장 디스크는 위 Scout 분기에서 검사한다.
        dest = Path('/workspace/bags') if robot == 'Walker' else Path.home() / (robot + '_bags')
        found = command(['findmnt', '-J', '-T', str(Path.home()), '-o', 'TARGET,SOURCE,FSTYPE,OPTIONS'])
        details = {'home_filesystem': found}
    if robot == 'Scout' and details.get('fstype') in ('vfat', 'msdos') and (split_bytes == 0 or split_bytes >= 4 * 1024**3):
        raise RuntimeError('FAT32 requires BAG_SPLIT_BYTES below 4 GiB; use a suitable filesystem or set a split size')
    dest.mkdir(parents=True, exist_ok=True)
    probe = dest / ('.write-check-' + uuid.uuid4().hex)
    with probe.open('x') as stream:
        stream.write('probe\n')
    probe.unlink()
    free = shutil.disk_usage(dest).free
    if free < 2 * 1024**3:
        raise RuntimeError('Less than 2 GiB free at ' + str(dest))
    return dest, {'destination': str(dest), 'free_bytes': free, 'disk_uuid': disk_uuid, 'mount': details}


def simulation_time_parameters(node, names):
    result = {}
    try:
        from rcl_interfaces.srv import GetParameters
        import rclpy
    except ImportError as error:
        return {name: {'state': 'unavailable', 'error': str(error)} for name in names}
    for name in names:
        client = None
        try:
            client = node.create_client(GetParameters, name.rstrip('/') + '/get_parameters')
            if not client.wait_for_service(timeout_sec=0.5):
                result[name] = {'state': 'unavailable'}
                continue
            request = GetParameters.Request()
            request.names = ['use_sim_time']
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=1.0)
            response = future.result() if future.done() else None
            values = response.values if response else []
            result[name] = ({'state': 'read', 'use_sim_time': values[0].bool_value}
                            if values and values[0].type == 1 else {'state': 'not_read'})
        except Exception as error:
            result[name] = {'state': 'unavailable', 'error': str(error)}
        finally:
            if client is not None:
                node.destroy_client(client)
    return result


def sample_motion_topics(node, endpoints):
    import rclpy
    from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy, qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message

    # check에서만 잠깐 구독한다. /tf_static은 발행자가 보관 중인 값까지 받고, 동적 토픽은 best effort도 받는다.
    static_qos = QoSProfile(depth=100, reliability=QoSReliabilityPolicy.RELIABLE,
                            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
    supported = TF_AND_ODOM_TYPES | {'geometry_msgs/msg/PoseStamped'}
    samples = {}
    subscriptions = []

    def receive(message, *, sample):
        sample['received'] += 1
        if hasattr(message, 'transforms'):
            sample['frames'].update((t.header.frame_id, t.child_frame_id) for t in message.transforms)
        elif hasattr(message, 'child_frame_id'):
            sample['frames'].add((message.header.frame_id, message.child_frame_id))
        else:
            sample['frames'].add((message.header.frame_id,))

    for topic, publishers in endpoints.items():
        types = {p['type'] for p in publishers}
        if not types.intersection(supported):
            continue
        sample = samples[topic] = {'received': 0, 'frames': set()}
        if len(types) != 1:
            sample['error'] = 'multiple publisher types ' + ', '.join(sorted(types))
            continue
        try:
            qos = static_qos if topic.endswith('/tf_static') else qos_profile_sensor_data
            sub = node.create_subscription(get_message(next(iter(types))), topic, partial(receive, sample=sample), qos)
            subscriptions.append(sub)
        except Exception as error:
            sample['error'] = str(error)
    try:
        deadline = time.monotonic() + MOTION_SAMPLE_SECONDS
        while subscriptions and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        for sub in subscriptions:
            node.destroy_subscription(sub)
    for sample in samples.values():
        sample['frames'] = sorted(sample['frames'])
    return samples


def graph_snapshot(topics, required, robot, sample_motion=False):
    import rclpy
    rclpy.init(args=[])
    node = None
    try:
        node = rclpy.create_node('bag_check_' + robot.lower() + '_' + str(os.getpid()))
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        inspected = list(topics)
        if sample_motion:
            # 다른 이름의 TF·Odometry도 check에서 찾아본다. 실제 녹화 목록은 기본값 또는 명령행에서 선택한 토픽이다.
            inspected += sorted(name for name, types in node.get_topic_names_and_types()
                                if name not in topics and TF_AND_ODOM_TYPES.intersection(types))
        result = {}
        for topic in inspected:
            endpoints = node.get_publishers_info_by_topic(topic)
            result[topic] = [{'node': item.node_namespace.rstrip('/') + '/' + item.node_name,
                              'type': item.topic_type, 'qos': str(item.qos_profile)} for item in endpoints]
        names = sorted({entry['node'] for topic in required for entry in result.get(topic, [])})
        sim_time = simulation_time_parameters(node, names)
        graph = {'topics': result, 'missing_required': [t for t in required if not result.get(t)],
                 'missing_optional': [t for t in topics if t not in required and not result.get(t)],
                 'use_sim_time': sim_time,
                 'simulation_clock_publishers': [name for name, value in sim_time.items() if value.get('use_sim_time') is True],
                 'method': 'direct rclpy discovery in recorder domain; not cached ros2 daemon data',
                 'sensor_rates_or_header_clock_source_verified': False}
        if sample_motion:
            try:
                graph['motion_sample_seconds'] = MOTION_SAMPLE_SECONDS
                graph['motion_samples'] = sample_motion_topics(node, result)
            except Exception as error:
                graph['motion_sample_error'] = str(error)
        return graph
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


def inspect_mcap(path):
    """Check physical chunk headers and count indexed messages without rereading LiDAR payloads."""
    if not path.is_file():
        raise ValueError('MCAP file missing: ' + str(path))
    magic = b'\x89MCAP0\r\n'
    channels = {}
    indexed = Counter()
    chunks = 0
    with path.open('rb') as stream:
        end = os.fstat(stream.fileno()).st_size - len(magic)
        if end < 37 or stream.read(8) != magic:
            raise ValueError('invalid MCAP header in ' + str(path))
        stream.seek(end)
        if stream.read(8) != magic:
            raise ValueError('missing MCAP trailer in ' + str(path))
        stream.seek(8)
        footer = False
        while stream.tell() < end:
            start = stream.tell()
            prefix = stream.read(9)
            if len(prefix) != 9:
                raise ValueError('truncated record header in ' + str(path))
            op, size = struct.unpack('<BQ', prefix)
            if start == len(magic) and op != 0x01:
                raise ValueError('missing MCAP Header record in ' + str(path))
            following = start + 9 + size
            if following > end:
                raise ValueError('truncated MCAP record in ' + str(path))
            if op == 0x06:  # Chunk
                if size < 47:  # fields through records length plus the frame signature
                    raise ValueError('invalid chunk length in ' + str(path))
                stream.seek(28, os.SEEK_CUR)  # two times, uncompressed size, CRC
                codec_len, = struct.unpack('<I', stream.read(4))
                if codec_len != 3 or stream.read(3) != b'lz4':
                    raise ValueError('chunk at byte {} is not LZ4 in {}'.format(start, path))
                data_len, = struct.unpack('<Q', stream.read(8))
                if data_len != size - 43 or data_len < 4 or stream.read(4) != b'\x04\x22\x4d\x18':
                    raise ValueError('invalid LZ4 frame header or length in ' + str(path))
                chunks += 1
            elif op == 0x07:  # Message Index: each entry is a timestamp and an offset (16 bytes)
                if size < 6:
                    raise ValueError('short message index in ' + str(path))
                channel, length = struct.unpack('<HI', stream.read(6))
                if length != size - 6 or length % 16:
                    raise ValueError('invalid message index in ' + str(path))
                indexed[channel] += length // 16
            elif op == 0x04:  # summary copy of Channel
                if size < 8:
                    raise ValueError('short channel record in ' + str(path))
                channel, _, length = struct.unpack('<HHI', stream.read(8))
                if length > min(size - 8, 65535):
                    raise ValueError('invalid channel topic in ' + str(path))
                channels[channel] = stream.read(length).decode('utf-8')
            elif op == 0x05:
                raise ValueError('message outside a compressed chunk in ' + str(path))
            elif op == 0x02:
                footer = following == end and size == 20
            stream.seek(following)
    if not footer or not chunks or not indexed or not indexed.keys() <= channels.keys():
        raise ValueError('missing MCAP footer, LZ4 chunks or message indexes in ' + str(path))
    counts = Counter()
    for channel, count in indexed.items():
        counts[channels[channel]] += count
    if not sum(counts.values()):
        raise ValueError('no indexed messages in ' + str(path))
    return {'file': path.name, 'lz4_chunks': chunks, 'topic_counts': dict(counts)}


def verify_bag(output, run):
    # 실제 청크의 LZ4 헤더와 토픽별 인덱스 건수를 metadata.yaml과 대조한다. 필수 센서는 1건 이상이어야 한다.
    import yaml
    metadata = yaml.safe_load((output / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    paths = metadata['relative_file_paths']
    if metadata['storage_identifier'] != 'mcap' or not paths:
        raise ValueError('expected MCAP files in metadata.yaml')
    if run.get('split_bytes') == 0:
        on_disk = {p.name for p in output.glob('*.mcap') if p.is_file()}
        if len(paths) != 1 or on_disk != {Path(paths[0]).name}:
            raise ValueError('Single-file recording expected one matching .mcap file. '
                             'Metadata lists {} and the bag directory contains {}'.format(paths, sorted(on_disk)))
    counts = Counter()
    files = []
    for name in paths:
        path = Path(name)
        # Some Foxy writers put an absolute path here; locate copied bags by their local files.
        path = output / (path.name if path.is_absolute() else path)
        info = inspect_mcap(path)
        files.append(info)
        counts.update(info['topic_counts'])
    declared = {t['topic_metadata']['name']: t['message_count'] for t in metadata['topics_with_message_count']
                if t['message_count']}
    if dict(counts) != declared or sum(counts.values()) != metadata['message_count']:
        raise ValueError('MCAP message indexes disagree with metadata.yaml')
    required = run.get('required_topics', [])
    missing = [t for t in required if not counts[t]]
    if missing:
        raise ValueError('no recorded messages for required topics: ' + ', '.join(missing))
    return {'codec': 'lz4', 'files': files, 'lz4_chunks': sum(f['lz4_chunks'] for f in files),
            'topic_counts': dict(counts), 'message_count': sum(counts.values()), 'required_topics': required,
            'optional_topics_without_messages': [t for t in run.get('topics', []) if t not in required and not counts[t]]}


def storage_backend():
    # ROS 배포판에 따라 MCAP 설정 전달 방식이 다르다. CLI 옵션이 없는 Foxy는 이 호스트용으로 빌드한
    # 플러그인과 쓰기 시험을 쓴다. 다른 장비의 Foxy에 이식할 때는 해당 ROS·CPU에 맞는 빌드가 필요하다.
    help_result = command(['ros2', 'bag', 'record', '--help'], timeout=10)
    if help_result['exit_code'] != 0:
        raise RuntimeError('Cannot run ros2 bag record --help: ' + str(help_result))
    native = '--storage-config-file' in help_result['stdout']
    prefix = Path.home() / '.local/opt/go2-mcap-foxy'
    if not native:
        if os.environ.get('ROS_DISTRO') != 'foxy' or not (prefix / 'lib/librosbag2_storage_mcap.so').is_file():
            raise RuntimeError('LZ4 recording requires --storage-config-file or the Go2 Foxy overlay at ' + str(prefix))
        for key, directory in [('AMENT_PREFIX_PATH', prefix), ('LD_LIBRARY_PATH', prefix / 'lib')]:
            os.environ[key] = os.pathsep.join([str(directory), os.environ.get(key, '')]).rstrip(os.pathsep)
    plugin = command(['ros2', 'pkg', 'prefix', 'rosbag2_storage_mcap'], timeout=10)
    if plugin['exit_code'] != 0:
        raise RuntimeError('Cannot locate the rosbag2_storage_mcap plugin')
    backend = {'mode': 'cli' if native else 'foxy-overlay', 'plugin_prefix': plugin['stdout'].strip()}
    if not native:
        if Path(backend['plugin_prefix']).resolve() != prefix.resolve():
            raise RuntimeError('ROS selected a different MCAP plugin: ' + backend['plugin_prefix'])
        backend['library_sha256'] = hashlib.sha256((prefix / 'lib/librosbag2_storage_mcap.so').read_bytes()).hexdigest()
        with tempfile.TemporaryDirectory(prefix='go2-mcap-check-') as scratch:
            config = Path(scratch) / 'mcap.yaml'
            config.write_text(MCAP_YAML)
            probe = prefix / 'lib/rosbag2_storage_mcap/go2_mcap_probe'
            test = command([str(probe), str(Path(scratch) / 'probe')], timeout=10,
                           extra_env={'GO2_FOXY_MCAP_CONFIG': str(config)})
            if test['exit_code'] != 0:
                raise RuntimeError('Foxy MCAP write probe failed: ' + str(test))
            backend['probe'] = inspect_mcap(Path(scratch) / 'probe.mcap')
            if backend['probe']['topic_counts'] != {'/storage_probe': 1}:
                raise RuntimeError('Foxy MCAP probe message is missing')
    return backend, plugin, help_result


def preflight(robot, domain, disk_uuid, split_bytes, topics, script, sample_motion=False):
    if os.geteuid() == 0 and robot != 'Walker':   # Walker(AI Worker): ai_worker 컨테이너는 root로 돈다
        raise RuntimeError('Run as the normal robot user, without sudo')
    if os.environ.get('ROS_DOMAIN_ID') != str(domain):
        raise RuntimeError('ROS_DOMAIN_ID was not set after the ROS setup scripts')
    backend, plugin, help_result = storage_backend()
    context = experiment_context(robot)
    # 기본은 시간 문제를 경고하고 센서 기록을 허용한다. REQUIRE_TIME_SYNC=1이면 시작 전 시간 경고로 녹화를 막는다.
    strict = os.environ.get('REQUIRE_TIME_SYNC', '0')
    if strict not in ('0', '1'):
        raise ValueError('REQUIRE_TIME_SYNC must be 0 or 1')
    dest, disk = storage(robot, disk_uuid, split_bytes)
    sample = time_sample('before-start', robot, domain, extended=True, context=context)
    required = [t for t in SENSORS[robot] if t in topics] or topics
    try:
        graph = graph_snapshot(topics, required, robot, sample_motion=sample_motion)
    except Exception as error:
        graph = {'error': str(error), 'missing_required': [], 'missing_optional': [],
                 'use_sim_time': {}, 'simulation_clock_publishers': []}
    report = {'version': 3, 'robot_id': robot, 'ros_domain_id': domain, 'hostname': socket.gethostname(), **context,
              'boot_id': boot_id(), 'epoch_ns': time.time_ns(), 'storage': disk, 'topics': topics,
              'required_topics': required, 'graph': graph, 'time_before': sample,
              'time_preflight_issues': sample['time_issues'], 'require_time_sync': strict == '1',
              'split_bytes': split_bytes,
              'environment': {k: os.environ.get(k) for k in ('ROS_DISTRO', 'ROS_DOMAIN_ID', 'ROBOT_ID', 'RMW_IMPLEMENTATION', 'ROS_LOCALHOST_ONLY', 'ROS_DISCOVERY_SERVER')},
              'chrony_version': command(['chronyc', '-v']), 'mcap_plugin': plugin,
              'mcap_backend': backend, 'recorder_help': help_result,
              'script_sha256': hashlib.sha256(script.read_bytes()).hexdigest(),
              'meaning': 'Positive system_correction_ms means the host clock is behind NTP. '
                         'estimated_utc_error_bound_ms is relative to the ultimate time reference. '
                         'Sensor header timestamps can use a separate clock.'}
    print('ROBOT_ID={} ROS_DOMAIN_ID={} ROS_DISTRO={}'.format(robot, domain, os.environ.get('ROS_DISTRO', '?')))
    print('Destination: {} | free {:.1f} GiB'.format(dest, disk['free_bytes'] / 1024**3))
    if robot == 'Go2':
        # Livox의 header.stamp는 호스트와 다른 시계를 쓸 수 있다. 확인한 장치 설정만 환경 변수로 표시한다.
        mode = os.environ.get('LIVOX_TIMESTAMP_MODE', '').strip()
        report['livox_timestamp'] = {'mode': mode or 'unknown', 'provenance': 'operator' if mode else 'unverified'}
    layout = 'one .mcap file per recording' if split_bytes == 0 else 'split at {} bytes'.format(split_bytes)
    print('Bag layout: {} | LZ4/Fast, 4 MiB chunks ({})'.format(layout, backend['mode']))
    print('Experiment run: ' + (context['experiment_run_id'] or '(not supplied)'))
    print('Expected NTP server: {} | selected: {}'.format(context['expected_ntp_server'] or 'unspecified',
                                                         sample['clock_metrics']['selected_source'] or 'unknown'))
    bound = sample['clock_metrics']['estimated_utc_error_bound_ms']
    if bound is not None:
        print('Estimated host UTC error bound: {:.3f} ms'.format(bound))
    if sample['time_issues']:
        print('WARNING: ' + '; '.join(sample['time_issues']))
    if graph['missing_optional']:
        print('WARNING: requested topics with no publisher: ' + ', '.join(graph['missing_optional']))
    if 'motion_sample_error' in graph:
        print('WARNING | Motion topic sample failed | ' + graph['motion_sample_error'])
    if 'motion_samples' in graph:
        print('TF / odometry / pose | {} s receive window'.format(MOTION_SAMPLE_SECONDS))
        if not graph['motion_samples']:
            print('  No motion publisher discovered for sampling.')
        for topic, item in graph['motion_samples'].items():
            publishers = ', '.join(sorted({p['node'] for p in graph['topics'][topic]}))
            selection = 'selected' if topic in topics else 'discovery only'
            if 'error' in item:
                observation = 'probe error=' + item['error']
            else:
                frames = ', '.join(' -> '.join(f or '(empty)' for f in frame) for frame in item['frames'])
                observation = 'received={} | frames={}'.format(item['received'], frames or '(none observed)')
            print('  {} [{}] | publishers={} | {}'.format(topic, selection, publishers, observation))
    unknown_time = [name for name, value in graph['use_sim_time'].items() if value.get('state') != 'read']
    if unknown_time:
        print('WARNING: use_sim_time could not be read; verify sensor clock settings: ' + ', '.join(unknown_time))
    return dest, report


def append_sample(path, sample):
    with Path(path).open('a', encoding='utf-8') as stream:
        stream.write(json.dumps(sample, ensure_ascii=False) + '\n')
        stream.flush()


def reset_signals():
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    signal.signal(signal.SIGTERM, signal.SIG_DFL)


def recording_succeeded(result, recorder_log):
    if (not result.get('bag_verification') or result.get('verification_error')
            or not result.get('metadata_exists') or not result.get('diagnostics_in_bag')
            or result.get('diagnostic_errors') != []):
        return False
    if result['recorder_exit_code'] == 0:
        return True
    # Foxy ros2cli returns SIGINT (positive 2) when it catches KeyboardInterrupt.
    if result['recorder_exit_code'] != signal.SIGINT or not result.get('stop_requested'):
        return False
    if 'stop_sigint_sent' in result:
        return result['stop_sigint_sent'] is True
    # Older reports lack the send flag. Require the recorder's final SIGINT acknowledgement.
    try:
        with recorder_log.open('rb') as stream:
            stream.seek(max(0, os.fstat(stream.fileno()).st_size - 4096))
            return stream.read().rstrip().endswith(b'[rclcpp]: signal_handler(signal_value=2)')
    except OSError:
        return False


def supervise(run_path):
    run_path = Path(run_path)
    run = read_json(run_path / 'run.json')
    output = Path(run['output'])
    diagnostic = run_path
    sample_path = run_path / 'time-sync.jsonl'
    previous = run['time_before']
    stop_requested = False
    sent_stop = False
    errors = []
    time_issues = []
    time_summary = {'samples': 0, 'warning_samples': 0, 'selected_sources': [],
                    'max_estimated_utc_error_bound_ms': None}
    child = None
    context = {key: run.get(key, '') for key in ('experiment_run_id', 'expected_ntp_server')}

    def request_stop(signum, frame):
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGHUP, signal.SIG_IGN)

    def log_time(sample):
        append_sample(sample_path, sample)
        metrics, issues = sample['clock_metrics'], sample['time_issues']
        time_summary['samples'] += 1
        if issues:
            time_summary['warning_samples'] += 1
            time_issues.append({'phase': sample['phase'], 'epoch_ns': sample['epoch_ns'], 'issues': issues})
        source = metrics['selected_source']
        if source and source not in time_summary['selected_sources']:
            time_summary['selected_sources'].append(source)
        bound = metrics['estimated_utc_error_bound_ms']
        maximum = time_summary['max_estimated_utc_error_bound_ms']
        if bound is not None and (maximum is None or bound > maximum):
            time_summary['max_estimated_utc_error_bound_ms'] = bound
        save(run_path / 'time-latest.json', {'epoch_ns': sample['epoch_ns'], 'clock_metrics': metrics,
                                            'time_issues': issues, 'warning_samples': time_summary['warning_samples']})

    def move_diagnostics():
        nonlocal diagnostic, sample_path
        if diagnostic == run_path and output.is_dir():
            # rosbag2가 출력 폴더를 만든 뒤 주행 당시 설정과 시간 로그를 _experiment에 모아 bag과 함께 옮길 수 있게 한다.
            target = output / '_experiment'
            target.mkdir(exist_ok=True)
            for name in ('run.json', 'preflight.json', 'mcap.yaml', 'qos.yaml', 'recorder_script.sh', 'time-sync.jsonl'):
                shutil.copyfile(run_path / name, target / name)
            diagnostic, sample_path = target, target / 'time-sync.jsonl'

    try:
        log_time(previous)
        with (run_path / 'recorder.log').open('ab', buffering=0) as log:
            child = subprocess.Popen(run['command'], stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                                     start_new_session=True, preexec_fn=reset_signals, close_fds=True,
                                     env={**os.environ, **run.get('recorder_env', {})})
            save(run_path / 'recorder-process.json', process_identity(child.pid))
            next_sample = time.monotonic()
            started = time.monotonic()
            while child.poll() is None:
                if stop_requested and not sent_stop:
                    # SIGINT로 마지막 압축 청크와 인덱스를 마무리한 뒤 아래에서 metadata와 실제 파일을 대조한다.
                    os.killpg(child.pid, signal.SIGINT)
                    sent_stop = True
                try:
                    move_diagnostics()
                    if diagnostic != run_path and time.monotonic() - started >= 2:
                        (run_path / 'ready').touch(exist_ok=True)
                    if time.monotonic() >= next_sample:
                        # 별도 감독 프로세스가 약 10초마다 호스트 시계를 조회한다. 원문은 time-sync.jsonl, 요약은 result.json에 남는다.
                        next_sample = time.monotonic() + 10
                        sample = time_sample('recording', run['robot_id'], run['ros_domain_id'], previous, context=context)
                        log_time(sample)
                        previous = sample
                except Exception as error:
                    # Keep sensor recording alive; make diagnostics failure visible in status/result.
                    errors.append(str(error))
                    save(run_path / 'diagnostic-errors.json', errors)
                    next_sample = time.monotonic() + 10
                time.sleep(0.2)
    except Exception as error:
        errors.append(str(error))
    finally:
        if child is not None and child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            # Never SIGKILL a recorder that is finalizing. stop reports a timeout if needed.
            child.wait()
        recorder_code = child.returncode if child else None
        try:
            move_diagnostics()
            final = time_sample('after-stop' if stop_requested else 'after-exit', run['robot_id'], run['ros_domain_id'], previous, extended=True, context=context)
            log_time(final)
            shutil.copyfile(run_path / 'recorder.log', diagnostic / 'recorder.log') if diagnostic != run_path else None
        except Exception as error:
            errors.append(str(error))
        metadata_exists = (output / 'metadata.yaml').is_file()
        bag_check = None
        verification_error = None
        try:
            bag_check = verify_bag(output, run)
        except Exception as error:
            verification_error = str(error)
        result = {'recorder_exit_code': recorder_code, 'stop_requested': stop_requested, 'stop_sigint_sent': sent_stop,
                  'metadata_exists': metadata_exists, 'diagnostics_in_bag': diagnostic != run_path,
                  'bag_verification': bag_check, 'verification_error': verification_error,
                  'diagnostic_errors': errors, 'time_status_issues': time_issues, 'time_summary': time_summary,
                  'finished_epoch_ns': time.time_ns(), 'output': str(output)}
        result['success'] = recording_succeeded(result, run_path / 'recorder.log')
        try:
            if diagnostic != run_path:
                save(diagnostic / 'result.json', result)
                flushed = command(['sync', '-f', str(output)], timeout=60)
                if flushed['exit_code'] != 0:
                    result['success'] = False
                    result['diagnostic_errors'].append('sync -f failed: ' + json.dumps(flushed))
                    save(diagnostic / 'result.json', result)
        except Exception as error:
            result['success'] = False
            result['diagnostic_errors'].append(str(error))
        save(run_path / 'result.json', result)
    return 0 if result['success'] else 1


def legacy_active(state):
    try:
        pid, ticks = (state / 'pid').read_text().split()
        identity = {'pid': int(pid), 'ticks': ticks}
        if not alive(identity):
            return None
        argv = Path('/proc/{}/cmdline'.format(pid)).read_bytes().split(b'\0')
        output = (state / 'output').read_text().strip().encode()
        if b'bag' not in argv or b'record' not in argv or output not in argv:
            return None
        return identity
    except (OSError, ValueError):
        return None


def control(script, robot, domain, disk_uuid, split_bytes, args):
    if not args or args[0] not in ('check', 'start', 'status', 'stop', 'verify'):
        raise RuntimeError('Usage: bash {} {{check [topics...]|start [topics...]|status|stop|verify BAG_DIR}}'.format(script.name))
    action = args[0]
    if action == 'verify':
        if len(args) != 2:
            raise ValueError('Usage: bash {} verify BAG_DIR'.format(script.name))
        output = Path(args[1]).expanduser().resolve()
        run_file = output / '_experiment/run.json'
        run = read_json(run_file) if run_file.is_file() else {}
        print(json.dumps(verify_bag(output, run), indent=2))
        return 0
    state = Path.home() / '.local/state' / (robot.lower() + '-bag')
    state.mkdir(parents=True, exist_ok=True)
    with (state / 'control.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        legacy = legacy_active(state)
        if legacy:
            if action != 'stop':
                raise RuntimeError('An old recorder is active (PID {}). Run this script stop before starting the new version.'.format(legacy['pid']))
            os.kill(legacy['pid'], signal.SIGINT)
            deadline = time.monotonic() + 60
            while alive(legacy) and time.monotonic() < deadline:
                time.sleep(0.5)
            if alive(legacy):
                raise RuntimeError('Old recorder is still finishing; do not unplug the disk')
            output = Path((state / 'output').read_text().strip())
            if not (output / 'metadata.yaml').is_file():
                raise RuntimeError('Old recorder exited without metadata.yaml')
            flushed = command(['sync', '-f', str(output)], timeout=60)
            if flushed['exit_code'] != 0:
                raise RuntimeError('Old recorder stopped but sync -f failed')
            print('Stopped old recorder: ' + str(output))
            return 0
        current = read_json(state / 'current.json') if (state / 'current.json').exists() else None
        running = bool(current and alive(current['supervisor']))
        if current and not running:
            run_path = Path(current['run_path'])
            child_file = run_path / 'recorder-process.json'
            orphan = read_json(child_file) if child_file.exists() else None
            if alive(orphan):
                if action != 'stop':
                    raise RuntimeError('Recorder is still active but its supervisor ended. Run stop; do not start a second recorder.')
                if os.getpgid(orphan['pid']) != orphan['pid']:
                    raise RuntimeError('Recorder process group changed; inspect ' + str(run_path))
                os.killpg(orphan['pid'], signal.SIGINT)
                deadline = time.monotonic() + 90
                while alive(orphan) and time.monotonic() < deadline:
                    time.sleep(.5)
                if alive(orphan):
                    raise RuntimeError('Recovered recorder is still finishing; retry stop')
                output = Path(current['output'])
                diagnostic = output / '_experiment'
                diagnostic.mkdir(exist_ok=True)
                context = {key: current.get(key, '') for key in ('experiment_run_id', 'expected_ntp_server')}
                append_sample(diagnostic / 'time-sync.jsonl', time_sample('after-recovery-stop', robot, domain, extended=True, context=context))
                shutil.copyfile(run_path / 'recorder.log', diagnostic / 'recorder.log')
                result = {'success': False, 'recorder_exit_code': None, 'stop_requested': True,
                          'metadata_exists': (output / 'metadata.yaml').is_file(), 'diagnostics_in_bag': True,
                          'diagnostic_errors': ['Supervisor ended unexpectedly; periodic time logs may be incomplete'],
                          'time_status_issues': [], 'finished_epoch_ns': time.time_ns(), 'output': str(output)}
                save(diagnostic / 'result.json', result)
                save(run_path / 'result.json', result)
                command(['sync', '-f', str(output)], timeout=60)
                raise RuntimeError('Recovered recorder has stopped. Inspect metadata and incomplete time logs: ' + str(output))
        if action == 'start' and running:
            print('Already recording. Bag: ' + current['output'])
            return 0
        if action in ('check', 'start'):
            topics = list(dict.fromkeys(args[1:] or DEFAULT_TOPICS[robot]))
            if any(not re.fullmatch(r'/[A-Za-z_][A-Za-z0-9_/]*', t) or '//' in t or t.endswith('/') for t in topics):
                raise RuntimeError('Use explicit absolute topic names; command-line flags are not topic names')
            try:
                dest, report = preflight(robot, domain, disk_uuid, split_bytes, topics, script,
                                         sample_motion=(action == 'check'))
            except Exception as error:
                save(state / 'last-check.json', {'robot_id': robot, 'ros_domain_id': domain,
                     'epoch_ns': time.time_ns(), 'preflight_error': str(error),
                     'ros_distro': os.environ.get('ROS_DISTRO')})
                raise
            save(state / 'last-check.json', report)
            issues = ['required topic missing: ' + t for t in report['graph']['missing_required']]
            if 'error' in report['graph']:
                issues.append('DDS discovery failed: ' + report['graph']['error'])
            if report['require_time_sync']:
                issues.extend(report['time_preflight_issues'])
            issues += ['use_sim_time=true on sensor publisher: ' + name for name in report['graph']['simulation_clock_publishers']]
            if issues:
                raise RuntimeError('; '.join(issues) + '\nDetails: ' + str(state / 'last-check.json'))
            if action == 'check':
                print('Preflight passed. After recording, use stop or verify to see the stored message counts.')
                print('Report: ' + str(state / 'last-check.json'))
                return 0
            stamp = time.strftime('%Y%m%d_%H%M%S', time.gmtime(time.time() + 9 * 3600))
            stem = robot.lower() + '_' + stamp + '_' + uuid.uuid4().hex[:8]
            output = dest / stem
            run_path = state / stem
            run_path.mkdir()
            save(run_path / 'preflight.json', report)
            (run_path / 'mcap.yaml').write_text(MCAP_YAML, encoding='utf-8')
            (run_path / 'qos.yaml').write_text(QOS_YAML, encoding='utf-8')
            shutil.copyfile(script, run_path / 'recorder_script.sh')
            record_command = ['ros2', 'bag', 'record', '-s', 'mcap', '-o', str(output),
                              '--max-bag-size', str(split_bytes),
                              '--qos-profile-overrides-path', str(run_path / 'qos.yaml')]
            config_path = str(run_path / 'mcap.yaml')
            recorder_env = {}
            if report['mcap_backend']['mode'] == 'foxy-overlay':
                recorder_env['GO2_FOXY_MCAP_CONFIG'] = config_path
            else:
                record_command += ['--storage-config-file', config_path]
            record_command += topics
            run = {**report, 'command': record_command, 'recorder_env': recorder_env,
                   'output': str(output), 'run_id': stem}
            save(run_path / 'run.json', run)
            # Detached supervisor owns the recorder and diagnostics; no dependency on SSH lifetime.
            with (run_path / 'supervisor.log').open('ab', buffering=0) as log:
                supervisor = subprocess.Popen(['bash', str(run_path / 'recorder_script.sh'), '__run', str(run_path)],
                                              stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                                              start_new_session=True, close_fds=True)
            current = {'supervisor': process_identity(supervisor.pid), 'run_path': str(run_path),
                       'output': str(output), 'robot_id': robot, 'ros_domain_id': domain,
                       'experiment_run_id': report['experiment_run_id'], 'expected_ntp_server': report['expected_ntp_server']}
            save(state / 'current.json', current)
            deadline = time.monotonic() + 20
            while alive(current['supervisor']) and not (run_path / 'ready').exists() and time.monotonic() < deadline:
                time.sleep(0.2)
            if not alive(current['supervisor']) or not (run_path / 'ready').exists():
                if alive(current['supervisor']):
                    os.kill(current['supervisor']['pid'], signal.SIGTERM)
                raise RuntimeError('Recorder startup did not complete. Check status and logs: ' + str(run_path))
            print('Recorder running. Use status and verify actual sensor data before moving.')
            print('Bag: ' + str(output))
            print('Time logs: ' + str(output / '_experiment/time-sync.jsonl'))
            print('Recorder log: ' + str(run_path / 'recorder.log'))
            return 0
        if not current:
            print('No recorder session.')
            return 0
        run_path = Path(current['run_path'])
        if action == 'stop' and running:
            os.kill(current['supervisor']['pid'], signal.SIGTERM)
            print('Stopping safely; waiting for MCAP, metadata and final time logs...')
            deadline = time.monotonic() + 90
            while alive(current['supervisor']) and time.monotonic() < deadline:
                time.sleep(0.5)
            if alive(current['supervisor']):
                raise RuntimeError('Still finishing. Check status and retry stop. Do not unplug the disk.')
            running = False
        print(('Recording' if running else 'Not recording') + ' | ROBOT_ID={} ROS_DOMAIN_ID={}'.format(current['robot_id'], current['ros_domain_id']))
        print('Bag: ' + current['output'])
        print('Time logs: ' + str(Path(current['output']) / '_experiment/time-sync.jsonl'))
        if (run_path / 'diagnostic-errors.json').exists():
            print('WARNING: time log errors: ' + str(run_path / 'diagnostic-errors.json'))
        if running and (run_path / 'time-latest.json').exists():
            latest = read_json(run_path / 'time-latest.json')
            print('Latest clock sample: ' + json.dumps(latest))
        if action == 'status' and (run_path / 'recorder.log').exists():
            print('\n'.join((run_path / 'recorder.log').read_text(errors='replace').splitlines()[-10:]))
        if not running:
            if not (run_path / 'result.json').exists():
                raise RuntimeError('Supervisor ended without a completion report. Inspect ' + str(run_path))
            result = read_json(run_path / 'result.json')
            if not result['success']:
                if ('stop_sigint_sent' in result or result.get('recorder_exit_code') != signal.SIGINT
                        or not recording_succeeded(result, run_path / 'recorder.log')):
                    reason = (result.get('verification_error') or result.get('diagnostic_errors')
                              or 'recorder exit code {}'.format(result.get('recorder_exit_code')))
                    raise RuntimeError('Recording/finalization failed: {}. See {}'.format(reason, run_path / 'result.json'))
                result['bag_verification'] = verify_bag(Path(current['output']), read_json(run_path / 'run.json'))
                print('Reverified this earlier recording after a requested SIGINT stop (Foxy exit code 2).')
            if result.get('bag_verification'):
                verified = result['bag_verification']
                print('Verified MCAP files={}, LZ4 chunks={}, messages={}: {}'.format(
                    len(verified['files']), verified['lz4_chunks'], verified['message_count'],
                    json.dumps(verified['topic_counts'])))
                if verified.get('optional_topics_without_messages'):
                    print('Optional topics with 0 messages | ' + ', '.join(verified['optional_topics_without_messages']))
                print('Clock summary: ' + json.dumps(result['time_summary']))
            if result['time_status_issues']:
                print('WARNING: clock diagnostics flagged samples; review _experiment/result.json')
            print('Stopped: ' + current['output'])
        return 0


def main():
    script = Path(sys.argv[1]).resolve()
    robot, domain, disk_uuid, split_bytes = sys.argv[2:6]
    domain, split_bytes = int(domain), int(split_bytes)
    if robot not in DEFAULT_TOPICS or DOMAINS.get(robot) != domain or split_bytes < 0:
        raise RuntimeError('Invalid robot/domain/split configuration')
    args = sys.argv[6:]
    if args and args[0] == '__run':
        return supervise(args[1])
    return control(script, robot, domain, disk_uuid, split_bytes, args)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception as error:
        print('ERROR: ' + str(error), file=sys.stderr)
        sys.exit(1)

RECORDER_PYTHON
