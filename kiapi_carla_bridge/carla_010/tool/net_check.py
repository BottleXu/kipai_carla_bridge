"""
Check the network connection to a (remote) CARLA 0.10.0 server.

  1. route: local interface used to reach the server (wired / wireless)
  2. ping: ICMP round-trip latency and packet loss
  3. tcp: connect latency to the RPC port and the sensor streaming port (port + 1)
  4. rpc: CARLA RPC round-trip latency (needs the carla Python package)
  5. stream (--stream): sensor streaming throughput, measured with a temporary camera,
     and the resulting simulation speed estimate for each bridge config

Usage:
  ros2 run kiapi_carla_bridge carla_net_check_010 --host 192.168.13.7
  ros2 run kiapi_carla_bridge carla_net_check_010 --host 192.168.13.7 --stream
"""

import argparse
import glob
import os
import re
import socket
import statistics
import subprocess
import threading
import time

import yaml


def section(title):
    print('\n== {}'.format(title))


def stats_line(values_ms):
    return 'min {:.2f} / avg {:.2f} / max {:.2f} / stdev {:.2f} ms'.format(
        min(values_ms), statistics.mean(values_ms), max(values_ms),
        statistics.stdev(values_ms) if len(values_ms) > 1 else 0.0)


def check_route(host):
    section('route')
    try:
        out = subprocess.run(['ip', 'route', 'get', host], capture_output=True, text=True, check=True).stdout
    except (OSError, subprocess.CalledProcessError) as e:
        print('  could not determine route: {}'.format(e))
        return
    dev = re.search(r'\bdev (\S+)', out)
    via = re.search(r'\bvia (\S+)', out)
    src = re.search(r'\bsrc (\S+)', out)
    if not dev:
        print('  ' + out.strip())
        return
    dev = dev.group(1)
    wireless = os.path.isdir('/sys/class/net/{}/wireless'.format(dev))
    speed = None
    try:
        with open('/sys/class/net/{}/speed'.format(dev)) as f:
            speed = int(f.read().strip())
    except (OSError, ValueError):
        pass
    print('  interface {} ({}){}'.format(dev, 'wireless' if wireless else 'wired',
                                         ', link {} Mb/s'.format(speed) if speed and speed > 0 else ''))
    print('  local {} -> {}{}'.format(src.group(1) if src else '?', host,
                                       ' via gateway {}'.format(via.group(1)) if via else ' (same subnet)'))
    if wireless:
        print('  note: wireless links usually limit sensor throughput; prefer a wired connection')


def check_ping(host, count):
    section('ping ({} packets)'.format(count))
    try:
        out = subprocess.run(['ping', '-c', str(count), '-i', '0.2', '-W', '2', host],
                             capture_output=True, text=True).stdout
    except OSError as e:
        print('  ping not available: {}'.format(e))
        return
    loss = re.search(r'([\d.]+)% packet loss', out)
    rtt = re.search(r'= ([\d.]+)/([\d.]+)/([\d.]+)/([\d.]+) ms', out)
    if rtt:
        print('  rtt min {} / avg {} / max {} / mdev {} ms'.format(*rtt.groups()))
    if loss:
        print('  packet loss {}%'.format(loss.group(1)))
    if not rtt:
        print('  no reply (ICMP may be blocked by a firewall; TCP checks below are what matters)')


def check_tcp(host, port, count, timeout=2.0):
    times = []
    error = None
    for _ in range(count):
        start = time.perf_counter()
        try:
            with socket.create_connection((host, port), timeout=timeout):
                times.append((time.perf_counter() - start) * 1000.0)
        except OSError as e:
            error = e
            break
    if times:
        print('  port {:5d}: open, connect {}'.format(port, stats_line(times)))
        return True
    print('  port {:5d}: NOT reachable ({})'.format(port, error))
    return False


def check_rpc(carla, host, port, count, timeout):
    section('CARLA RPC ({} calls)'.format(count))
    client = carla.Client(host, port)
    client.set_timeout(timeout)
    start = time.perf_counter()
    server_version = client.get_server_version()
    print('  first call {:.1f} ms'.format((time.perf_counter() - start) * 1000.0))
    client_version = client.get_client_version()
    print('  client {} / server {}{}'.format(client_version, server_version,
                                             '' if client_version == server_version
                                             else '  <-- VERSION MISMATCH'))
    from kiapi_carla_bridge.carla_010.client_compat import is_ue5_client, INSTALL_HINT
    if not is_ue5_client(client_version):
        # A mismatched client aborts the process (std::bad_alloc / bad_array_new_length) on get_world().
        print('\ncarla client {} cannot talk to this server: run {} '
              '(skipping RPC/stream checks)'.format(client_version, INSTALL_HINT))
        return None, None
    world = client.get_world()
    times = []
    for _ in range(count):
        start = time.perf_counter()
        world.get_settings()
        times.append((time.perf_counter() - start) * 1000.0)
    print('  round trip {}'.format(stats_line(times)))
    settings = world.get_settings()
    print('  map {}, synchronous_mode {}, fixed_delta_seconds {}'.format(
        world.get_map().name.split('/')[-1], settings.synchronous_mode, settings.fixed_delta_seconds))
    return client, world


def check_stream(carla, world, seconds, width, height):
    section('sensor streaming ({}x{} camera, {:.0f}s)'.format(width, height, seconds))
    if world.get_settings().synchronous_mode:
        print('  world is in synchronous mode: data only flows while another client ticks.')
        print('  stop the bridge (or other ticking client) for a meaningful measurement.')
    blueprint = world.get_blueprint_library().find('sensor.camera.rgb')
    blueprint.set_attribute('image_size_x', str(width))
    blueprint.set_attribute('image_size_y', str(height))
    blueprint.set_attribute('sensor_tick', '0.0')
    blueprint.set_attribute('role_name', 'carla_net_check')
    spawn_points = world.get_map().get_spawn_points()
    transform = spawn_points[0] if spawn_points else carla.Transform()
    transform.location.z += 2.0

    lock = threading.Lock()
    received = {'bytes': 0, 'images': 0, 'first': None, 'last': None}
    measuring = threading.Event()

    def on_image(image):
        if not measuring.is_set():
            return
        now = time.perf_counter()
        with lock:
            received['bytes'] += len(image.raw_data)
            received['images'] += 1
            received['first'] = received['first'] or now
            received['last'] = now

    camera = world.spawn_actor(blueprint, transform)
    try:
        camera.listen(on_image)
        time.sleep(1.0)
        measuring.set()
        start = time.perf_counter()
        time.sleep(seconds)
        measuring.clear()
        elapsed = time.perf_counter() - start
    finally:
        camera.stop()
        camera.destroy()

    with lock:
        images = received['images']
        total = received['bytes']
    if images == 0:
        print('  no images received: check the streaming port (RPC port + 1) and the server tick')
        return None
    throughput = total / elapsed
    print('  received {} images, {:.1f} MB in {:.1f}s'.format(images, total / 1e6, elapsed))
    print('  throughput {:.2f} MB/s ({:.0f} Mbit/s), {:.1f} images/s'.format(
        throughput / 1e6, throughput * 8 / 1e6, images / elapsed))
    print('  per image {:.0f} ms'.format(elapsed / images * 1000.0))
    return throughput


def config_demand(path):
    """Bytes per simulated second needed by the sensors of a bridge config file."""
    with open(path) as f:
        data = yaml.safe_load(f)
    params = next(iter(data.values()))['ros__parameters']
    dt = float(params.get('fixed_delta_seconds', 0.05))
    sensors = params.get('sensors', {})
    names = params.get('sensor_names') or list(sensors)
    total = 0.0
    for name in names:
        cfg = sensors.get(name, {})
        attrs = cfg.get('attributes', {}) or {}
        sensor_type = cfg.get('type', '')
        rate = 1.0 / max(float(attrs.get('sensor_tick', 0.0)), dt)
        if sensor_type.startswith('sensor.camera'):
            total += int(attrs.get('image_size_x', 800)) * int(attrs.get('image_size_y', 600)) * 4 * rate
        elif sensor_type.startswith('sensor.lidar'):
            total += float(attrs.get('points_per_second', 56000)) * 16
        else:
            total += 200 * rate
    return total, dt


def estimate_configs(throughput, config_paths):
    section('estimated simulation speed per bridge config')
    for path in config_paths:
        try:
            demand, dt = config_demand(path)
        except (OSError, yaml.YAMLError, KeyError, StopIteration, TypeError, ValueError) as e:
            print('  {}: could not read ({})'.format(os.path.basename(path), e))
            continue
        factor = min(1.0, throughput / demand) if demand > 0 else 1.0
        print('  {:20s} needs {:6.2f} MB/sim-s -> ~{:3.0f}% of real time (~{:.1f} ticks/s of {:.0f})'.format(
            os.path.basename(path), demand / 1e6, factor * 100.0, factor / dt, 1.0 / dt))


def default_config_paths():
    try:
        from ament_index_python.packages import get_package_share_directory
        return sorted(glob.glob(os.path.join(get_package_share_directory('kiapi_carla_bridge'),
                                             'config', '010', '*.yaml')))
    except Exception:  # pylint: disable=broad-except
        return []


def main():
    parser = argparse.ArgumentParser(description='Check the network connection to a CARLA server.')
    parser.add_argument('--host', default='192.168.13.7', help='CARLA server IP')
    parser.add_argument('--port', type=int, default=2000, help='CARLA RPC port (streaming uses port+1)')
    parser.add_argument('--count', type=int, default=10, help='number of ping/TCP/RPC samples')
    parser.add_argument('--timeout', type=float, default=10.0, help='CARLA client timeout [s]')
    parser.add_argument('--stream', action='store_true',
                        help='measure sensor streaming throughput (spawns a temporary camera)')
    parser.add_argument('--stream-seconds', type=float, default=5.0)
    parser.add_argument('--image-size', default='400x300',
                        help='camera size for --stream, WxH (smaller images give more samples)')
    parser.add_argument('--config', nargs='*', default=None,
                        help='bridge config files for the speed estimate (default: installed configs)')
    args, _ = parser.parse_known_args()

    print('CARLA network check: {}:{}'.format(args.host, args.port))
    check_route(args.host)
    check_ping(args.host, args.count)

    section('TCP ({} connects per port)'.format(args.count))
    rpc_ok = check_tcp(args.host, args.port, args.count)
    stream_ok = check_tcp(args.host, args.port + 1, args.count)
    if not rpc_ok:
        print('\nRPC port is not reachable: is CarlaUnreal running and the firewall open?')
        return 1
    if not stream_ok:
        print('  sensor data will NOT arrive: open TCP port {} on the server'.format(args.port + 1))

    try:
        import carla  # pylint: disable=import-outside-toplevel
    except ImportError:
        from kiapi_carla_bridge.carla_010.client_compat import INSTALL_HINT
        print('\ncarla Python package not found: {} (skipping RPC/stream checks)'.format(INSTALL_HINT))
        return 0

    try:
        _, world = check_rpc(carla, args.host, args.port, args.count, args.timeout)
        if world is None:
            return 1
        if args.stream:
            width, height = (int(v) for v in args.image_size.lower().split('x'))
            throughput = check_stream(carla, world, args.stream_seconds, width, height)
            if throughput:
                configs = args.config if args.config is not None else default_config_paths()
                if configs:
                    estimate_configs(throughput, configs)
        else:
            print('\n(add --stream to measure sensor throughput)')
    except RuntimeError as e:
        print('\nCARLA error: {}'.format(e))
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
