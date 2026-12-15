"""
Measure the speed dependence of the steering of a CARLA 0.10.0 vehicle on a circular track.

CARLA 0.10.0 does not report the wheel angle (get_wheel_steer_angle() is always 0) and the low-speed
circles of carla_vehicle_info_010 need more free space the faster they are. This tool uses a ring
road instead (constant-radius test): it fits the ring center from the lane at --spawn-point, then
drives every lane of the ring at every --speeds value on a circle around that center until the yaw
rate is steady, and records the mean steer command s, forward speed v and yaw rate w.

The path radius is R = v / w (rear axle, as carla_vehicle_info_010) and the kinematic wheel angle
atan(wheel_base / R). With the steering model of carla_vehicle_interface (wheel angle =
full * ratio(v) * s^2) each point gives the ratio that makes Autoware's steering_tire_angle drive
the kinematic curvature:

    ratio = atan(wheel_base / R) / (full * s^2)

It lumps the steering reduction of CARLA with speed and the understeer of the vehicle: in steady
state the understeer angle K * v^2 / R scales with 1 / R like the kinematic angle, so lanes of
different radius cannot separate the two. Agreement of the lanes at one speed shows that the ratio
depends on the speed only (small angles, linear range of the tires).

Stop the bridge first: the tool spawns its own vehicle at --spawn-point and laps the ring, so a
parked ego vehicle on it would be hit. If the world is asynchronous the tool ticks it itself with
--fixed-delta (the bridge's fixed_delta_seconds) and restores the settings afterwards.

Usage:
  ros2 run kiapi_carla_bridge carla_steer_map_010 --filter vehicle.kiapi.ioniq5 \
    --wheel-base 3.0 --rear-axle-x -1.484 --full-steer-deg 26 \
    --spawn-point "1264.8,-197.2,7.8,0,0,124.3" --output-dir ~/ioniq5_010_maps/steer_ring
"""

import argparse
import math
import os
import sys
import threading

import numpy as np

KMH = 1.0 / 3.6
# Steady state: speed within SPEED_TOL of the target for --settle seconds, then --record seconds.
SPEED_TOL = 0.3
# Integral action of the lane keeping [rad / (m s)] and its limit [rad].
KI_LATERAL = 0.01
I_LATERAL_MAX = 0.06
# Longitudinal PI [1 / (m/s)], [1 / m] and the speed below which --start-throttle is applied [m/s].
KP_SPEED = 0.3
KI_SPEED = 0.1
START_SPEED = 0.5


class TrackError(RuntimeError):
    """The vehicle left the circle or collided; the remaining speeds of the lane are skipped."""


def parse_transform(carla, text):
    values = [float(x) for x in text.split(',')]
    if len(values) != 6:
        raise ValueError('--spawn-point needs "x,y,z,roll,pitch,yaw"')
    x, y, z, roll, pitch, yaw = values
    return carla.Transform(carla.Location(x=x, y=y, z=z), carla.Rotation(pitch=pitch, yaw=yaw, roll=roll))


def fit_circle(points):
    """Algebraic (Kasa) circle fit: center x, center y, radius."""
    p = np.asarray(points)
    a = np.c_[2.0 * p[:, 0], 2.0 * p[:, 1], np.ones(len(p))]
    b = (p ** 2).sum(axis=1)
    cx, cy, c = np.linalg.lstsq(a, b, rcond=None)[0]
    return cx, cy, math.sqrt(c + cx ** 2 + cy ** 2)


def yaw_diff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def lane_points(waypoint, length, step=2.0):
    """Lane center points ahead, keeping the curvature at branches (stays on the ring)."""
    points = [(waypoint.transform.location.x, waypoint.transform.location.y)]
    current, turn = waypoint, 0.0
    for _ in range(int(length / step)):
        candidates = current.next(step)
        if not candidates:
            break
        nxt = min(candidates, key=lambda wp: abs(yaw_diff(wp.transform.rotation.yaw,
                                                          current.transform.rotation.yaw) - turn))
        turn = yaw_diff(nxt.transform.rotation.yaw, current.transform.rotation.yaw)
        current = nxt
        points.append((current.transform.location.x, current.transform.location.y))
    return points


def ring_lanes(carla, cmap, location):
    """Center of the ring and the driving lanes next to the waypoint at `location`, same direction."""
    base = cmap.get_waypoint(location)
    cx, cy, _ = fit_circle(lane_points(base, 160.0))
    lanes = [base]
    for getter in ('get_left_lane', 'get_right_lane'):
        wp = base
        while True:
            wp = getattr(wp, getter)()
            if wp is None or wp.lane_type != carla.LaneType.Driving or wp.lane_id * base.lane_id <= 0:
                break
            lanes.append(wp)
    out = []
    for wp in lanes:
        d = [math.hypot(x - cx, y - cy) for x, y in lane_points(wp, 40.0)]
        out.append({'waypoint': wp, 'lane_id': wp.lane_id, 'radius': float(np.mean(d)),
                    'spread': float(np.max(d) - np.min(d))})
    return (cx, cy), sorted(out, key=lambda lane: -lane['radius'])


class Ticker:
    """Follows the ticks of another client in a synchronous world, else ticks it itself."""

    def __init__(self, world, fixed_delta):
        self.world = world
        self.original = world.get_settings()
        self.own = not self.original.synchronous_mode
        if self.own:
            settings = world.get_settings()
            settings.synchronous_mode = True
            settings.fixed_delta_seconds = fixed_delta
            world.apply_settings(settings)

    def tick(self):
        if self.own:
            self.world.tick()
            return
        try:
            self.world.wait_for_tick(2.0)
        except RuntimeError:
            raise RuntimeError('the world is in synchronous mode but nobody ticks it: stop the bridge '
                               'completely so the world returns to asynchronous mode')

    def restore(self):
        if self.own:
            self.world.apply_settings(self.original)


class RingDriver:
    """Test vehicle on a circle of the ring: pure pursuit plus integral on the radial error."""

    def __init__(self, carla, world, ticker, blueprint, center, args):
        self.carla = carla
        self.world = world
        self.ticker = ticker
        self.blueprint = blueprint
        self.cx, self.cy = center
        self.args = args
        self.vehicle = None
        self.sensor = None
        self.collisions = []
        self._lock = threading.Lock()
        self.radius = None
        self.i_lateral = 0.0
        self.i_speed = 0.0

    def spawn(self, lane):
        self.destroy()
        transform = lane['waypoint'].transform
        transform.location.z += 0.5
        self.vehicle = self.world.try_spawn_actor(self.blueprint, transform)
        if self.vehicle is None:
            raise RuntimeError('cannot spawn at lane {} ({:.1f}, {:.1f}): occupied?'.format(
                lane['lane_id'], transform.location.x, transform.location.y))
        blueprint = self.world.get_blueprint_library().find('sensor.other.collision')
        self.sensor = self.world.spawn_actor(blueprint, self.carla.Transform(), attach_to=self.vehicle)
        self.sensor.listen(self._on_collision)
        self.radius = lane['radius']
        self.i_lateral = 0.0
        self.i_speed = 0.0
        for _ in range(20):
            self.ticker.tick()

    def destroy(self):
        if self.sensor is not None:
            self.sensor.stop()
            self.sensor.destroy()
            self.sensor = None
        if self.vehicle is not None:
            self.vehicle.destroy()
            self.vehicle = None

    def _on_collision(self, event):
        with self._lock:
            self.collisions.append(event.other_actor.type_id if event.other_actor else 'unknown')

    def state(self):
        snapshot = self.world.get_snapshot()
        actor = snapshot.find(self.vehicle.id)
        transform = actor.get_transform()
        velocity = actor.get_velocity()
        yaw = math.radians(transform.rotation.yaw)
        fx, fy = math.cos(yaw), math.sin(yaw)
        forward = velocity.x * fx + velocity.y * fy
        yaw_rate = math.radians(actor.get_angular_velocity().z)
        rear = (transform.location.x + self.args.rear_axle_x * fx, transform.location.y + self.args.rear_axle_x * fy)
        return snapshot.timestamp.elapsed_seconds, forward, yaw_rate, rear, (fx, fy)

    def control(self, target, dt):
        """One control step; returns (steer, forward speed, yaw rate, radial error of the rear axle)."""
        _, forward, yaw_rate, rear, (fx, fy) = self.state()
        rx, ry = rear[0] - self.cx, rear[1] - self.cy
        dist = math.hypot(rx, ry)
        radial = dist - self.radius
        if abs(radial) > self.args.max_offset:
            raise TrackError('left the circle ({:+.1f} m)'.format(radial))
        if self.collisions:
            raise TrackError('collision with {}'.format(self.collisions[-1]))

        # Pure pursuit to the circle point `ahead` along the driving direction.
        direction = 1.0 if rx * fy - ry * fx > 0.0 else -1.0
        ahead = max(6.0, 0.6 * forward + 4.0)
        theta = math.atan2(ry, rx) + direction * ahead / self.radius
        dx = self.cx + self.radius * math.cos(theta) - rear[0]
        dy = self.cy + self.radius * math.sin(theta) - rear[1]
        alpha = math.atan2(-dx * fy + dy * fx, dx * fx + dy * fy)  # CARLA is left-handed: + = right
        delta = math.atan(2.0 * self.args.wheel_base * math.sin(alpha) / max(math.hypot(dx, dy), 1.0))
        # Integral on the radial error, expressed to the right of the vehicle.
        ox, oy = -rx / dist * radial, -ry / dist * radial
        self.i_lateral = float(np.clip(self.i_lateral + (-ox * fy + oy * fx) * dt,
                                       -I_LATERAL_MAX / KI_LATERAL, I_LATERAL_MAX / KI_LATERAL))
        delta += KI_LATERAL * self.i_lateral
        ratio = min(1.0, abs(delta) / math.radians(self.args.full_steer_deg))
        steer = math.copysign(math.sqrt(ratio), delta)

        # PI on the speed; negative output brakes. Below START_SPEED the throttle is raised to
        # START_THROTTLE, the vehicle may not move from standstill below it (accel_map.csv dead zone).
        error = target - forward
        if abs(error) < 2.0:
            self.i_speed = float(np.clip(self.i_speed + KI_SPEED * error * dt, -0.3, 0.8))
        u = KP_SPEED * error + self.i_speed
        if forward < START_SPEED:
            u = max(u, self.args.start_throttle)
        throttle, brake = float(np.clip(u, 0.0, 1.0)), float(np.clip(-0.5 * u, 0.0, 0.3))
        self.vehicle.apply_control(self.carla.VehicleControl(throttle=throttle, brake=brake, steer=steer))
        self.ticker.tick()
        return steer, forward, yaw_rate, radial

    def measure(self, target):
        """Hold `target` [m/s] until steady; mean (steer, speed, yaw rate, radial) and their std."""
        dt = self.args.fixed_delta
        steady, recorded, elapsed = 0.0, [], 0.0
        while True:
            sample = self.control(target, dt)
            elapsed += dt
            if elapsed > self.args.max_point_time:
                raise TrackError('not steady at {:.1f} km/h within {:.0f} s'.format(
                    target / KMH, self.args.max_point_time))
            if abs(sample[1] - target) > SPEED_TOL and not recorded:
                steady = 0.0
                continue
            steady += dt
            if steady < self.args.settle:
                continue
            recorded.append(sample)
            if len(recorded) * dt >= self.args.record:
                data = np.array(recorded)
                return data.mean(axis=0), data.std(axis=0)


def measure(carla, world, ticker, blueprint, center, lanes, args):
    driver = RingDriver(carla, world, ticker, blueprint, center, args)
    points = []
    try:
        for lane in lanes:
            speeds = [kmh for kmh in args.speeds if (kmh * KMH) ** 2 / lane['radius'] <= args.max_lat_accel]
            if not speeds:
                continue
            print('lane {} (radius {:.1f} m): speeds {} km/h'.format(
                lane['lane_id'], lane['radius'], ' '.join('{:g}'.format(s) for s in speeds)), flush=True)
            driver.spawn(lane)
            for kmh in speeds:
                try:
                    mean, std = driver.measure(kmh * KMH)
                except TrackError as e:
                    print('  {:5.1f} km/h: {}, skipping the faster speeds of this lane'.format(kmh, e), flush=True)
                    break
                steer, speed, yaw_rate, radial = mean
                radius = speed / abs(yaw_rate)
                point = {
                    'lane_id': lane['lane_id'], 'lane_radius': lane['radius'], 'target_kmh': kmh,
                    'speed': speed, 'yaw_rate': yaw_rate, 'radius': radius, 'lat_accel': speed * abs(yaw_rate),
                    'steer': steer, 'steer_std': std[0], 'yaw_rate_std': std[2], 'radial': radial,
                    'kinematic_deg': math.degrees(math.atan(args.wheel_base / radius)),
                }
                point['ratio'] = point['kinematic_deg'] / (args.full_steer_deg * steer ** 2)
                if steer * yaw_rate < 0.0:
                    print('  warning: steer and yaw rate have opposite signs', flush=True)
                points.append(point)
                print('  {:5.1f} km/h: v {:5.2f} m/s, R {:6.2f} m, a_y {:4.2f} m/s^2, steer {:+.4f} (std {:.4f}), '
                      'kinematic {:5.2f} deg, ratio {:.3f}, radial {:+.2f} m'.format(
                          kmh, speed, radius, point['lat_accel'], steer, std[0], point['kinematic_deg'],
                          point['ratio'], radial), flush=True)
    finally:
        driver.destroy()
    return points


def report(points, args):
    speeds, ratios = [], []
    lines = ['target_kmh  mean_kmh  lanes  ratio  min    max    a_y range [m/s^2]']
    for kmh in sorted({p['target_kmh'] for p in points}):
        group = [p for p in points if p['target_kmh'] == kmh]
        values = [p['ratio'] for p in group]
        speeds.append(float(np.mean([p['speed'] for p in group])) / KMH)
        ratios.append(float(np.mean(values)))
        lines.append('{:10g}  {:8.1f}  {:5d}  {:.3f}  {:.3f}  {:.3f}  {:.2f} .. {:.2f}'.format(
            kmh, speeds[-1], len(group), ratios[-1], min(values), max(values),
            min(p['lat_accel'] for p in group), max(p['lat_accel'] for p in group)))
    lines.append('carla_vehicle_interface.param.yaml (max_wheel_angle_deg: {:g}, steer_exponent: 2.0, '
                 'measured mean speeds):'.format(args.full_steer_deg))
    lines.append('  steering_curve_speed_kmh: [{}]'.format(', '.join('{:.1f}'.format(s) for s in speeds)))
    lines.append('  steering_curve_ratio: [{}]'.format(', '.join('{:.3f}'.format(r) for r in ratios)))
    return '\n'.join(lines) + '\n'


def to_csv(points):
    keys = ['lane_id', 'lane_radius', 'target_kmh', 'speed', 'yaw_rate', 'radius', 'lat_accel', 'steer',
            'steer_std', 'yaw_rate_std', 'radial', 'kinematic_deg', 'ratio']
    lines = [','.join(keys)]
    for p in points:
        lines.append(','.join('{:d}'.format(p[k]) if k == 'lane_id' else '{:.4f}'.format(p[k]) for k in keys))
    return '\n'.join(lines) + '\n'


def main():
    parser = argparse.ArgumentParser(description='Measure the speed dependence of the steering on a ring road.')
    parser.add_argument('--host', default='192.168.13.7', help='CARLA server IP')
    parser.add_argument('--port', type=int, default=2000, help='CARLA RPC port')
    parser.add_argument('--timeout', type=float, default=10.0, help='CARLA client timeout [s]')
    parser.add_argument('--filter', default='vehicle.lincoln.mkz', help='vehicle blueprint id')
    parser.add_argument('--spawn-point', required=True, help='"x,y,z,roll,pitch,yaw" on a lane of the ring (CARLA)')
    parser.add_argument('--lanes', type=int, nargs='+', help='lane ids to drive (default: all driving lanes)')
    parser.add_argument('--speeds', type=float, nargs='+', default=[10, 20, 30, 40, 50, 60, 70], help='[km/h]')
    parser.add_argument('--max-lat-accel', type=float, default=6.0,
                        help='skip speeds above this lateral acceleration on a lane [m/s^2]')
    parser.add_argument('--settle', type=float, default=4.0, help='time at the speed before recording [s, sim]')
    parser.add_argument('--record', type=float, default=5.0, help='recording time per point [s, sim]')
    parser.add_argument('--max-point-time', type=float, default=60.0, help='longest time per point [s, sim]')
    parser.add_argument('--max-offset', type=float, default=2.5, help='radial error that aborts a lane [m]')
    parser.add_argument('--start-throttle', type=float, default=0.5,
                        help='least throttle from standstill (above the accel_map.csv dead zone)')
    parser.add_argument('--fixed-delta', type=float, default=0.05,
                        help='tick when the tool ticks the world itself (bridge fixed_delta_seconds) [s]')
    parser.add_argument('--wheel-base', type=float, default=2.850, help='wheel base [m]')
    parser.add_argument('--rear-axle-x', type=float, default=-1.51, help='rear axle x from the actor origin [m]')
    parser.add_argument('--full-steer-deg', type=float, default=56.0,
                        help='low-speed front wheel angle at steer 1.0 [deg] (max_wheel_angle_deg)')
    parser.add_argument('--output-dir', help='write steer_ring.csv and steer_ring.txt into this directory')
    args, _ = parser.parse_known_args()

    from kiapi_carla_bridge.carla_010.client_compat import INSTALL_HINT
    try:
        import carla  # pylint: disable=import-outside-toplevel
    except ImportError:
        print('carla Python package not found: {}'.format(INSTALL_HINT))
        return 1
    try:
        spawn = parse_transform(carla, args.spawn_point)
    except ValueError as e:
        print(e)
        return 1

    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)
    world = client.get_world()
    try:
        # The actor list is empty until this client has received a tick.
        world.wait_for_tick(5.0)
    except RuntimeError:
        print('no tick from the server: if the bridge was killed, the world may be left synchronous')
        return 1
    blueprints = world.get_blueprint_library().filter(args.filter)
    if not blueprints:
        print("no vehicle blueprint matches '{}'".format(args.filter))
        return 1
    blueprint = blueprints[0]
    blueprint.set_attribute('role_name', 'carla_steer_map')

    center, lanes = ring_lanes(carla, world.get_map(), spawn.location)
    max_radius = max(lane['radius'] for lane in lanes)
    print('ring center ({:.1f}, {:.1f})'.format(*center))
    for lane in lanes:
        print('  lane {}: radius {:.1f} m (spread {:.1f} m over 40 m)'.format(lane['lane_id'], lane['radius'], lane['spread']))
    if args.lanes:
        lanes = [lane for lane in lanes if lane['lane_id'] in args.lanes]
    lanes = [lane for lane in lanes if lane['spread'] < 3.0]
    others = [a for a in world.get_actors().filter('vehicle.*')
              if math.hypot(a.get_location().x - center[0], a.get_location().y - center[1]) < max_radius + 10.0]
    if others:
        print('vehicles on the ring: {}; stop the bridge first'.format(
            ', '.join('{} ({})'.format(a.type_id, a.attributes.get('role_name', '')) for a in others)))
        return 1

    ticker = Ticker(world, args.fixed_delta)
    try:
        points = measure(carla, world, ticker, blueprint, center, lanes, args)
    except RuntimeError as e:
        print('CARLA error: {}'.format(e))
        return 1
    except KeyboardInterrupt:
        print('interrupted')
        return 1
    finally:
        ticker.restore()

    if not points:
        print('no points measured')
        return 1
    text = report(points, args)
    print()
    sys.stdout.write(text)
    if args.output_dir:
        out = os.path.expanduser(args.output_dir)
        os.makedirs(out, exist_ok=True)
        with open(os.path.join(out, 'steer_ring.csv'), 'w') as f:
            f.write(to_csv(points))
        with open(os.path.join(out, 'steer_ring.txt'), 'w') as f:
            f.write(text)
        print('\nwritten to {}'.format(out))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
