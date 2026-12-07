"""
Measure Autoware accel_map.csv and brake_map.csv of a CARLA 0.10.0 vehicle.

Autoware's raw_vehicle_cmd_converter turns the requested acceleration into throttle and brake
pedal values with two tables (pedal x speed -> acceleration [m/s^2]). The autoware_carla_interface
ships tables for CARLA 0.9.x, but the 0.10.0 (Chaos) Lincoln MKZ does not move from standstill
below about throttle 0.25, so Autoware's small start throttle leaves it standing.

The tool spawns its own test vehicle, keeps it in its lane with pure pursuit on the map
waypoints and measures every pedal row:

  accel rows: throttle p from standstill up to the highest speed column (or until the speed
              saturates); the 0 m/s column is the mean acceleration over the first second
  brake rows: brake b from above the highest speed column down to standstill
  row 0:      coasting from above the highest speed column, shared by both tables

A speed column gets the slope of v(t) around the time the speed passes it (+-0.5 s, widened to
+-0.7 m/s around the column speed when the speed changes slowly), taken as the median of 0.25 s
differences so that short gear shift and curve spikes do not dominate. Columns a sweep does
not pass (above the saturation speed of a weak throttle, ...) are measured by driving to the
column speed and holding the pedal for --hold seconds. Finally every column is made strictly
monotonic in the pedal so that the converter can invert it; a dead zone (no start below some
throttle) stays visible as values close to 0.

The bridge and Autoware may keep running: in a synchronous world the tool follows the ticks of
the bridge. On a collision or when the vehicle leaves its lane the run is repeated with a new
vehicle at another spawn point.

Usage:
  ros2 run kiapi_carla_bridge carla_accel_map_010
  ros2 run kiapi_carla_bridge carla_accel_map_010 --output-dir ~/mkz_010_maps
  ros2 run kiapi_carla_bridge carla_accel_map_010 --accel-pedals 0.2 0.3 --brake-pedals 0.3 --speeds 0 2.78 5.56
"""

import argparse
import math
import os
import sys
import threading

import numpy as np

from kiapi_carla_bridge.carla_010.tool.vehicle_info import Sim, spawn_vehicle

# Speed columns of the Autoware sample maps (0 .. 50 km/h in 5 km/h steps) [m/s].
DEFAULT_SPEEDS = [0.0, 1.39, 2.78, 4.17, 5.56, 6.94, 8.33, 9.72, 11.11, 12.5, 13.89]
DEFAULT_PEDALS = [0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8]
# Samples right after a pedal change (engine, gear shift, brake build-up) are not fitted [s].
TRANSIENT = 0.5
# The fit around a speed column uses the samples within WINDOW of the time it is passed and,
# for slow speed changes, those within BAND of its speed but not further than SPAN away.
WINDOW = 0.5
BAND = 0.7
SPAN = 3.0
LAG = 0.25
STOPPED = 0.05
# Minimum acceleration step between pedal rows that keeps the tables invertible [m/s^2].
MIN_STEP = 0.01


class RunAborted(RuntimeError):
    """The test vehicle collided, left its lane or got stuck; the run is repeated."""


class Driver:
    """Test vehicle that follows its lane while the longitudinal pedals are given."""

    def __init__(self, carla, world, blueprint, args):
        self.carla = carla
        self.world = world
        self.map = world.get_map()
        self.sim = Sim(world)
        self.blueprint = blueprint
        self.args = args
        self.spawn_index = args.spawn_index
        self.vehicle = None
        self.sensor = None
        self.collisions = []
        self._lock = threading.Lock()

    def spawn(self):
        self.destroy()
        self.vehicle = spawn_vehicle(self.world, self.blueprint, self.spawn_index)
        blueprint = self.world.get_blueprint_library().find('sensor.other.collision')
        self.sensor = self.world.spawn_actor(blueprint, self.carla.Transform(), attach_to=self.vehicle)
        self.sensor.listen(self._on_collision)
        # The location is (0, 0) until the first tick after spawning.
        self.sim.wait(1.0)
        location = self.vehicle.get_location()
        print('spawned {} (id {}) at ({:.1f}, {:.1f})'.format(
            self.vehicle.type_id, self.vehicle.id, location.x, location.y))

    def respawn(self):
        self.spawn_index += 13
        self.spawn()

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
        """(frame, time, forward speed, transform) from one snapshot, None before the vehicle shows up."""
        snapshot = self.world.get_snapshot()
        actor = snapshot.find(self.vehicle.id)
        if actor is None:
            return None
        transform = actor.get_transform()
        velocity = actor.get_velocity()
        yaw = math.radians(transform.rotation.yaw)
        forward = velocity.x * math.cos(yaw) + velocity.y * math.sin(yaw)
        return snapshot.frame, snapshot.timestamp.elapsed_seconds, forward, transform

    def speed(self):
        state = None
        while state is None:
            state = self.state()
            if state is None:
                self.sim.step()
        return state[2]

    def steer(self, transform, speed):
        """Pure pursuit from the rear axle to a lane center point ahead, as a 0.10.0 steer command."""
        yaw = math.radians(transform.rotation.yaw)
        fx, fy = math.cos(yaw), math.sin(yaw)
        waypoint = self.map.get_waypoint(transform.location)
        offset = transform.location.distance(waypoint.transform.location)
        if offset > self.args.max_lane_offset:
            raise RunAborted('left its lane ({:.1f} m off the center)'.format(offset))
        target = self._ahead(waypoint, max(5.0, 0.8 * speed + 3.0), transform.rotation.yaw)
        dx = target.x - (transform.location.x + self.args.rear_axle_x * fx)
        dy = target.y - (transform.location.y + self.args.rear_axle_x * fy)
        longitudinal = dx * fx + dy * fy
        lateral = -dx * fy + dy * fx  # CARLA is left-handed: + = right
        alpha = math.atan2(lateral, longitudinal)
        delta = math.atan(2.0 * self.args.wheel_base * math.sin(alpha) / max(math.hypot(dx, dy), 1.0))
        # 0.10.0 steering follows the square of the command: delta = full_steer * steer^2.
        ratio = min(1.0, abs(math.degrees(delta)) / self.args.full_steer_deg)
        return math.copysign(math.sqrt(ratio), delta)

    @staticmethod
    def _ahead(waypoint, distance, yaw_deg):
        """Lane center point `distance` ahead, taking the straightest branch at junctions."""
        candidates = waypoint.next(distance)
        if not candidates:
            return waypoint.transform.location

        def turn(wp):
            return abs((wp.transform.rotation.yaw - yaw_deg + 180.0) % 360.0 - 180.0)

        return min(candidates, key=turn).transform.location

    def run(self, pedal, done, max_time):
        """Drive with pedal(t, v) -> (throttle, brake) until done(t, v, samples) or max_time.

        Returns the samples (t, v) of every frame, t counted from the first one.
        """
        hits = len(self.collisions)
        samples = []
        start = None
        last_frame = None
        while True:
            state = self.state()
            if state is not None and state[0] != last_frame:
                frame, now, speed, transform = state
                last_frame = frame
                if start is None:
                    start = now
                t = now - start
                samples.append((t, speed))
                if done(t, speed, samples) or t > max_time:
                    break
                throttle, brake = pedal(t, speed)
                self.vehicle.apply_control(self.carla.VehicleControl(
                    throttle=throttle, brake=brake, steer=self.steer(transform, speed)))
            self.sim.step()
            if len(self.collisions) > hits:
                raise RunAborted('collision with {}'.format(self.collisions[-1]))
        return np.array(samples)

    def stop(self):
        self.run(lambda t, v: (0.0, 1.0), lambda t, v, s: t > 1.0 and abs(v) < STOPPED, 20.0)

    def reach(self, target):
        """Drive to the target speed: P throttle from below, brake from above."""
        above = self.speed() > target

        def pedal(t, v):
            if v < target:
                return min(1.0, 0.3 + 0.3 * (target - v)), 0.0
            return 0.0, 0.3

        def done(t, v, samples):
            return v <= target if above else v >= target

        samples = self.run(pedal, done, self.args.max_run)
        if not done(0.0, samples[-1, 1], samples):
            raise RunAborted('could not reach {:.1f} m/s within {:.0f} s (at {:.2f} m/s)'.format(
                target, self.args.max_run, samples[-1, 1]))


def speed_ago(samples, dt):
    t_now = samples[-1][0]
    for t, v in reversed(samples):
        if t_now - t >= dt:
            return v
    return None


def saturated(samples, dt=3.0, dv=0.05):
    before = speed_ago(samples, dt)
    return before is not None and abs(samples[-1][1] - before) < dv


def slope(t, v):
    """Median of the LAG finite differences: robust against short gear shift and curve spikes."""
    lag = max(1, int(round(LAG / float(np.median(np.diff(t)))))) if len(t) > 1 else 1
    if len(t) - lag < 3:
        return float(np.polyfit(t, v, 1)[0])
    return float(np.median((v[lag:] - v[:-lag]) / (t[lag:] - t[:-lag])))


def crossing_slope(samples, speed):
    """Slope of v(t) around the first time v passes `speed`, None if not passed."""
    t, v = samples[:, 0], samples[:, 1]
    below = v < speed
    for i in range(1, len(t)):
        if below[i] == below[i - 1]:
            continue
        tc = np.interp(speed, sorted([v[i - 1], v[i]]),
                       [t[i - 1], t[i]] if v[i - 1] <= v[i] else [t[i], t[i - 1]])

        def inside(k):
            dt = abs(t[k] - tc)
            return dt <= WINDOW or (dt <= SPAN and abs(v[k] - speed) <= BAND)

        lo, hi = i - 1, i
        while lo > 0 and inside(lo - 1):
            lo -= 1
        while hi < len(t) - 1 and inside(hi + 1):
            hi += 1
        tt, vv = t[lo:hi + 1], v[lo:hi + 1]
        mask = tt >= TRANSIENT
        if mask.sum() < 3:
            return None
        return slope(tt[mask], vv[mask])
    return None


def band_slope(samples, lo, hi):
    t, v = samples[:, 0], samples[:, 1]
    mask = (v >= lo) & (v <= hi) & (t >= TRANSIENT)
    if mask.sum() < 3:
        return None
    return slope(t[mask], v[mask])


def start_accel(samples):
    """Mean acceleration over the first second from standstill."""
    return float(np.interp(1.0, samples[:, 0], samples[:, 1]) - samples[0, 1])


def attempt(driver, what, measure):
    for i in range(driver.args.retries + 1):
        try:
            return measure()
        except RunAborted as e:
            print('  {}: {} (try {}/{}), respawning'.format(what, e, i + 1, driver.args.retries + 1))
            driver.respawn()
    raise RuntimeError('{} failed {} times: use another --spawn-index'.format(what, driver.args.retries + 1))


def accel_sweep(driver, throttle, top):
    driver.stop()
    return driver.run(lambda t, v: (throttle, 0.0),
                      lambda t, v, s: v >= top + 0.5 or (t > 3.0 and saturated(s)),
                      driver.args.max_run)


def decel_sweep(driver, controls, top):
    driver.reach(top + 1.0)
    return driver.run(lambda t, v: controls,
                      lambda t, v, s: v < STOPPED or (t > 3.0 and saturated(s)),
                      driver.args.max_run)


def hold(driver, controls, speed):
    """Acceleration at `speed` from holding the pedals after approaching it from above."""
    driver.reach(speed + 0.5 if speed > 0 else 1.2)
    samples = driver.run(lambda t, v: controls,
                         lambda t, v, s: v < max(STOPPED, speed - 0.5) or v > speed + 1.5,
                         driver.args.hold + TRANSIENT)
    value = band_slope(samples, 0.3, 1.0) if speed == 0 else crossing_slope(samples, speed)
    if value is None:
        value = band_slope(samples, -np.inf, np.inf)
    if value is None:
        raise RunAborted('too few samples holding at {:.2f} m/s'.format(speed))
    return value


def measure_row(driver, kind, pedal, speeds):
    """Acceleration for every speed column with the throttle (kind 'accel') or brake (kind 'brake') pedal."""
    controls = (pedal, 0.0) if kind == 'accel' else (0.0, pedal)
    what = '{} {:.2f}'.format(kind, pedal)
    top = max(speeds)
    values = [None] * len(speeds)
    info = {}
    if kind == 'accel' and pedal > 0:
        samples = attempt(driver, what, lambda: accel_sweep(driver, pedal, top))
        info['saturation'] = None if samples[-1, 1] >= top + 0.5 else max(0.0, float(samples[-1, 1]))
        for j, speed in enumerate(speeds):
            values[j] = start_accel(samples) if speed == 0 else crossing_slope(samples, speed)
    else:
        samples = attempt(driver, what, lambda: decel_sweep(driver, controls, top))
        for j, speed in enumerate(speeds):
            if speed == 0:
                # Coasting at rest does not accelerate.
                values[j] = 0.0 if pedal == 0 else band_slope(samples, 0.3, 1.0)
            else:
                values[j] = crossing_slope(samples, speed)
    held = []
    for j in sorted(range(len(speeds)), key=lambda k: -speeds[k]):
        if values[j] is None and (speeds[j] > 0 or len(speeds) == 1):
            values[j] = attempt(driver, '{} hold {:.2f} m/s'.format(what, speeds[j]),
                                lambda: hold(driver, controls, speeds[j]))
            held.append(speeds[j])
    note = '  (held at {})'.format(', '.join('{:g}'.format(s) for s in sorted(held))) if held else ''
    if values[0] is None:
        # A strong brake stops within the transient below 1 m/s; braking hardly depends on the speed.
        values[0] = values[1]
        note += '  (0 m/s column copied from {:g} m/s)'.format(speeds[1])
    print('{}: {}{}'.format(what, ' '.join('{:+.3f}'.format(a) for a in values), note))
    return values, info


def make_monotonic(rows, step):
    """Each column strictly increasing (step > 0) or decreasing (step < 0) over the pedal rows."""
    out = [list(rows[0])]
    for row in rows[1:]:
        prev = out[-1]
        if step > 0:
            out.append([max(a, p + step) for a, p in zip(row, prev)])
        else:
            out.append([min(a, p + step) for a, p in zip(row, prev)])
    return out


def to_csv(speeds, pedals, rows):
    lines = ['default,' + ','.join('{:g}'.format(s) for s in speeds)]
    for pedal, row in zip(pedals, rows):
        label = '0' if pedal == 0 else '{:.3f}'.format(pedal)
        lines.append(label + ',' + ','.join('{:.3f}'.format(a) for a in row))
    return '\n'.join(lines) + '\n'


def pedal_list(values):
    """Accept '0.1 0.2' and '0.1,0.2'; always contains 0, sorted."""
    pedals = {0.0}
    for value in values:
        pedals.update(float(x) for x in value.split(',') if x)
    if min(pedals) < 0.0 or max(pedals) > 1.0:
        raise ValueError('pedal values must be within 0..1')
    return sorted(pedals)


def speed_list(values):
    speeds = sorted({float(x) for value in values for x in value.split(',') if x})
    if not speeds or speeds[0] < 0.0:
        raise ValueError('speeds must be >= 0')
    return speeds


def measure(driver, args):
    speeds = speed_list(args.speeds)
    accel_pedals = pedal_list(args.accel_pedals)
    brake_pedals = pedal_list(args.brake_pedals)
    coast, _ = measure_row(driver, 'accel', 0.0, speeds)
    accel_raw = [coast]
    saturation = {}
    for pedal in accel_pedals[1:]:
        values, info = measure_row(driver, 'accel', pedal, speeds)
        accel_raw.append(values)
        saturation[pedal] = info['saturation']
    brake_raw = [coast]
    for pedal in brake_pedals[1:]:
        values, _ = measure_row(driver, 'brake', pedal, speeds)
        brake_raw.append(values)
    return {
        'speeds': speeds,
        'accel_pedals': accel_pedals,
        'brake_pedals': brake_pedals,
        'accel_raw': accel_raw,
        'brake_raw': brake_raw,
        'saturation': saturation,
        'accel': make_monotonic(accel_raw, MIN_STEP),
        'brake': make_monotonic(brake_raw, -MIN_STEP),
    }


def summary(result):
    lines = []
    if result['speeds'][0] == 0:
        moving = [p for p, row in zip(result['accel_pedals'], result['accel_raw']) if p > 0 and row[0] > 0.05]
        lines.append('lowest throttle that starts from standstill: {}'.format(
            '{:.2f}'.format(moving[0]) if moving else 'none of the measured ones'))
    for pedal, speed in sorted(result['saturation'].items()):
        lines.append('throttle {:.2f}: {}'.format(
            pedal, 'reaches the highest column' if speed is None else 'saturates at {:.2f} m/s'.format(speed)))
    return '\n'.join(lines)


def main():
    parser = argparse.ArgumentParser(
        description='Measure Autoware accel_map.csv / brake_map.csv of a CARLA 0.10.0 vehicle.')
    parser.add_argument('--host', default='192.168.13.7', help='CARLA server IP')
    parser.add_argument('--port', type=int, default=2000, help='CARLA RPC port')
    parser.add_argument('--timeout', type=float, default=10.0, help='CARLA client timeout [s]')
    parser.add_argument('--filter', default='vehicle.lincoln.mkz', help='vehicle blueprint id')
    parser.add_argument('--spawn-index', type=int, default=100, help='first map spawn point to try')
    parser.add_argument('--speeds', nargs='+', default=[str(s) for s in DEFAULT_SPEEDS],
                        help='speed columns [m/s] (default: Autoware sample maps, 0..13.89)')
    parser.add_argument('--accel-pedals', nargs='+', default=[str(p) for p in DEFAULT_PEDALS],
                        help='throttle rows (0 is always added)')
    parser.add_argument('--brake-pedals', nargs='+', default=[str(p) for p in DEFAULT_PEDALS],
                        help='brake rows (0 is always added)')
    parser.add_argument('--hold', type=float, default=2.5,
                        help='pedal hold time for columns a sweep does not pass [s, simulation]')
    parser.add_argument('--max-run', type=float, default=40.0, help='longest single run [s, simulation]')
    parser.add_argument('--retries', type=int, default=3, help='repeats of a run after a collision')
    parser.add_argument('--wheel-base', type=float, default=2.850, help='wheel base for pure pursuit [m]')
    parser.add_argument('--rear-axle-x', type=float, default=-1.51,
                        help='rear axle x from the actor origin [m] (carla_vehicle_info_010)')
    parser.add_argument('--full-steer-deg', type=float, default=56.0,
                        help='front wheel angle at steer 1.0 [deg], steering ~ steer^2 (carla_vehicle_info_010)')
    parser.add_argument('--max-lane-offset', type=float, default=3.0,
                        help='distance from the lane center that aborts a run [m]')
    parser.add_argument('--output-dir', help='write accel_map.csv and brake_map.csv into this directory')
    args, _ = parser.parse_known_args()
    try:
        speed_list(args.speeds)
        pedal_list(args.accel_pedals)
        pedal_list(args.brake_pedals)
    except ValueError as e:
        print(e)
        return 1

    from kiapi_carla_bridge.carla_010.client_compat import INSTALL_HINT, is_ue5_client
    try:
        import carla  # pylint: disable=import-outside-toplevel
    except ImportError:
        print('carla Python package not found: {}'.format(INSTALL_HINT))
        return 1

    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)
    client_version = client.get_client_version()
    if not is_ue5_client(client_version):
        print('carla client {} cannot talk to a UE5 server (0.10/1.x): {}'.format(
            client_version, INSTALL_HINT))
        return 1

    driver = None
    try:
        world = client.get_world()
        blueprints = world.get_blueprint_library().filter(args.filter)
        if not blueprints:
            print("no vehicle blueprint matches '{}'".format(args.filter))
            return 1
        blueprint = blueprints[0]
        blueprint.set_attribute('role_name', 'carla_accel_map')
        driver = Driver(carla, world, blueprint, args)
        driver.spawn()
        print('measuring (rows: acceleration [m/s^2] per speed column {})...'.format(
            ' '.join('{:g}'.format(s) for s in speed_list(args.speeds))))
        result = measure(driver, args)
    except RuntimeError as e:
        print('CARLA error: {}'.format(e))
        return 1
    except KeyboardInterrupt:
        print('interrupted')
        return 1
    finally:
        if driver is not None:
            try:
                driver.destroy()
            except RuntimeError:
                pass

    accel_csv = to_csv(result['speeds'], result['accel_pedals'], result['accel'])
    brake_csv = to_csv(result['speeds'], result['brake_pedals'], result['brake'])
    print()
    print(summary(result))
    print('\naccel_map.csv')
    sys.stdout.write(accel_csv)
    print('\nbrake_map.csv')
    sys.stdout.write(brake_csv)
    if args.output_dir:
        out = os.path.expanduser(args.output_dir)
        os.makedirs(out, exist_ok=True)
        for name, text in (('accel_map.csv', accel_csv), ('brake_map.csv', brake_csv)):
            with open(os.path.join(out, name), 'w') as f:
                f.write(text)
        print('\nwritten to {}'.format(out))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
