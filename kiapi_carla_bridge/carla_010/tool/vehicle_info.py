"""
Measure the dimensions and steering of a CARLA 0.10.0 vehicle for vehicle parameters.

CARLA 0.10.0 (Chaos) reports all wheel locations as zero and get_wheel_steer_angle() always
returns 0, so the geometry is measured from the bounding box and from driving:

  1. static: bounding box, mass, wheel radius/width, physics max_steer_angle, steering_curve
  2. drive: steady low-speed circles for each --steer value. The turning radius at the rear
     axle is R = v / yaw_rate; the rear axle is the body point without lateral velocity.
     The effective front wheel angle is atan(wheel_base / R) (kinematic bicycle model).

Wheel base and tread cannot be measured this way and default to the real Lincoln MKZ
(2017-2020). The vehicle is spawned at a map spawn point, needs some free space around it
for the circles and is destroyed afterwards. The result is printed in the format of
Autoware's vehicle_info.param.yaml and can be written to a file with --output.

Usage:
  ros2 run kiapi_carla_bridge carla_vehicle_info_010
  ros2 run kiapi_carla_bridge carla_vehicle_info_010 --output mkz_vehicle_info.param.yaml
  ros2 run kiapi_carla_bridge carla_vehicle_info_010 --filter vehicle.mini.cooper --wheel-base 2.495 --wheel-tread 1.485
"""

import argparse
import math
import sys
import threading
import time

import numpy as np

# Wheel radius and width are reported in Unreal units (cm).
CM = 0.01


class Sim:
    """Wall-clock or tick based stepping, depending on the world's synchronous mode."""

    def __init__(self, world):
        self.world = world
        self.sync = world.get_settings().synchronous_mode

    def now(self):
        return self.world.get_snapshot().timestamp.elapsed_seconds

    def step(self):
        if not self.sync:
            time.sleep(0.05)
            return
        try:
            self.world.wait_for_tick(2.0)
        except RuntimeError:
            raise RuntimeError('the world is in synchronous mode but nobody ticks it: start the '
                               'ticking client (e.g. the bridge) or stop it so the world returns to '
                               'asynchronous mode')

    def wait(self, seconds):
        start = self.now()
        while self.now() - start < seconds:
            self.step()


def spawn_vehicle(world, blueprint, spawn_index):
    points = world.get_map().get_spawn_points()
    if not points:
        raise RuntimeError('map has no spawn points')
    for i in range(len(points)):
        vehicle = world.try_spawn_actor(blueprint, points[(spawn_index + i) % len(points)])
        if vehicle is not None:
            return vehicle
    raise RuntimeError('no free spawn point for {}'.format(blueprint.id))


def body_velocity(vehicle):
    """(forward, right) velocity of the actor origin [m/s] and yaw rate [rad/s, + = right turn]."""
    transform = vehicle.get_transform()
    velocity = vehicle.get_velocity()
    yaw = math.radians(transform.rotation.yaw)
    forward = velocity.x * math.cos(yaw) + velocity.y * math.sin(yaw)
    right = -velocity.x * math.sin(yaw) + velocity.y * math.cos(yaw)
    return forward, right, math.radians(vehicle.get_angular_velocity().z)


def drive_circle(carla, sim, vehicle, steer, speed, duration, collisions):
    """Drive a steady circle; return mean (forward, right, yaw_rate) and the yaw rate std."""
    hits = len(collisions)
    samples = []
    start = sim.now()
    while sim.now() - start < duration:
        forward, right, yaw_rate = body_velocity(vehicle)
        throttle = min(0.6, max(0.0, 0.3 + 0.3 * (speed - forward)))
        vehicle.apply_control(carla.VehicleControl(throttle=throttle, steer=steer))
        if sim.now() - start > duration / 2.0:
            samples.append((forward, right, yaw_rate))
        sim.step()
    vehicle.apply_control(carla.VehicleControl(throttle=0.0, steer=0.0, brake=1.0))
    sim.wait(2.0)
    if len(collisions) > hits:
        raise RuntimeError('collision with {} while driving the steer {} circle: use another '
                           '--spawn-index with more free space'.format(collisions[-1], steer))
    samples = np.array(samples)
    forward, right, yaw_rate = samples.mean(axis=0)
    return forward, right, yaw_rate, samples[:, 2].std()


def measure(carla, world, vehicle, args):
    sim = Sim(world)
    sim.wait(2.0)
    physics = vehicle.get_physics_control()
    bb = vehicle.bounding_box
    info = {
        'type_id': vehicle.type_id,
        'mass': physics.mass,
        'steering_curve': sorted({(round(p.x, 3), round(p.y, 3)) for p in physics.steering_curve}),
        'length': 2.0 * bb.extent.x,
        'width': 2.0 * bb.extent.y,
        'height': bb.location.z + bb.extent.z,
        'bb_front': bb.location.x + bb.extent.x,
        'bb_rear': bb.location.x - bb.extent.x,
        'bb_left': bb.location.y - bb.extent.y,
        'bb_right': bb.location.y + bb.extent.y,
        'wheel_radius': physics.wheels[0].wheel_radius * CM,
        'wheel_width': physics.wheels[0].wheel_width * CM,
        'physics_max_steer_deg': max(w.max_steer_angle for w in physics.wheels),
        'wheel_base': args.wheel_base,
        'wheel_tread': args.wheel_tread,
        'circles': [],
    }

    collisions = []
    collision_sensor = None
    if not args.no_drive:
        blueprint = world.get_blueprint_library().find('sensor.other.collision')
        collision_sensor = world.spawn_actor(blueprint, carla.Transform(), attach_to=vehicle)
        lock = threading.Lock()

        def on_collision(event):
            with lock:
                collisions.append(event.other_actor.type_id if event.other_actor else 'unknown')

        collision_sensor.listen(on_collision)
    try:
        for steer in ([] if args.no_drive else args.steer):
            forward, right, yaw_rate, yaw_rate_std = drive_circle(
                carla, sim, vehicle, steer, args.speed, args.duration, collisions)
            if abs(yaw_rate) < 1e-3:
                raise RuntimeError('no yaw rate with steer {}'.format(steer))
            radius = forward / yaw_rate
            info['circles'].append({
                'steer': steer,
                'speed': forward,
                'radius': abs(radius),
                'rear_axle_x': -right / yaw_rate,
                'yaw_rate_std': yaw_rate_std,
                'angle_deg': math.degrees(math.atan(args.wheel_base / abs(radius))),
            })
    finally:
        if collision_sensor is not None:
            collision_sensor.stop()
            collision_sensor.destroy()

    if info['circles']:
        # Lateral slip grows with the steering angle: take the rear axle from the smallest one.
        info['rear_axle_x'] = min(info['circles'], key=lambda c: abs(c['steer']))['rear_axle_x']
    else:
        info['rear_axle_x'] = (info['bb_front'] + info['bb_rear']) / 2.0 - args.wheel_base / 2.0
    front_axle_x = info['rear_axle_x'] + args.wheel_base
    info['front_overhang'] = info['bb_front'] - front_axle_x
    info['rear_overhang'] = info['rear_axle_x'] - info['bb_rear']
    info['left_overhang'] = -args.wheel_tread / 2.0 - info['bb_left']
    info['right_overhang'] = info['bb_right'] - args.wheel_tread / 2.0
    full = [c for c in info['circles'] if abs(c['steer']) >= 0.999]
    info['max_steer'] = full[0] if full else None
    return info


def to_yaml(info):
    rear_axle = 'measured' if info['circles'] else 'assumed centered in the bounding box'
    lines = [
        '# {} (CARLA 0.10.0), measured by carla_vehicle_info_010'.format(info['type_id']),
        '# length {:.3f} m, width {:.3f} m, mass {:.0f} kg'.format(info['length'], info['width'], info['mass']),
        '# wheel_base and wheel_tread: given (--wheel-base, --wheel-tread), not measurable in 0.10.0',
        '# CARLA actor origin -> rear axle: x = {:.3f} m ({}); base_link offset of the ego_vehicle TF'.format(
            info['rear_axle_x'], rear_axle),
        '# physics max_steer_angle {:.1f} deg, steering_curve (speed -> factor, does not match the '
        'measured angles): {}'.format(
            info['physics_max_steer_deg'], info['steering_curve']),
    ]
    for c in info['circles']:
        lines.append('# steer {:.2f} at {:.1f} km/h: turning radius {:.2f} m (rear axle) -> front wheel '
                     '{:.1f} deg'.format(c['steer'], c['speed'] * 3.6, c['radius'], c['angle_deg']))
    lines += [
        '/**:',
        '  ros__parameters:',
        '    wheel_radius: {:.3f}'.format(info['wheel_radius']),
        '    wheel_width: {:.3f}'.format(info['wheel_width']),
        '    wheel_base: {:.3f}'.format(info['wheel_base']),
        '    wheel_tread: {:.3f}'.format(info['wheel_tread']),
        '    front_overhang: {:.3f}'.format(info['front_overhang']),
        '    rear_overhang: {:.3f}'.format(info['rear_overhang']),
        '    left_overhang: {:.3f}'.format(info['left_overhang']),
        '    right_overhang: {:.3f}'.format(info['right_overhang']),
        '    vehicle_height: {:.3f}'.format(info['height']),
    ]
    full = info['max_steer']
    if full is not None:
        lines.append('    max_steer_angle: {:.3f}  # rad, {:.1f} deg at steer 1.0, {:.1f} km/h'.format(
            math.radians(full['angle_deg']), full['angle_deg'], full['speed'] * 3.6))
    else:
        lines.append('    # max_steer_angle: not measured (add 1.0 to --steer)')
    return '\n'.join(lines) + '\n'


def main():
    parser = argparse.ArgumentParser(description='Measure dimensions and steering of a CARLA 0.10.0 vehicle.')
    parser.add_argument('--host', default='192.168.13.7', help='CARLA server IP')
    parser.add_argument('--port', type=int, default=2000, help='CARLA RPC port')
    parser.add_argument('--timeout', type=float, default=10.0, help='CARLA client timeout [s]')
    parser.add_argument('--filter', default='vehicle.lincoln.mkz', help='vehicle blueprint id')
    parser.add_argument('--spawn-index', type=int, default=0, help='first map spawn point to try')
    parser.add_argument('--wheel-base', type=float, default=2.850, help='wheel base [m] (default: Lincoln MKZ)')
    parser.add_argument('--wheel-tread', type=float, default=1.601, help='front tread [m] (default: Lincoln MKZ)')
    parser.add_argument('--steer', type=float, nargs='+', default=[0.5, 1.0],
                        help='steer commands to drive circles with (1.0 gives max_steer_angle)')
    parser.add_argument('--speed', type=float, default=1.5, help='circle speed [m/s]')
    parser.add_argument('--duration', type=float, default=8.0, help='time per circle [s, simulation]')
    parser.add_argument('--no-drive', action='store_true', help='static values only (no turning measurement)')
    parser.add_argument('--output', help='write the Autoware vehicle_info parameters to this file')
    args, _ = parser.parse_known_args()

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

    vehicle = None
    try:
        world = client.get_world()
        blueprints = world.get_blueprint_library().filter(args.filter)
        if not blueprints:
            print("no vehicle blueprint matches '{}'".format(args.filter))
            return 1
        blueprint = blueprints[0]
        blueprint.set_attribute('role_name', 'carla_vehicle_info')
        vehicle = spawn_vehicle(world, blueprint, args.spawn_index)
        print('spawned {} (id {}), measuring...'.format(vehicle.type_id, vehicle.id))
        info = measure(carla, world, vehicle, args)
    except RuntimeError as e:
        print('CARLA error: {}'.format(e))
        return 1
    finally:
        if vehicle is not None:
            vehicle.destroy()

    for c in info['circles']:
        print('steer {:.2f}: {:.2f} m/s, radius {:.2f} m, rear axle x {:.3f} m, yaw rate std {:.4f} rad/s'.format(
            c['steer'], c['speed'], c['radius'], c['rear_axle_x'], c['yaw_rate_std']))
    print()
    text = to_yaml(info)
    sys.stdout.write(text)
    if args.output:
        with open(args.output, 'w') as f:
            f.write(text)
        print('\nwritten to {}'.format(args.output))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
