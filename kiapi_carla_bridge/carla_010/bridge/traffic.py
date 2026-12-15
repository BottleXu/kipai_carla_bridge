"""
NPC traffic (vehicles on Traffic Manager autopilot and AI walkers), replacing generate_traffic.py.

Also used by carla_gui's traffic tab (owns_tick=False) to list, resize, spawn, and tune all
server NPCs with role_name 'autopilot' (including those spawned by the bridge).
"""

import random

import carla

from kiapi_carla_bridge.carla_010.bridge import traffic_params as tc

SpawnActor = carla.command.SpawnActor
SetAutopilot = carla.command.SetAutopilot
FutureActor = carla.command.FutureActor
DestroyActor = carla.command.DestroyActor


class _NullLogger:
    def info(self, *_a, **_k):
        pass

    def warn(self, *_a, **_k):
        pass

    def debug(self, *_a, **_k):
        pass


class Traffic:

    def __init__(self, client, world, logger=None, tm_port=8000, seed=-1, owns_tick=True,
                 ego_role_name='ego_vehicle', connect_tm=True):
        self.client = client
        self.world = world
        self.logger = logger if logger is not None else _NullLogger()
        self.owns_tick = owns_tick
        self.ego_role_name = ego_role_name
        self.rng = random.Random(seed if seed >= 0 else None)
        self._requested_tm_port = tm_port
        self._seed = seed
        # True if get_trafficmanager ran while world was still async → likely TM-Server for this port.
        # CARLA: only the TM-Server should set_synchronous_mode; TM-Clients must not.
        self._tm_created_under_async = False
        self._tm_sync_enabled = False
        self.tm = None
        self.tm_port = tm_port

        self.vehicle_ids = []
        self.walker_ids = []
        self.controller_ids = []

        if connect_tm:
            self.ensure_tm()

    def ensure_tm(self):
        """Attach to Traffic Manager. GUI should call this lazily so the bridge can be TM-Server."""
        if self.tm is not None:
            self.ensure_tm_sync()
            return self.tm
        world_sync = bool(self.world.get_settings().synchronous_mode)
        self.tm = self.client.get_trafficmanager(self._requested_tm_port)
        self.tm_port = self.tm.get_port()
        self._tm_created_under_async = not world_sync
        self.tm.set_global_distance_to_leading_vehicle(tc.DISTANCE_DEFAULT)
        if self._seed >= 0:
            self.tm.set_random_device_seed(self._seed)
        self.ensure_tm_sync()
        return self.tm

    def ensure_tm_sync(self):
        """Keep TM sync aligned with the world when this client is allowed to set it."""
        if self.tm is None:
            return False
        world_sync = bool(self.world.get_settings().synchronous_mode)
        # Ticking client (bridge): always drive TM sync with the world.
        # Passive TM-Server (created before world sync): must enable sync once the bridge syncs the world.
        # Passive TM-Client (created after world sync): must not call set_synchronous_mode.
        should_set = world_sync and (self.owns_tick or self._tm_created_under_async)
        if should_set and not self._tm_sync_enabled:
            self.tm.set_synchronous_mode(True)
            self._tm_sync_enabled = True
            if not self.owns_tick:
                self.logger.warn(
                    'passive TM-Server enabled Traffic Manager sync (port {}); '
                    'only the ticking client should tick the world'.format(self.tm_port))
            return True
        return False

    def _tick(self):
        if self.owns_tick:
            self.world.tick()
        else:
            try:
                self.world.wait_for_tick(2.0)
            except RuntimeError:
                self.logger.warn('wait_for_tick timed out; walker controllers may need a world tick')

    def _ensure_autopilot(self, actor):
        """(Re)register the vehicle with this TM. Needed after passive batch spawn and before TM params."""
        actor.set_autopilot(False, self.tm_port)
        actor.set_autopilot(True, self.tm_port)

    def _transform_from_pose(self, pose):
        return carla.Transform(
            carla.Location(x=pose['x'], y=pose['y'], z=pose['z']),
            carla.Rotation(roll=pose.get('roll', 0.0), pitch=pose.get('pitch', 0.0),
                           yaw=pose.get('yaw', 0.0)))

    def _vehicle_blueprints(self):
        return [bp for bp in self.world.get_blueprint_library().filter('vehicle.*')
                if bp.has_attribute('number_of_wheels') and int(bp.get_attribute('number_of_wheels')) == 4]

    def list_npc_vehicles(self, ego_role_name=None):
        """Vehicles managed as NPC traffic (dicts with id, type_id, role_name, pose, speed_kmh, limit_kmh)."""
        ego = ego_role_name if ego_role_name is not None else self.ego_role_name
        result = []
        for actor in self.world.get_actors().filter('vehicle.*'):
            role = actor.attributes.get('role_name', '')
            if not tc.is_npc_vehicle(role, actor.type_id, ego):
                continue
            tf = actor.get_transform()
            velocity = actor.get_velocity()
            speed = (velocity.x ** 2 + velocity.y ** 2 + velocity.z ** 2) ** 0.5
            limit_kmh = 0.0
            try:
                limit_kmh = float(actor.get_speed_limit())  # CARLA returns km/h
            except RuntimeError:
                pass
            result.append({
                'id': actor.id,
                'type_id': actor.type_id,
                'role_name': role,
                'kind': 'vehicle',
                'pose': {
                    'x': tf.location.x, 'y': tf.location.y, 'z': tf.location.z,
                    'roll': tf.rotation.roll, 'pitch': tf.rotation.pitch, 'yaw': tf.rotation.yaw,
                },
                'speed_kmh': tc.mps_to_kmh(speed),
                'limit_kmh': limit_kmh,
            })
        result.sort(key=lambda item: item['id'])
        return result

    def list_npc_walkers(self):
        """Walker + controller pairs on the server (dicts with id, controller_id, type_id, pose)."""
        walkers = list(self.world.get_actors().filter('walker.pedestrian.*'))
        controllers = {c.parent.id: c for c in self.world.get_actors().filter('controller.ai.walker')
                       if c.parent is not None}
        result = []
        for walker in walkers:
            controller = controllers.get(walker.id)
            tf = walker.get_transform()
            result.append({
                'id': walker.id,
                'controller_id': controller.id if controller is not None else None,
                'type_id': walker.type_id,
                'role_name': walker.attributes.get('role_name', ''),
                'kind': 'walker',
                'pose': {
                    'x': tf.location.x, 'y': tf.location.y, 'z': tf.location.z,
                    'roll': tf.rotation.roll, 'pitch': tf.rotation.pitch, 'yaw': tf.rotation.yaw,
                },
            })
        result.sort(key=lambda item: item['id'])
        return result

    def list_npc(self, ego_role_name=None):
        vehicles = self.list_npc_vehicles(ego_role_name)
        walkers = self.list_npc_walkers()
        return {
            'vehicles': vehicles,
            'walkers': walkers,
            'num_vehicles': len(vehicles),
            'num_walkers': len(walkers),
        }

    def apply_behavior_global(self, settings):
        self.ensure_tm()
        kwargs = tc.behavior_to_tm_kwargs(settings)
        vehicles = self.list_npc_vehicles()
        self.tm.set_global_distance_to_leading_vehicle(kwargs['distance'])
        applied = 0
        for item in vehicles:
            actor = self.world.get_actor(item['id'])
            if actor is not None:
                try:
                    self._apply_behavior_actor(actor, kwargs, register=True)
                    applied += 1
                except Exception as e:
                    self.logger.debug('apply behavior to {} failed: {}'.format(item['id'], e))
        return applied

    def apply_behavior_actor(self, actor_id, settings):
        self.ensure_tm()
        actor = self.world.get_actor(actor_id)
        if actor is None:
            raise RuntimeError('actor {} not found'.format(actor_id))
        kwargs = tc.behavior_to_tm_kwargs(settings)
        self._apply_behavior_actor(actor, kwargs, register=True)

    def _apply_behavior_actor(self, actor, kwargs, register=False):
        self.ensure_tm()
        if register:
            self._ensure_autopilot(actor)
        # Absolute target in km/h (same units as speed_limit in GetVehicleTargetVelocity).
        # set_desired_speed clears any per-vehicle percentage_speed_difference.
        self.tm.set_desired_speed(actor, kwargs['speed_kmh'])
        self.tm.distance_to_leading_vehicle(actor, kwargs['distance'])
        self.tm.auto_lane_change(actor, kwargs['auto_lane_change'])
        self.tm.ignore_lights_percentage(actor, kwargs['ignore_lights'])
        self.tm.ignore_vehicles_percentage(actor, kwargs['ignore_vehicles'])
        self.tm.ignore_walkers_percentage(actor, kwargs['ignore_walkers'])

    def force_lane_change(self, actor_id, left=True):
        self.ensure_tm()
        actor = self.world.get_actor(actor_id)
        if actor is None:
            raise RuntimeError('actor {} not found'.format(actor_id))
        self.tm.force_lane_change(actor, bool(left))

    def set_autopilot(self, actor_id, enabled):
        self.ensure_tm()
        actor = self.world.get_actor(actor_id)
        if actor is None:
            raise RuntimeError('actor {} not found'.format(actor_id))
        actor.set_autopilot(bool(enabled), self.tm_port)

    def spawn_vehicles(self, number, exclude_location=None, behavior=None):
        if number <= 0:
            return []
        self.ensure_tm()
        blueprints = self._vehicle_blueprints()
        if not blueprints:
            self.logger.warn('no 4-wheeled vehicle blueprints on this server, no NPC vehicles spawned')
            return []
        spawn_points = self.world.get_map().get_spawn_points()
        if exclude_location is not None:
            spawn_points = [sp for sp in spawn_points if sp.location.distance(exclude_location) > 5.0]
        occupied = {round(v['pose']['x'], 1) for v in self.list_npc_vehicles()}
        # Prefer empty spawn points (coarse check by x).
        free = [sp for sp in spawn_points if round(sp.location.x, 1) not in occupied]
        if not free:
            free = list(spawn_points)
        self.rng.shuffle(free)
        if number > len(free):
            self.logger.warn('requested {} vehicles, but only {} spawn points are free'.format(
                number, len(free)))
            number = len(free)

        batch = []
        for transform in free[:number]:
            bp = self.rng.choice(blueprints)
            if bp.has_attribute('color'):
                bp.set_attribute('color', self.rng.choice(bp.get_attribute('color').recommended_values))
            bp.set_attribute('role_name', 'autopilot')
            batch.append(SpawnActor(bp, transform).then(SetAutopilot(FutureActor, True, self.tm_port)))

        spawned = []
        for response in self.client.apply_batch_sync(batch, self.owns_tick):
            if response.error:
                self.logger.debug('vehicle spawn failed: {}'.format(response.error))
            else:
                self.vehicle_ids.append(response.actor_id)
                spawned.append(response.actor_id)
        if spawned:
            self.ensure_tm_sync()
            # Passive batch SetAutopilot often does not stick until a tick when owns_tick is False.
            self._tick()
            kwargs = tc.behavior_to_tm_kwargs(behavior) if behavior else None
            if kwargs:
                self.tm.set_global_distance_to_leading_vehicle(kwargs['distance'])
            for actor_id in spawned:
                actor = self.world.get_actor(actor_id)
                if actor is None:
                    continue
                self._ensure_autopilot(actor)
                if kwargs:
                    self._apply_behavior_actor(actor, kwargs)
        self.logger.info('spawned {} NPC vehicles'.format(len(spawned)))
        return spawned

    def spawn_vehicle_at(self, pose, blueprint_id=None, behavior=None, autopilot=True):
        self.ensure_tm()
        library = self.world.get_blueprint_library()
        if blueprint_id:
            matches = library.filter(blueprint_id)
            if not matches:
                raise RuntimeError("'{}'에 맞는 차량 blueprint가 없습니다".format(blueprint_id))
            bp = matches[0]
        else:
            blueprints = self._vehicle_blueprints()
            if not blueprints:
                raise RuntimeError('no 4-wheeled vehicle blueprints on this server')
            bp = self.rng.choice(blueprints)
        if bp.has_attribute('color'):
            bp.set_attribute('color', self.rng.choice(bp.get_attribute('color').recommended_values))
        bp.set_attribute('role_name', 'autopilot')
        actor = self.world.try_spawn_actor(bp, self._transform_from_pose(pose))
        if actor is None:
            raise RuntimeError('{} 스폰 실패 (자리가 막혔거나 이 서버에서 스폰되지 않는 blueprint)'.format(bp.id))
        self.vehicle_ids.append(actor.id)
        self.ensure_tm_sync()
        self._tick()
        if autopilot:
            self._ensure_autopilot(actor)
            if behavior:
                self._apply_behavior_actor(actor, tc.behavior_to_tm_kwargs(behavior))
        self.logger.info('spawned NPC vehicle {} (id {})'.format(actor.type_id, actor.id))
        return actor.id

    def spawn_walkers(self, number):
        if number <= 0:
            return []
        library = self.world.get_blueprint_library()
        blueprints = library.filter('walker.pedestrian.*')
        controllers = library.filter('controller.ai.walker')
        if not blueprints or not controllers:
            self.logger.warn('no walker or walker controller blueprints on this server, no NPC walkers spawned')
            return []
        controller_bp = controllers[0]

        batch = []
        speeds = []
        for _ in range(number):
            location = self.world.get_random_location_from_navigation()
            if location is None:
                continue
            bp = self.rng.choice(blueprints)
            if bp.has_attribute('is_invincible'):
                bp.set_attribute('is_invincible', 'false')
            speed = 1.4
            if bp.has_attribute('speed'):
                values = bp.get_attribute('speed').recommended_values
                if len(values) > 1:
                    speed = float(values[1])
            speeds.append(speed)
            batch.append(SpawnActor(bp, carla.Transform(location)))

        walker_ids = []
        walker_speeds = []
        for response, speed in zip(self.client.apply_batch_sync(batch, self.owns_tick), speeds):
            if response.error:
                self.logger.debug('walker spawn failed: {}'.format(response.error))
            else:
                walker_ids.append(response.actor_id)
                self.walker_ids.append(response.actor_id)
                walker_speeds.append(speed)

        batch = [SpawnActor(controller_bp, carla.Transform(), walker_id) for walker_id in walker_ids]
        started = []
        controller_speeds = []
        for response, speed in zip(self.client.apply_batch_sync(batch, self.owns_tick), walker_speeds):
            if response.error:
                self.logger.debug('walker controller spawn failed: {}'.format(response.error))
            else:
                self.controller_ids.append(response.actor_id)
                started.append(response.actor_id)
                controller_speeds.append(speed)

        # Controllers must exist on the server before they can be started.
        self._tick()

        self.world.set_pedestrians_cross_factor(0.0)
        for controller_id, speed in zip(started, controller_speeds):
            controller = self.world.get_actor(controller_id)
            if controller is None:
                continue
            controller.start()
            dest = self.world.get_random_location_from_navigation()
            if dest is not None:
                controller.go_to_location(dest)
            controller.set_max_speed(speed)
        self.logger.info('spawned {} NPC walkers'.format(len(started)))
        return walker_ids

    def spawn_walker_at(self, pose, blueprint_id=None, dest=None):
        library = self.world.get_blueprint_library()
        if blueprint_id:
            matches = library.filter(blueprint_id)
            if not matches:
                raise RuntimeError("'{}'에 맞는 walker blueprint가 없습니다".format(blueprint_id))
            bp = matches[0]
        else:
            blueprints = library.filter('walker.pedestrian.*')
            if not blueprints:
                raise RuntimeError('no walker blueprints on this server')
            bp = self.rng.choice(blueprints)
        controllers = library.filter('controller.ai.walker')
        if not controllers:
            raise RuntimeError('no walker controller blueprint on this server')
        if bp.has_attribute('is_invincible'):
            bp.set_attribute('is_invincible', 'false')
        speed = 1.4
        if bp.has_attribute('speed'):
            values = bp.get_attribute('speed').recommended_values
            if len(values) > 1:
                speed = float(values[1])

        walker = self.world.try_spawn_actor(bp, self._transform_from_pose(pose))
        if walker is None:
            raise RuntimeError('{} 스폰 실패'.format(bp.id))
        self.walker_ids.append(walker.id)
        controller = self.world.try_spawn_actor(controllers[0], carla.Transform(), walker)
        if controller is None:
            try:
                walker.destroy()
            except RuntimeError:
                pass
            raise RuntimeError('walker controller 스폰 실패')
        self.controller_ids.append(controller.id)
        self._tick()
        controller.start()
        if dest is not None:
            controller.go_to_location(carla.Location(x=dest['x'], y=dest['y'], z=dest.get('z', pose['z'])))
        else:
            location = self.world.get_random_location_from_navigation()
            if location is not None:
                controller.go_to_location(location)
        controller.set_max_speed(speed)
        self.logger.info('spawned NPC walker {} (id {})'.format(walker.type_id, walker.id))
        return walker.id

    def set_vehicle_count(self, number, exclude_location=None, behavior=None, ego_role_name=None):
        current = self.list_npc_vehicles(ego_role_name)
        number = max(0, int(number))
        if number > len(current):
            self.spawn_vehicles(number - len(current), exclude_location, behavior)
        elif number < len(current):
            # Destroy newest first so older bridge-spawned traffic stays when trimming.
            to_remove = [item['id'] for item in reversed(current)][:len(current) - number]
            self.destroy_actors(vehicle_ids=to_remove)
        return self.list_npc(ego_role_name)

    def set_walker_count(self, number):
        current = self.list_npc_walkers()
        number = max(0, int(number))
        if number > len(current):
            self.spawn_walkers(number - len(current))
        elif number < len(current):
            to_remove = list(reversed(current))[:len(current) - number]
            self.destroy_actors(
                walker_ids=[item['id'] for item in to_remove],
                controller_ids=[item['controller_id'] for item in to_remove if item['controller_id']])
        return self.list_npc()

    def set_counts(self, num_vehicles, num_walkers, exclude_location=None, behavior=None,
                   ego_role_name=None):
        self.set_vehicle_count(num_vehicles, exclude_location, behavior, ego_role_name)
        self.set_walker_count(num_walkers)
        return self.list_npc(ego_role_name)

    def destroy_actors(self, vehicle_ids=None, walker_ids=None, controller_ids=None):
        vehicle_ids = list(vehicle_ids or [])
        walker_ids = list(walker_ids or [])
        controller_ids = list(controller_ids or [])
        try:
            for controller_id in controller_ids:
                controller = self.world.get_actor(controller_id)
                if controller is not None:
                    controller.stop()
        except RuntimeError:
            pass
        ids = controller_ids + walker_ids + vehicle_ids
        if ids:
            try:
                self.client.apply_batch([DestroyActor(x) for x in ids])
            except RuntimeError as e:
                self.logger.warn('failed to destroy NPCs: {}'.format(e))
        id_set = set(ids)
        self.vehicle_ids = [x for x in self.vehicle_ids if x not in id_set]
        self.walker_ids = [x for x in self.walker_ids if x not in id_set]
        self.controller_ids = [x for x in self.controller_ids if x not in id_set]

    def clear_all_npcs(self, ego_role_name=None):
        vehicles = self.list_npc_vehicles(ego_role_name)
        walkers = self.list_npc_walkers()
        self.destroy_actors(
            vehicle_ids=[v['id'] for v in vehicles],
            walker_ids=[w['id'] for w in walkers],
            controller_ids=[w['controller_id'] for w in walkers if w['controller_id']])
        self.logger.info('destroyed {} NPC vehicles and {} walkers'.format(
            len(vehicles), len(walkers)))

    def release_tm_sync(self):
        if self.owns_tick and self.tm is not None:
            try:
                self.tm.set_synchronous_mode(False)
                self._tm_sync_enabled = False
            except RuntimeError:
                pass

    def destroy(self):
        try:
            for controller in self.world.get_actors(self.controller_ids):
                controller.stop()
        except RuntimeError:
            pass
        ids = self.controller_ids + self.walker_ids + self.vehicle_ids
        if ids:
            try:
                self.client.apply_batch([DestroyActor(x) for x in ids])
            except RuntimeError as e:
                self.logger.warn('failed to destroy NPCs: {}'.format(e))
        self.logger.info('destroyed {} NPC vehicles and {} walkers'.format(
            len(self.vehicle_ids), len(self.walker_ids)))
        self.controller_ids = []
        self.walker_ids = []
        self.vehicle_ids = []
