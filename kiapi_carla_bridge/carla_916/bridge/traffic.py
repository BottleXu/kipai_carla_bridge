"""
NPC traffic (vehicles on Traffic Manager autopilot and AI walkers), replacing generate_traffic.py.
"""

import random

import carla

SpawnActor = carla.command.SpawnActor
SetAutopilot = carla.command.SetAutopilot
FutureActor = carla.command.FutureActor
DestroyActor = carla.command.DestroyActor


class Traffic:

    def __init__(self, client, world, logger, tm_port=8000, seed=-1, owns_tick=True):
        self.client = client
        self.world = world
        self.logger = logger
        self.owns_tick = owns_tick
        self.rng = random.Random(seed if seed >= 0 else None)

        self.tm = client.get_trafficmanager(tm_port)
        self.tm_port = self.tm.get_port()
        self.tm.set_global_distance_to_leading_vehicle(2.5)
        if seed >= 0:
            self.tm.set_random_device_seed(seed)
        if owns_tick:
            self.tm.set_synchronous_mode(True)
        elif world.get_settings().synchronous_mode:
            logger.warn('passive mode: the client that ticks the world must also put the '
                        'Traffic Manager (port {}) in synchronous mode'.format(self.tm_port))

        self.vehicle_ids = []
        self.walker_ids = []
        self.controller_ids = []

    def _tick(self):
        if self.owns_tick:
            self.world.tick()
        else:
            self.world.wait_for_tick()

    def spawn_vehicles(self, number, exclude_location=None):
        if number <= 0:
            return
        blueprints = [bp for bp in self.world.get_blueprint_library().filter('vehicle.*')
                      if int(bp.get_attribute('number_of_wheels')) == 4]
        spawn_points = self.world.get_map().get_spawn_points()
        if exclude_location is not None:
            spawn_points = [sp for sp in spawn_points if sp.location.distance(exclude_location) > 5.0]
        self.rng.shuffle(spawn_points)
        if number > len(spawn_points):
            self.logger.warn('requested {} vehicles, but only {} spawn points are free'.format(
                number, len(spawn_points)))
            number = len(spawn_points)

        batch = []
        for transform in spawn_points[:number]:
            bp = self.rng.choice(blueprints)
            if bp.has_attribute('color'):
                bp.set_attribute('color', self.rng.choice(bp.get_attribute('color').recommended_values))
            bp.set_attribute('role_name', 'autopilot')
            batch.append(SpawnActor(bp, transform).then(SetAutopilot(FutureActor, True, self.tm_port)))

        for response in self.client.apply_batch_sync(batch, self.owns_tick):
            if response.error:
                self.logger.debug('vehicle spawn failed: {}'.format(response.error))
            else:
                self.vehicle_ids.append(response.actor_id)
        self.logger.info('spawned {} NPC vehicles'.format(len(self.vehicle_ids)))

    def spawn_walkers(self, number):
        if number <= 0:
            return
        blueprints = self.world.get_blueprint_library().filter('walker.pedestrian.*')
        controller_bp = self.world.get_blueprint_library().find('controller.ai.walker')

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

        walker_speeds = []
        for response, speed in zip(self.client.apply_batch_sync(batch, self.owns_tick), speeds):
            if response.error:
                self.logger.debug('walker spawn failed: {}'.format(response.error))
            else:
                self.walker_ids.append(response.actor_id)
                walker_speeds.append(speed)

        batch = [SpawnActor(controller_bp, carla.Transform(), walker_id) for walker_id in self.walker_ids]
        controller_speeds = []
        for response, speed in zip(self.client.apply_batch_sync(batch, self.owns_tick), walker_speeds):
            if response.error:
                self.logger.debug('walker controller spawn failed: {}'.format(response.error))
            else:
                self.controller_ids.append(response.actor_id)
                controller_speeds.append(speed)

        # Controllers must exist on the server before they can be started.
        self._tick()

        self.world.set_pedestrians_cross_factor(0.0)
        for controller_id, speed in zip(self.controller_ids, controller_speeds):
            controller = self.world.get_actor(controller_id)
            if controller is None:
                continue
            controller.start()
            controller.go_to_location(self.world.get_random_location_from_navigation())
            controller.set_max_speed(speed)
        self.logger.info('spawned {} NPC walkers'.format(len(self.controller_ids)))

    def release_tm_sync(self):
        if self.owns_tick:
            try:
                self.tm.set_synchronous_mode(False)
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
