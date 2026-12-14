"""Staged right-curb crossing on CARLA 1.0 Town10HD."""
from contextlib import ExitStack
import queue
import struct

import carla


class Crossing:
    def __init__(self, world, stack):
        road = world.get_map()
        lane = road.get_waypoint_xodr(20, -2, 6.0)
        if "Town10HD" not in road.name or lane is None or lane.get_right_lane().lane_width < 2.4:
            raise RuntimeError("This scenario needs the Town10HD road 20 curbside shoulder")
        self.origin = lane.transform.location
        self.forward = lane.transform.get_forward_vector()
        self.right = lane.transform.get_right_vector()
        self.half_width = lane.lane_width / 2
        parking_center = self.half_width + lane.get_right_lane().lane_width / 2
        self.cross_x = 28.0
        library = world.get_blueprint_library()

        def spawn(model, along, across, height, yaw_offset=0, owner=stack):
            blueprint = library.find(model)
            if model == "vehicle.tesla.model3":
                blueprint.set_attribute("color", "12,150,158")
            position = self.origin + self.forward * along + self.right * across
            position.z += height
            pose = carla.Transform(position, carla.Rotation(yaw=lane.transform.rotation.yaw + yaw_offset))
            actor = world.spawn_actor(blueprint, pose)
            owner.callback(actor.destroy)
            return actor

        self.car = spawn("vehicle.tesla.model3", 0, 0, 0.5)
        # Town10HD has a parked bus just beyond this crossing in CARLA 1.0.
        van = spawn("vehicle.sprinter.mercedes", self.cross_x - 4.2, parking_center, 0.65)
        van.apply_control(carla.VehicleControl(hand_brake=True))
        self.walker_stack = stack.enter_context(ExitStack())
        self.spawn_walker = lambda: spawn("walker.pedestrian.0050", self.cross_x, parking_center + 1.7,
                                          1.0, -90, self.walker_stack)
        self.start_crossing(0)
        # The point coordinates are in this forward-facing sensor's local frame.
        box = self.car.bounding_box
        self.mount = carla.Location(x=box.location.x + box.extent.x + 0.03, z=0.9)
        blueprint = library.find("sensor.lidar.ray_cast_semantic")
        for key, value in {"channels": "64", "range": "50", "points_per_second": "640000",
                           "rotation_frequency": "10", "upper_fov": "10", "lower_fov": "-25"}.items():
            blueprint.set_attribute(key, value)
        lidar = world.spawn_actor(blueprint, carla.Transform(self.mount), attach_to=self.car)
        stack.callback(lidar.destroy)
        self.scans = queue.Queue()
        lidar.listen(self.scans.put)
        stack.callback(lidar.stop)
        self.first_brake = None

    def start_crossing(self, start_step):
        self.walker_stack.close()
        self.walker = self.spawn_walker()
        self.start_step = start_step
        self.walking = False
        self.moving_before_detection = False
        self.entered = False
        self.cleared = False
        self.first_visible = None

    def lidar_range(self, frame, vehicles=False):
        scan = self.scans.get(timeout=10)
        while scan.frame < frame:
            scan = self.scans.get(timeout=10)
        if scan.frame != frame:
            raise RuntimeError("Lidar and CARLA frame mismatch")
        nearest = 50.0
        forward_hits = corridor_hits = 0
        labels = carla.CityObjectLabel
        tags = {int(labels.Car), int(labels.Truck), int(labels.Bus)} if vehicles else {int(labels.Pedestrians)}
        width = self.car.bounding_box.extent.y + 0.15 if vehicles else self.half_width + 0.75
        nearest_id = None
        for x, y, z, cosine, actor_id, tag in struct.iter_unpack("<ffffII", scan.raw_data):
            if tag not in tags or actor_id == self.car.id or x <= 0:
                continue
            forward_hits += 1
            if abs(y) <= width:
                if x + 0.03 < nearest:
                    nearest = x + 0.03
                    nearest_id = actor_id
                corridor_hits += 1
        return nearest, forward_hits, corridor_hits, nearest_id

    def observe(self, step, frame, bumper):
        center = self.walker.get_location()
        lateral = (center - self.origin).dot(self.right)
        crossing_gap = (center - self.origin).dot(self.forward) - bumper
        if not self.walking and step >= self.start_step and crossing_gap <= 20:
            self.walking = True
        if self.walking:
            self.cleared |= lateral < -self.half_width - 1.75
            self.walker.apply_control(carla.WalkerControl(direction=self.right * -1.0,
                                                           speed=0.0 if self.cleared else 2.7))
        reported, forward_hits, corridor_hits, _ = self.lidar_range(frame)
        if self.first_visible is None and self.walking and forward_hits == 0:
            self.moving_before_detection |= self.walker.get_velocity().length() > 0.1
        self.entered |= abs(lateral) < self.half_width
        detected = corridor_hits > 0
        if detected and self.first_visible is None:
            self.first_visible = step
        return reported, crossing_gap, lateral, detected, forward_hits, corridor_hits
