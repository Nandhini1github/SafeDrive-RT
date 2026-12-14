"""Two CARLA traffic actors on the street beyond the curbside crossing."""
import queue

import carla


class LeftLaneCrash:
    def __init__(self, world, stack):
        road = world.get_map()
        lane = road.get_waypoint_xodr(21, -2, 20.0)
        left = lane.get_left_lane()
        self.origin = lane.transform.location
        self.forward = lane.transform.get_forward_vector()
        self.right = lane.transform.get_right_vector()
        self.half_lane = lane.lane_width / 2
        library = world.get_blueprint_library()

        def spawn(model, color, position, yaw):
            bp = library.find(model)
            bp.set_attribute("color", color)
            position.z += 0.45
            pose = carla.Transform(position, carla.Rotation(yaw=left.transform.rotation.yaw + yaw))
            actor = world.spawn_actor(bp, pose)
            stack.callback(actor.destroy)
            actor.apply_control(carla.VehicleControl(hand_brake=True))
            return actor

        center = left.transform.location
        self.lead = spawn("vehicle.ue4.audi.tt", "200,50,30", center - self.forward * 18, 0)
        self.rear = spawn("vehicle.tesla.model3", "40,70,150", center - self.forward * 34, 0)
        self.contacts = queue.Queue()
        sensor = world.spawn_actor(library.find("sensor.other.collision"), carla.Transform(), attach_to=self.lead)
        stack.callback(sensor.destroy)
        sensor.listen(self.contacts.put)
        stack.callback(sensor.stop)
        self.started = False
        self.contact_frame = None
        self.speeds = (0.0, 0.0)
        self.speed_history = {}
        self.parked = False
        self.brake_frame = None
        self.verified = False

    def update(self, ego, frame):
        # Actor poses stage traffic and measure outcomes. Only lidar enters the QNX obstacle input.
        self.speeds = (self.lead.get_velocity().length(), self.rear.get_velocity().length())
        if self.contact_frame is None:
            self.speed_history[frame] = self.speeds
        while not self.contacts.empty():
            event = self.contacts.get_nowait()
            if event.other_actor.id == self.rear.id and self.contact_frame is None:
                self.contact_frame = event.frame
                lead, rear = self.speed_history[event.frame - 1]
                if not (lead >= 6 and rear >= lead + 2):
                    raise RuntimeError("Impact did not follow a moving lead car and a faster closing rear car")
                print(f"Frame {event.frame}: contact. Last pre-impact speeds: Audi {lead / 0.44704:.1f} mph, "
                      f"Tesla {rear / 0.44704:.1f} mph.", flush=True)
        if not self.started and (self.origin - ego.get_location()).dot(self.forward) <= 42:
            self.started = True
            for actor in (self.lead, self.rear):
                actor.apply_control(carla.VehicleControl())
        if self.started and self.contact_frame is None:
            self.lead.set_target_velocity(self.forward * 8.0)
            self.rear.set_target_velocity(self.forward * 14.0)
        corners = self.lead.bounding_box.get_world_vertices(self.lead.get_transform())
        intrusion = self.half_lane + max((p - self.origin).dot(self.right) for p in corners)
        if self.contact_frame is not None and not self.parked:
            self.rear.apply_control(carla.VehicleControl(brake=1, hand_brake=True))
            if intrusion < 1.12:
                # Script the struck car's drift after CARLA confirms physical contact.
                self.lead.apply_control(carla.VehicleControl())
                self.lead.set_target_velocity(self.forward * 4.0 + self.right * 2.8)
            else:
                self.lead.apply_control(carla.VehicleControl(brake=1, hand_brake=True))
                self.parked = True
        return intrusion
