"""Three-event CARLA demo using raw lidar and QNX brake commands."""
import csv
import math
import queue
from contextlib import ExitStack

import carla
import imageio_ffmpeg
import numpy as np

from lidar_navigation import ScanMotion, clearance, left_turn, local_path, right_turn, split_scan, steering


def audit_target(scan, points, actor, gap):
    """Compare observed returns with a simulator box only for the recorded test."""
    box = actor.bounding_box
    to_box = (np.asarray(carla.Transform(box.location, box.rotation).get_inverse_matrix())
              @ np.asarray(actor.get_transform().get_inverse_matrix())
              @ np.asarray(scan.transform.get_matrix()))
    center = np.linalg.inv(to_box)[:3,3]
    extents = np.array([box.extent.x, box.extent.y, box.extent.z]) + .10
    near = points[np.all(abs(points-center) < np.linalg.norm(extents), axis=1)]
    inside = np.all(abs(near @ to_box[:3,:3].T + to_box[:3,3]) <= extents, axis=1)
    observed = near[inside]
    matched = (abs(observed[:,0]-gap)<.25) & (abs(observed[:,1])<=1.27)
    return len(observed), int(matched.sum())


def resurface_stop_lettering(world):
    # Scene setup on Town10HD. Only cover the letters inside the painted lane.
    center = carla.Location(40.57, 54.09, 0.018)
    hits = world.cast_ray(carla.Location(center.x, center.y, 0.09),
                          carla.Location(center.x, center.y, -0.05))
    if any(hit.label == carla.CityObjectLabel.Terrain and abs(hit.location.z - center.z) < 0.001
           for hit in hits):
        return  # The patch already exists in this map session.
    vertices = [39.24, 52.53, center.z, 41.90, 52.53, center.z,
                41.90, 55.65, center.z, 39.24, 55.65, center.z]
    asphalt = "/Game/Carla/Static/GenericMaterials/Roads/MI_Road_Asphalt_A.MI_Road_Asphalt_A"
    world.spawn_custom_mesh(vertices, [0, 2, 1, 0, 3, 2], asphalt)


def run_drive(folder, live, controller, video_name):
    client=carla.Client("127.0.0.1",29100)
    client.set_timeout(15)
    world=client.get_world()
    if client.get_server_version().split("-")[0] not in ("1.0","1.0.0") or world.get_actors().filter("vehicle.*"):
        raise RuntimeError("Use an empty CARLA 1.0 demo server on port 29100")
    with ExitStack() as stack:
        proc,receive=controller(stack,"carla-mpc-outage")
        weather=world.get_weather()
        world.set_weather(carla.WeatherParameters(cloudiness=10, precipitation=0, wetness=0,
            sun_azimuth_angle=135,sun_altitude_angle=48,fog_density=0))
        stack.callback(world.set_weather,weather)
        old=world.get_settings()
        settings=world.get_settings()
        settings.synchronous_mode=True
        settings.fixed_delta_seconds=.1
        world.apply_settings(settings)
        stack.callback(world.apply_settings,old)
        spectator=world.get_spectator()
        stack.callback(spectator.set_transform,spectator.get_transform())
        names = {"BP_Stop4_2_SM_0", "BP_Stop4_2_SM_1"}
        parts = [obj.id for obj in world.get_environment_objects(carla.CityObjectLabel.Any)
                 if obj.name in names]
        if len(parts) != len(names):
            raise RuntimeError("Could not identify the Town10HD crossing sign and pole")
        resurface_stop_lettering(world)
        world.enable_environment_objects(parts, False)
        stack.callback(world.enable_environment_objects, parts, True)
        library=world.get_blueprint_library()

        def spawn(name,xyz,yaw=0,attrs=None,parent=None,pitch=0):
            bp=library.find(name)
            for k,v in (attrs or {}).items(): bp.set_attribute(k,str(v))
            actor=world.spawn_actor(bp,carla.Transform(carla.Location(*xyz),carla.Rotation(yaw=yaw,pitch=pitch)),attach_to=parent)
            stack.callback(actor.destroy)
            return actor

        def listen(actor):
            q=queue.Queue()
            actor.listen(q.put)
            stack.callback(actor.stop)
            return q

        def sample(q,frame):
            msg=q.get(timeout=15)
            while msg.frame<frame: msg=q.get(timeout=15)
            if msg.frame!=frame: raise RuntimeError("Sensor frame mismatch")
            return msg

        # Fixed actor marks stage the physical set. The navigator receives
        # only point coordinates from the ego lidar, in sensor coordinates.
        car=spawn("vehicle.ue4.ford.mustang",(-22.73,28.12,.5),.16,{"color":"12,150,158"})
        van=spawn("vehicle.sprinter.mercedes",(1.06,31.2,.65))
        walker=spawn("walker.pedestrian.0050",(5.26,32.89,1),-90)
        lead = rear = contact = rear_contact = None
        park=carla.VehicleControl(brake=1,hand_brake=True)
        van.apply_control(park)
        ego_contact=listen(spawn("sensor.other.collision",(0,0,0),parent=car))
        for _ in range(15): world.tick()
        mount_x = car.bounding_box.location.x + car.bounding_box.extent.x + .03
        print(f"Ego: {car.type_id}, lidar mount {mount_x:.2f} m forward", flush=True)
        laser=listen(spawn("sensor.lidar.ray_cast",(mount_x,0,.9),parent=car,attrs=dict(channels=96,range=55,
            points_per_second=960000,rotation_frequency=10,upper_fov=28,lower_fov=-30,
            dropoff_general_rate=0,dropoff_intensity_limit=0,noise_stddev=0)))
        camera=spawn("sensor.camera.rgb",(-7,0,4),pitch=-16,parent=car,attrs=dict(image_size_x=1600,image_size_y=900,fov=74,enable_dlss="false",lens_k=0,lens_kcube=0))
        images=listen(camera)
        if not live:
            client.start_recorder(str(folder/"carla.log"),True)
            stack.callback(client.stop_recorder)
            video=imageio_ffmpeg.write_frames(str(folder/video_name),(1600,900),pix_fmt_in="bgra",fps=10,codec="libx264",quality=8,macro_block_size=1)
            video.send(None);stack.callback(video.close)
            writer=csv.writer(stack.enter_context((folder/"telemetry.csv").open("w",newline="")))
            writer.writerow("step carla_frame speed_m_s gap_m qnx_state qnx_brake lidar_hits phase yaw_deg post_turn_m steer qnx_ipc contact_frame audit_audi_x audit_audi_y audit_ego_x audit_ego_y audit_heading audit_speed_m_s audit_target_returns audit_range_matches traffic_brake after_left_m audit_child_y audit_child_clear audit_crash_cars_present audit_rear_x".split())
        motion=ScanMotion(mount_x)
        walk_step=None
        stage="crossing"
        held=0
        child_stop=False
        impact = None
        child_clear = False
        route=None
        turn_heading=0.
        post_turn=0.
        after_left = 0.
        left_start = None
        audi_rest=None
        child_confirmed = crash_confirmed = blind_child = False
        first_hit=False
        occluded=False
        for step in range(520):
            frame=world.tick()
            scan=sample(laser,frame)
            image=sample(images,frame)
            spectator.set_transform(camera.get_transform())
            points=np.frombuffer(scan.raw_data,np.float32).reshape(-1,4)[:,:3]
            speed=motion.update(points)
            obstacles,height=split_scan(points)
            # The pedestrian and crash actors follow the scenario clock. Their
            # state and contact callbacks are never passed to the ego planner.
            if walk_step is None and motion.position[0]>7:
                walk_step=step
            child_y = walker.get_location().y
            if walk_step is not None and not child_clear:
                # The left driving lane ends at y=22.95; the raised median curb is at y=22.4.
                if child_y <= 22.48:
                    walker.apply_control(carla.WalkerControl())
                    child_clear = True
                    print(f"{step/10:.1f}s: child cleared the left lane at the median curb", flush=True)
                else:
                    walker.apply_control(carla.WalkerControl(direction=carla.Vector3D(y=-1), speed=2.7))

            # Both crash vehicles enter from behind the camera, already moving.
            # The pedestrian's location gates traffic staging only.
            if stage == "approach crash" and child_clear and lead is None:
                lead = spawn("vehicle.ue4.audi.tt", (-11,24.75,.25), .16, {"color":"200,50,30"})
                rear = spawn("vehicle.tesla.model3", (-36,24.70,.25), .16, {"color":"40,70,150"})
                contact = listen(spawn("sensor.other.collision", (0,0,0), parent=lead))
                rear_contact = listen(spawn("sensor.other.collision", (0,0,0), parent=rear))
                print(f"{step/10:.1f}s: both moving cars enter the left lane", flush=True)
            if lead is not None:
                for source in (contact, rear_contact):
                    while not source.empty():
                        event = source.get_nowait()
                        if event.other_actor.id == walker.id:
                            raise RuntimeError("A crash vehicle contacted the pedestrian")
                        if source is contact and event.other_actor.id == rear.id and impact is None:
                            impact = event.frame
                if impact is None:
                    lead.set_target_velocity(carla.Vector3D(x=14))
                    rear.set_target_velocity(carla.Vector3D(x=20))
            if impact is not None:
                rear.apply_control(park)
                if frame-impact<9: lead.set_target_velocity(carla.Vector3D(x=4,y=2.8))
                else: lead.apply_control(park)
            if not ego_contact.empty(): raise RuntimeError(f"Ego collision at step {step}: {ego_contact.get().other_actor.type_id}")
            if stage=="plan right":
                route=right_turn(points,height,motion)
                if route is not None:
                    turn_heading=motion.yaw
                    stage="turn right"
                    print(f"{step/10:.1f}s: right-hand exit measured in lidar",flush=True)
            path=local_path(route,motion) if route is not None else None
            if stage=="plan right" and held>=15:
                raise RuntimeError("No observed right-hand road opening at the crash stop")
            horizon= min(22.,max(5.,speed*1.9+5)) if path is None else max(6.,speed*1.4+3)
            gap,hits=clearance(obstacles,path,horizon,1.27 if path is None else 1.14, mount_x)
            if stage=="crossing":
                if walk_step is not None and step>walk_step+1 and not first_hit and hits==0: occluded=True
                first_hit |= hits>0
            heading=math.degrees(motion.yaw-turn_heading)
            if stage=="turn right" and abs(heading-90)<5 and abs(steering(path))<.2:
                stage="exit street"
            elif stage=="exit street":
                if not 74<heading<110: raise RuntimeError("Lost exit street heading")
                post_turn+=np.linalg.norm(motion.delta)
                if post_turn >= 13:
                    # Plan the left turn from a rolling scan at the unsigned crossing.
                    next_route = left_turn(points, motion)
                    if next_route is not None:
                        route = next_route
                        path = local_path(route, motion)
                        left_start = motion.yaw
                        stage = "turn left"
                    elif post_turn > 16:
                        raise RuntimeError("No lidar lane found for the rolling left turn")
            elif stage == "turn left":
                turned = math.degrees(motion.yaw - left_start)
                if abs(turned + 90) < 5 and abs(steering(path)) < .2:
                    stage = "after left turn"
            elif stage == "after left turn":
                after_left += np.linalg.norm(motion.delta)
                if after_left >= 18 and speed > 2.5 and hits == 0:
                    proc.stdin.write("PAUSE_SENSOR\n");proc.stdin.flush()
                    if receive()!=["SENSOR_PAUSED"]: raise RuntimeError("QNX pause failed")
                    stage="sensor fault"
                    print(f"{step/10:.1f}s: fault injected {after_left:.2f} m after completing the left turn",flush=True)
            proc.stdin.write(f"{step} {speed:.6f} {gap:.6f} {hits}\n");proc.stdin.flush()
            seq,state,brake,mode,solve,ipc=receive()
            brake=float(brake)
            if int(seq)!=step or not 0<=brake<=1: raise RuntimeError("Invalid QNX response")
            if stage=="sensor fault":
                if (state,brake,ipc)!=("FAULT",1.,"timeout"): raise RuntimeError("Unsafe sensor timeout response")
            elif ipc!="reply" or state=="FAULT": raise RuntimeError("Unexpected QNX sensor fault")
            held=held+1 if speed<.05 and brake>0 else 0
            target_actor = walker if stage=="crossing" else lead
            target_returns, matches = audit_target(scan, points, target_actor, gap) if target_actor is not None else (0, 0)
            if stage=="crossing":
                blind_child |= (walk_step is not None and walker.get_velocity().length()>.1
                                and not first_hit and target_returns==0)
                child_confirmed |= (brake>0 and speed>1 and matches>0)
            if stage=="approach crash":
                crash_confirmed |= (impact is not None and brake>0 and speed>1 and matches>0)
            if stage=="crossing" and held>=8: child_stop=True
            if stage=="crossing" and child_stop and child_clear and state=="SAFE":
                if not (occluded and first_hit): raise RuntimeError("Child crossing missing")
                stage="approach crash"
            if stage=="approach crash" and held>=10:
                if impact is None: raise RuntimeError("Unexpected obstacle before crash")
                stage="plan right"
                audi_rest=lead.get_location()  # audit only
            target=9.5 if route is None else (4 if stage in ("turn right","turn left") else 5)
            if path is None:
                steer=float(np.clip(-1.4*motion.yaw-.12*motion.position[1],-.4,.4))
            else: steer=steering(path)
            throttle=min(.8,max(0,.19+(target-speed)*.18)) if brake==0 else 0
            car.apply_control(carla.VehicleControl(throttle=throttle,brake=brake,steer=steer))
            # The recorder and independent outcome checks may observe actors.
            # These readings never become steering, speed or obstacle inputs.
            ap = lead.get_location() if lead is not None else None
            pose = car.get_transform()
            if audi_rest is not None and ap.distance(audi_rest)>.20: raise RuntimeError("Audi left its crash site")
            if not live:
                writer.writerow([step,frame,round(speed,4),round(gap,3),state,brake,hits,stage,round(heading,2),round(post_turn,3),round(steer,3),ipc,impact or "",ap.x if ap else "",ap.y if ap else "",pose.location.x,pose.location.y,pose.rotation.yaw,car.get_velocity().length(),target_returns,matches,0.0,round(after_left,3),round(child_y,3),int(child_clear),int(lead is not None),round(rear.get_location().x,3) if rear is not None else ""])
                video.send(image.raw_data)
            if held > 65 and stage != "sensor fault":
                raise RuntimeError(f"Ego car still held in {stage}, clearance {gap:.2f}, lidar hits {hits}")
            if step%20==0: print(step,stage,round(speed,2),round(gap,2),hits,state,round(heading,1),flush=True)
            if stage=="sensor fault" and held>=12:
                if not (blind_child and child_confirmed and crash_confirmed):
                    raise RuntimeError(f"Target audit failed: occlusion={blind_child}, child={child_confirmed}, crash={crash_confirmed}")
                if car.get_velocity().length()>.05: raise RuntimeError("Fault stop audit failed")
                proc.stdin.write("END\n");proc.stdin.flush()
                if proc.wait(timeout=8): raise RuntimeError("QNX controller failed")
                print(f"PASS: crossing, left turn, {after_left:.2f} m on the new street, QNX fault stop",flush=True)
                break
        else: raise RuntimeError(f"Drive timed out during {stage}")

