"""Live Tesla approach on the dedicated CARLA 1.0 demo server."""
import argparse
import csv
import math
import os
import queue
import subprocess
import threading
import time
from collections import deque
from contextlib import ExitStack
from datetime import datetime
from itertools import count
from pathlib import Path

import carla
import imageio_ffmpeg
from curb_crossing import Crossing
from left_lane_crash import LeftLaneCrash


ROOT = Path(__file__).resolve().parent
STEP = 0.1
SIZE = (960, 540)
MPS_PER_MPH = 0.44704


def controller(stack, mode):
    auth = ROOT / ".ssh-safedrive"
    args = ["ssh", "-T", "-p", "2222", "-i", str(auth / "id_ed25519"),
            "-o", "BatchMode=yes", "-o", "IdentitiesOnly=yes", "-o", "StrictHostKeyChecking=yes",
            "-o", f'UserKnownHostsFile="{auth / "known_hosts"}"', "-o", "ConnectTimeout=6",
            "-o", "Ciphers=aes128-ctr", "-o", "MACs=hmac-sha2-256",
            "root@127.0.0.1", f"/data/safedrive_ipc {mode}"]
    proc = stack.enter_context(subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                               text=True, bufsize=1))
    stack.callback(proc.kill)
    proc.stdin.reconfigure(newline="\n")  # QNX uses LF, including for its END handshake.
    lines = queue.Queue()

    def read_lines():
        for line in proc.stdout:
            lines.put(line.strip())
        lines.put(None)

    threading.Thread(target=read_lines, daemon=True).start()

    def receive():
        try:
            line = lines.get(timeout=10)
        except queue.Empty as exc:
            raise RuntimeError("QNX reply timed out") from exc
        if line is None:
            raise RuntimeError("QNX stream closed")
        return line.split()

    ready = receive()
    if len(ready) != 3 or ready[0] != "READY":
        raise RuntimeError(f"Unexpected QNX handshake: {ready}")
    print("QNX controller PID", ready[1], "sensor PID", ready[2], flush=True)
    return proc, receive


def straight_pairs(road_map):
    for start in road_map.get_spawn_points():
        lane = road_map.get_waypoint(start.location)
        forward = lane.transform.get_forward_vector()
        for distance in range(5, 66, 5):
            options = lane.next(5)
            if not options:
                break
            lane = max(options, key=lambda wp: wp.transform.get_forward_vector().dot(forward))
            delta = lane.transform.location - start.location
            sideways = abs(delta.x * forward.y - delta.y * forward.x)
            if sideways > 0.7 or lane.transform.get_forward_vector().dot(forward) < 0.996:
                break
        else:
            parked = lane.transform
            parked.location.z += 0.45
            yield start, parked


def spawn_pair(world, stack, ego_id):
    library = world.get_blueprint_library()
    ego = library.find(ego_id)
    ego.set_attribute("role_name", "safedrive_ego")
    if ego.has_attribute("color"):
        ego.set_attribute("color", "12,150,158")
    van = library.find("vehicle.sprinter.mercedes")
    for start, parked in straight_pairs(world.get_map()):
        car = world.try_spawn_actor(ego, start)
        if car is None:
            continue
        target = world.try_spawn_actor(van, parked)
        if target is None:
            car.destroy()
            continue
        stack.callback(target.destroy)
        stack.callback(car.destroy)
        target.apply_control(carla.VehicleControl(hand_brake=True))
        return car, target
    raise RuntimeError("No available straight 65 m approach on this map")


def face_position(actor, axis, select):
    corners = actor.bounding_box.get_world_vertices(actor.get_transform())
    return select(point.x * axis.x + point.y * axis.y for point in corners)


class LaneFollower:
    """Follow connected lane-center waypoints once the curbside stop is over."""
    def __init__(self, waypoint, straight_junction=False):
        self.route = deque([waypoint])
        self.straight_junction = straight_junction

    def steer(self, car):
        pose = car.get_transform()
        while len(self.route) < 10:
            last = self.route[-1]
            choices = last.next(2.0)
            if self.straight_junction and any(w.road_id == 875 for w in choices):
                choices = [w for w in choices if w.road_id == 875]
            if not choices:
                raise RuntimeError("CARLA lane ends without a connected driving waypoint")
            direction = last.transform.get_forward_vector()
            self.route.append(max(choices, key=lambda wp: direction.dot(wp.transform.get_forward_vector())))
        while len(self.route) > 1 and pose.location.distance(self.route[0].transform.location) < 5:
            self.route.popleft()
        target = self.route[0].transform.location - pose.location
        lateral = target.dot(pose.get_right_vector())
        # Pure pursuit with an approximate 2.7 m wheelbase and 35 degree steering lock.
        curvature = 2 * lateral / max(1.0, target.dot(target))
        return max(-1.0, min(1.0, math.atan(2.7 * curvature) / math.radians(35)))


def run(folder, curbside=False, crossings=1, live=False, rules=False, crash_route=False, outage=False, ego_id="vehicle.tesla.model3"):
    if outage:
        from lidar_drive import run_drive
        return run_drive(folder, live, controller, ego_id, camera_filename(ego_id))
    client = carla.Client("127.0.0.1", 29100)
    client.set_timeout(12)
    world = client.get_world()
    if client.get_server_version().split("-")[0] not in {"1.0", "1.0.0"} or world.get_actors().filter("vehicle.*"):
        raise RuntimeError("Use a dedicated, empty CARLA 1.0 world on port 29100")
    with ExitStack() as stack:
        lidar_resume = curbside and crossings == 1
        mpc = lidar_resume and not rules
        mode = "carla-mpc" if mpc else ("carla-lidar" if lidar_resume else "carla")
        proc, receive = controller(stack, mode)
        print("QNX controller mode:", mode, flush=True)
        original = world.get_settings()
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = STEP
        world.apply_settings(settings)
        stack.callback(world.apply_settings, original)
        spectator = world.get_spectator()
        stack.callback(spectator.set_transform, spectator.get_transform())
        crossing = Crossing(world, stack, ego_id) if curbside else None
        crash = LeftLaneCrash(world, stack) if crash_route else None
        car, target = (crossing.car, crossing.walker) if crossing else spawn_pair(world, stack, ego_id)
        for _ in range(12):
            world.tick()
        axis = car.get_transform().get_forward_vector()
        camera_bp = world.get_blueprint_library().find("sensor.camera.rgb")
        for key, value in [("image_size_x", SIZE[0]), ("image_size_y", SIZE[1]), ("fov", 80)]:
            camera_bp.set_attribute(key, str(value))
        mount = carla.Transform(carla.Location(x=-7.0, z=4), carla.Rotation(pitch=-16))
        camera = world.spawn_actor(camera_bp, mount, attach_to=car)
        stack.callback(camera.destroy)
        images = queue.Queue()
        camera.listen(images.put)
        stack.callback(camera.stop)
        collisions = queue.Queue()
        detector = world.spawn_actor(world.get_blueprint_library().find("sensor.other.collision"),
                                     carla.Transform(), attach_to=car)
        stack.callback(detector.destroy)
        detector.listen(collisions.put)
        stack.callback(detector.stop)
        if not live:
            client.start_recorder(str(folder / "carla.log"), True)
            stack.callback(client.stop_recorder)
            video = imageio_ffmpeg.write_frames(str(folder / camera_filename(ego_id)), SIZE, pix_fmt_in="bgra",
                                                fps=10, codec="libx264", quality=8, macro_block_size=1)
            video.send(None)
            stack.callback(video.close)
            log = stack.enter_context((folder / "telemetry.csv").open("w", newline="", encoding="utf-8"))
            writer = csv.writer(log)
            extra_columns = ["crossing_gap_m", "walker_lateral_m", "range_reported", "walking",
                             "pedestrian_hits_ahead", "pedestrian_hits_corridor", "crossing"] if crossing else []
            if crash:
                extra_columns += ["sensor_phase", "vehicle_hits_ahead", "vehicle_hits_corridor", "nearest_is_struck_car",
                                  "target_contact_frame", "struck_car_intrusion_m", "audi_speed_m_s", "tesla_speed_m_s"]
            writer.writerow(["step", "carla_frame", "speed_m_s", "gap_m", "qnx_state", "qnx_brake", *extra_columns,
                             *(["control_mode", "solve_ns"] if mpc else [])])
        cruise = 10 if crossing else 15
        car.set_target_velocity(axis * cruise)
        stopped = 0
        states = []
        crossing_number = 1
        pass_start = 0
        crossing_complete = False
        resumed = False
        follower = None
        stop_clearance = None
        vehicle_phase = False
        if live:
            import msvcrt
            print("Live QNX lidar stream. Press Q in this terminal to finish.", flush=True)
        for i in count():
            if live and msvcrt.kbhit() and msvcrt.getwch().lower() == "q":
                break
            if (not crossing_complete or (lidar_resume and not resumed)) and i - pass_start >= 200:
                raise RuntimeError(f"Scenario did not finish braking and recovery within 200 steps on pass {crossing_number}")
            wall = time.monotonic()
            frame = world.tick()
            image = images.get(timeout=10)
            while image.frame < frame:
                image = images.get(timeout=10)
            if image.frame != frame:
                raise RuntimeError("CARLA camera and telemetry frame mismatch")
            spectator.set_transform(camera.get_transform())
            front = face_position(car, axis, max)
            extra = []
            nearest_struck = False
            if crash and resumed and front - crossing.origin.dot(axis) > crossing.cross_x + 8:
                vehicle_phase = True
            if vehicle_phase:
                intrusion = crash.update(car, frame)
                gap, hits, accepted, nearest_id = crossing.lidar_range(frame, vehicles=True)
                nearest_struck = nearest_id == crash.lead.id
                reported = accepted > 0
                extra = ["", "", int(reported), "", "", "", "", "vehicles", hits, accepted,
                         int(nearest_struck), crash.contact_frame, round(intrusion, 3),
                         round(crash.speeds[0], 4), round(crash.speeds[1], 4)]
            elif crossing:
                bumper = front - crossing.origin.dot(axis)
                gap, crossing_gap, lateral, reported, hits, accepted = crossing.observe(i, frame, bumper)
                extra = [round(crossing_gap, 3), round(lateral, 3), int(reported),
                         int(crossing.walking), hits, accepted, crossing_number]
                if crash:
                    extra += ["pedestrian", "", "", "", "", "", "", ""]
            else:
                gap = face_position(target, axis, min) - front
            speed = car.get_velocity().length()
            if not math.isfinite(gap) or not math.isfinite(speed):
                raise RuntimeError("Invalid CARLA measurement")
            hit_field = f" {accepted}" if lidar_resume else ""
            proc.stdin.write(f"{i} {speed:.6f} {gap:.6f}{hit_field}\n")
            proc.stdin.flush()
            seq, state, value, *diagnostics = receive()
            brake = float(value)
            if (int(seq) != i or state not in {"SAFE", "WARNING", "BRAKE", "FAULT"} or not 0 <= brake <= 1
                    or len(diagnostics) != (2 if mpc else 0)):
                raise RuntimeError("Invalid QNX command")
            if lidar_resume and crossing_complete and brake == 0 and speed > 0.5 and not resumed:
                resumed = True
                follower = LaneFollower(world.get_map().get_waypoint(car.get_location()), straight_junction=crash_route)
                cruise = 11.2 if crash else 5.0
                print(f"{i*STEP:.1f}s  Ego car moving again after QNX brake release. Following the lane.", flush=True)
            throttle_limit = 0.85 if crash and resumed else 0.5
            throttle = min(throttle_limit, max(0, 0.2 + (cruise - speed) * 0.15)) if brake == 0 else 0
            steer = follower.steer(car) if follower else 0.0
            car.apply_control(carla.VehicleControl(throttle=throttle, steer=steer, brake=float(brake)))
            if not live:
                writer.writerow([i, frame, round(speed, 4), round(gap, 4), state, brake, *extra, *diagnostics])
                video.send(image.raw_data)
            if crossing and brake > 0 and crossing.first_brake is None:
                crossing.first_brake = i
            if live or crossings > 1:
                measured = f"{gap:.2f} m" if accepted else "--"
                phase = "left-lane crash" if vehicle_phase else f"crossing {crossing_number}"
                print(f"Frame {frame}  {phase}  lidar hits {accepted:3d}  "
                      f"range {measured:>8}  {speed / MPS_PER_MPH:4.1f} mph  QNX {state}  brake {brake:.0%}", flush=True)
            if crossing and crossing.first_visible == i:
                print(f"{i * STEP:.1f}s  LIDAR   First pedestrian detection in corridor: "
                      f"{accepted} hits, {gap:.2f} m ahead", flush=True)
            if not states or states[-1] != state:
                states.append(state)
                observation = "no lidar hits in corridor" if crossing and not reported else f"range {gap:.2f} m"
                print(f"{i * STEP:.1f}s  QNX {state:7s}  {speed/MPS_PER_MPH:.1f} mph  {observation}  brake={brake}", flush=True)
            clearance = crossing_gap if crossing else gap
            if (clearance <= 0 and not resumed) or not collisions.empty():
                raise RuntimeError("Collision or obstacle overlap")
            stopped = stopped + 1 if speed < 0.05 and brake > 0 else 0
            if crash and i > 600 and not crash.verified:
                raise RuntimeError("Second sensor-triggered stop did not complete within 60 simulated seconds")
            if vehicle_phase and brake > 0 and crash.brake_frame is None:
                if not (nearest_struck and crash.contact_frame is not None and crash.contact_frame <= frame
                        and intrusion > 0 and speed > 0.5):
                    raise RuntimeError("Second intervention did not originate from the struck car after contact")
                crash.brake_frame = frame
                print(f"Frame {frame}: QNX commanded {brake:.0%} brake at {gap:.2f} m from vehicle lidar.", flush=True)
            if vehicle_phase and not crash.verified and stopped >= 12 and crash.brake_frame is not None:
                if not (crash.parked and nearest_struck and gap > 0 and state == "BRAKE"):
                    raise RuntimeError("Second standstill lacks confirmed struck-vehicle clearance")
                crash.verified = True
                print(f"Ego car stopped again. Lidar clearance {gap:.2f} m, target intrusion {intrusion:.2f} m.", flush=True)
                if not live:
                    break
            if not crash and not live and resumed and crossing_gap <= -5 and speed > 0.5:
                break
            if not crossing_complete and stopped >= 12 and (not crossing or crossing.cleared):
                if crossing:
                    if not crossing.entered or crossing.first_visible is None:
                        raise RuntimeError("Crossing completed without lane entry and lidar detection")
                    if crossing_number == 1 and not (crossing.moving_before_detection and
                            crossing.first_brake is not None and crossing.first_visible <= crossing.first_brake):
                        raise RuntimeError("Initial sensor-triggered stop check failed")
                    if crossing_number < crossings:
                        crossing_number += 1
                        pass_start = i + 1
                        crossing.start_crossing(pass_start + 20)
                        print(f"Pedestrian {crossing_number} at the curb. Ego car holding brake.", flush=True)
                        continue
                stop_clearance = clearance
                if not live and not lidar_resume:
                    break
                crossing_complete = True
                print("Ego car stopped. QNX requires three simulated seconds of clear lidar before release.", flush=True)
            time.sleep(max(0, STEP - (time.monotonic() - wall)))
        # CARLA speed varies with drivetrain dynamics. A warning may legitimately clear.
        warned_before_brake = "BRAKE" in states and "WARNING" in states[:states.index("BRAKE")]
        completed = (resumed and states[-1:] == ["SAFE"] if lidar_resume
                     else stopped >= 12 and states[-1:] == ["BRAKE"])
        if crash:
            completed = resumed and crash.verified
        if not live and (not completed or states[0] != "SAFE" or (not crossing and not warned_before_brake) or "FAULT" in states):
            raise RuntimeError(f"Braking check failed: {states}, stationary frames={stopped}")
        proc.stdin.write("END\n")
        proc.stdin.flush()
        if proc.wait(timeout=8) != 0:
            raise RuntimeError("QNX controller reported failure")
        if live:
            print("Live stream ended.", flush=True)
        else:
            print(f"PASS: initial stop clearance {stop_clearance:.2f} m; {i+1} synchronized camera frames.", flush=True)


def vehicle_label(ego_id):
    return {"vehicle.kia.niro": "Kia", "vehicle.tesla.model3": "Tesla",
            "vehicle.ue4.ford.mustang": "Mustang"}[ego_id]


def camera_filename(ego_id):
    return f"{vehicle_label(ego_id)}-approach.mp4"


def caption_video(folder, ego_id):
    def stamp(tenths):
        seconds, tenth = divmod(tenths, 10)
        return f"00:{seconds // 60:02}:{seconds % 60:02},{tenth}00"

    with (folder / "telemetry.csv").open(encoding="utf-8") as data, (folder / "readings.srt").open(
        "w", encoding="utf-8"
    ) as subs:
        for i, row in enumerate(csv.DictReader(data)):
            speed = float(row["speed_m_s"]) / MPS_PER_MPH
            gap = float(row["gap_m"])
            command = float(row["qnx_brake"])
            action = f"Brake {command:.0%}" if command else "Brake released"
            if row.get("route_parking") == "1":
                action = "Route complete - parking"
            detail = f"{gap:.2f} m to van"
            if row.get("qnx_ipc") == "timeout":
                detail = "Sensor process timed out"
            elif float(row.get("traffic_brake") or 0) > 0:
                action = "Stopping at marked crossing"
                detail = "Sensor responding"
            elif "lidar_hits" in row:
                detail = f"{row['phase']} | {row['lidar_hits']} raw lidar hits | {gap:.1f} m" if int(row["lidar_hits"]) else f"{row['phase']} | lidar corridor clear"
            elif row.get("sensor_phase") == "vehicles":
                hits = int(row["vehicle_hits_corridor"])
                detail = f"Vehicle lidar: {hits} hits at {gap:.1f} m" if hits else "Vehicle lidar: path clear"
                if row["target_contact_frame"]:
                    detail = "Left-lane impact   |   " + detail
            elif "pedestrian_hits_corridor" in row:
                hits = int(row["pedestrian_hits_corridor"])
                if hits:
                    detail = f"Lidar: {hits} pedestrian hits   |   Range {gap:.1f} m"
                else:
                    detail = "Lidar: no pedestrian hits in corridor"
            subs.write(f"{i+1}\n{stamp(i)} --> {stamp(i+1)}\nQNX   {row['qnx_state']}   |   {action}\n"
                       f"{speed:.1f} mph    |    {detail}\n\n")
    style = "Alignment=8,MarginV=10,FontName=Arial,Fontsize=15,PrimaryColour=&H00EEFFCD,BorderStyle=3,OutlineColour=&H001E1812"
    subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), "-v", "error", "-i", camera_filename(ego_id), "-vf",
                    f"subtitles=readings.srt:force_style='{style}'", "-c:v", "libx264", "-crf", "18",
                    "-pix_fmt", "yuv420p", "-movflags", "+faststart", "captioned.mp4"], cwd=folder, check=True)
    print("Clean camera recording:", folder / camera_filename(ego_id), flush=True)
    print("Captioned copy:", folder / "captioned.mp4", flush=True)


def main(ego_id="vehicle.tesla.model3"):
    parser = argparse.ArgumentParser()
    parser.add_argument("--scenario", choices=["approach", "curbside", "two-hazards", "sensor-outage"], default="approach")
    parser.add_argument("--rules", action="store_true", help="use the rule-based reference for the single curbside run")
    repeat = parser.add_mutually_exclusive_group()
    repeat.add_argument("--live", action="store_true", help="stream curbside crossings until Q, without recording")
    repeat.add_argument("--crossings", type=int, default=1, help="number of curbside crossings to record")
    args = parser.parse_args()
    if args.crossings < 1 or (args.crossings != 1 and args.scenario != "curbside") or (args.live and args.scenario == "approach"):
        parser.error("Live mode requires a lidar scenario. Repetition requires curbside and a positive count.")
    outage = args.scenario == "sensor-outage"
    if outage and args.rules:
        parser.error("sensor-outage uses the QNX MPC controller")
    crash_route = args.scenario in ("two-hazards", "sensor-outage")
    if args.live:
        run(None, curbside=True, live=True, rules=args.rules, crash_route=crash_route, outage=outage, ego_id=ego_id)
        raise SystemExit(0)
    folder = ROOT / "build" / (f"{vehicle_label(ego_id)}-{args.scenario}-" + datetime.now().strftime("%Y%m%d-%H%M%S-%f"))
    folder.mkdir(parents=True)
    print("Recording to", folder, flush=True)
    os.chdir(folder)
    run(folder, args.scenario != "approach", args.crossings, rules=args.rules, crash_route=crash_route, outage=outage, ego_id=ego_id)
    caption_video(folder, ego_id)

if __name__ == "__main__":
    main()
