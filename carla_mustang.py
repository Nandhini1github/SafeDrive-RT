"""Record the Mustang emergency-braking and QNX sensor-outage drive."""
import argparse
import csv
import queue
import subprocess
import threading
from datetime import datetime
from pathlib import Path

import imageio_ffmpeg

from lidar_drive import run_drive


ROOT = Path(__file__).resolve().parent
VIDEO_NAME = "Mustang-approach.mp4"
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


def caption_video(folder):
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
            if row.get("qnx_ipc") == "timeout":
                detail = "Sensor process timed out"
            elif float(row.get("traffic_brake") or 0) > 0:
                action = "Stopping at marked crossing"
                detail = "Sensor responding"
            else:
                detail = f"{row['phase']} | {row['lidar_hits']} raw lidar hits | {gap:.1f} m" if int(row["lidar_hits"]) else f"{row['phase']} | lidar corridor clear"
            subs.write(f"{i+1}\n{stamp(i)} --> {stamp(i+1)}\nQNX   {row['qnx_state']}   |   {action}\n"
                       f"{speed:.1f} mph    |    {detail}\n\n")
    style = "Alignment=8,MarginV=10,FontName=Arial,Fontsize=15,PrimaryColour=&H00EEFFCD,BorderStyle=3,OutlineColour=&H001E1812"
    subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), "-v", "error", "-i", VIDEO_NAME, "-vf",
                    f"subtitles=readings.srt:force_style='{style}'", "-c:v", "libx264", "-crf", "18",
                    "-pix_fmt", "yuv420p", "-movflags", "+faststart", "captioned.mp4"], cwd=folder, check=True)
    print("Clean camera recording:", folder / VIDEO_NAME, flush=True)
    print("Captioned copy:", folder / "captioned.mp4", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=["sensor-outage"], default="sensor-outage")
    parser.add_argument("--live", action="store_true", help="run the drive without saving a recording")
    args = parser.parse_args()
    if args.live:
        run_drive(None, True, controller, VIDEO_NAME)
        return

    folder = ROOT / "build" / ("Mustang-sensor-outage-" + datetime.now().strftime("%Y%m%d-%H%M%S-%f"))
    folder.mkdir(parents=True)
    print("Recording to", folder, flush=True)
    run_drive(folder, False, controller, VIDEO_NAME)
    caption_video(folder)


if __name__ == "__main__":
    main()
