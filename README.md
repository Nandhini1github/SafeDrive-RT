# SafeDrive-RT

An Automotive & Mobility submission for the [2026 QNX Global Hackathon](https://qnx.devpost.com/).

SafeDrive-RT is an automatic emergency braking simulation. CARLA runs the road scene on Windows. A C++ controller running on QNX 8.0 decides when to brake.

The recorded drive follows a Ego vehicle (Ford Mustang) through three events. It brakes for a child crossing from behind a parked van. Once the child reaches the median, two moving cars enter the left lane and collide. The ego vehicle brakes for the struck target vehicle, clears the wreck, and continues through the crosswalk into a left turn. On the new street, the QNX sensor process stops replying and the ego vehicle makes its final stop.

<a href="https://github.com/Nandhini1github/SafeDrive-RT/releases/download/mustang-20261215-0142/SafeDrive-RT.mp4"><img src="demo/mustang-20261215-0142/drive-preview.webp" width="1920" alt="CARLA drive with live QNX braking decisions during the pedestrian crossing, crash, and sensor outage"></a>

[Watch the demo (MP4, 1 min 24 s)](https://github.com/Nandhini1github/SafeDrive-RT/releases/download/mustang-20261215-0142/SafeDrive-RT.mp4) · [View the telemetry](demo/mustang-20261215-0142/telemetry.csv)

## How it works

CARLA actor positions and collision events stage and check the scene. The Windows program estimates speed and obstacle clearance from raw 3D lidar scans. It sends the lidar-derived speed, clearance and hit count over SSH to the QNX guest for each simulation step. Inside QNX, the controller requests the reading from a separate process using `MsgSend`, `MsgReceive`, and `MsgReply`. A predictive controller selects a brake command and CARLA applies it. The final event pauses the QNX sensor process. CARLA keeps producing scans, but the controller times out waiting for its reply and enters `FAULT`.

The guest logs decisions with `slog2`. The desktop recording shows CARLA and the live QNX log side by side. Stopping distances and timing measurements describe this simulation in QEMU.

### Recorded drive

| Simulation time | Result |
| --- | --- |
| 3.9 s | The child emerges from behind the van. QNX commands full braking at 18.2 mph with 8.50 m of lidar clearance. |
| 6.0 to 8.7 s | The ego vehicle is stopped. The child reaches the median at 6.5 s. Braking releases at 8.6 s, and the two traffic cars enter the left lane at 8.7 s. |
| 12.8 to 15.0 s | After the crash, QNX commands 50% braking at 19.3 mph. The command reaches 100% at 13.6 s. The ego vehicle is stopped by 15.0 s. |
| 17.6 to 36.0 s | QNX releases the brake. The ego vehicle clears the wreck, takes the right exit and turns left onto the new street. |
| 36.2 s | The sensor process pauses 18.23 m past the turn. At 11.8 mph the request times out. QNX enters `FAULT` and commands 100% braking. |
| 38.0 s | QNX logs 0.0 mph with the fault still active. The drive passes its checks and ends after 384 steps. |

The published CSV contains all 47 decision samples written by the QNX logger during this live run. The controller logs every tenth step and whenever the state or brake command changes. Each step represents 0.1 seconds of simulation time. The recording follows the desktop clock. Speed, input gap and hit count come from the Windows lidar processing. The IPC column shows whether the sensor process replied inside QNX. Brake values in this CSV are percentages.

[QNX controller log](demo/mustang-20261215-0142/qnx.log) · [Scenario events and pass result](demo/mustang-20261215-0142/drive.log)

## Build and run

Use Windows PowerShell from the repository folder. Install QNX SDP 8.0 for Windows, QEMU, and Windows OpenSSH. Use an x86_64 QNX 8.0 guest with SSH forwarded from `127.0.0.1:2222` to guest port 22. The guest needs a writable `/data`, root public-key login, and the QNX system logger.

1. Set up your own guest credentials. The scripts expect your private key at `.ssh-safedrive/id_ed25519` and a verified SSH host record for `[127.0.0.1]:2222` at `.ssh-safedrive/known_hosts`. Install the matching public key in the guest root account's `.ssh/authorized_keys`. Verify the host key against your guest console when provisioning it.
2. Build the controller with the QNX `q++` toolchain for `gcc_ntox86_64`. The build script looks in `$env:USERPROFILE\qnx800`. For a different installation, set `$env:QNX_SDP_ROOT` first.

~~~powershell
.\build-sim.cmd
~~~

3. After a successful build, deploy and test the controller. These two tests run entirely on QNX. Look for `check=PASS`. The second test pauses the sensor and checks recovery.

~~~powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\Run-Simulation.ps1 -Ipc -Scenario approach
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\Run-Simulation.ps1 -Ipc -Scenario stale -Timing
~~~

4. For the driving demo, install CARLA 1.0 for Windows and 64-bit Python 3.12. The commands below assume the CARLA release was extracted to the example folder shown. Adjust `$carlaRoot` to your installation.

~~~powershell
$carlaRoot = "$env:USERPROFILE\CARLA-1.0\Carla-1.0-Win64-Shipping"
py -3.12 -m venv .\build\carla-env
.\build\carla-env\Scripts\python.exe -m pip install "$carlaRoot\PythonAPI\carla\dist\carla-1.0-cp312-cp312-win_amd64.whl" numpy==2.5.5 scipy==1.18.1 imageio-ffmpeg==0.8.1
Start-Process "$carlaRoot\CarlaUnreal.exe" -ArgumentList 'Town10HD_Opt -carla-rpc-port=29100 -quality-level=Low -windowed -ResX=960 -ResY=540 -nosound'
~~~

5. Wait for the town to load. Use a dedicated server with no other vehicles or clients advancing the world. To watch the guest's decisions, open a second PowerShell window in the repository folder and run:

~~~powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\Watch-QNX.ps1
~~~

6. Back in the first terminal, run the three-event drive:

~~~powershell
.\build\carla-env\Scripts\python.exe -Bu .\carla_mustang.py --scenario sensor-outage
~~~

Add `--live` to run the same drive with the QNX log viewer and an external screen recorder, as in the published video. For an in-simulator camera recording and per-step CSV, run the command above without that flag.

Each camera recording has its own `build/Mustang-sensor-outage-...` folder. Open `captioned.mp4` for the road scene with brake readings, or `telemetry.csv` for the measurements. Compare the `qnx_state`, `qnx_brake`, and `qnx_ipc` columns at the final stop. The expected transition is a sensor reply while driving, followed by a timeout, `FAULT` and a full brake command.

## Source files

| File | Purpose |
| --- | --- |
| `safedrive_ipc.cpp` | QNX processes, request timeouts, brake decisions, and guest logging |
| `aeb.hpp` and `brake_mpc.hpp` | Collision-risk thresholds and predictive brake selection |
| `carla_mustang.py` | Starts the Mustang drive, connects to QNX, and captions the recording |
| `lidar_drive.py` and `lidar_navigation.py` | Raw lidar processing, driving, and scenario checks |
