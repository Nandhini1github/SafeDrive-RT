# SafeDrive-RT

An Automotive & Mobility submission for the [2026 QNX Global Hackathon](https://qnx.devpost.com/).

SafeDrive-RT is an automatic emergency braking simulation. CARLA runs the road scene on Windows. A C++ controller running on QNX 8.0 decides when to brake.

The 38.3-second drive follows a Ford Mustang through three events. It brakes for a child crossing from behind a parked van. Once the child reaches the median, two moving cars enter the left lane and collide. The Mustang brakes for the struck Audi, clears the wreck, and continues through the crosswalk into a left turn. On the new street, the QNX sensor process stops replying and the Mustang makes its final stop.

[Watch with QNX captions](demo/mustang-2026-12-15/captioned.mp4) · [Download the clean camera video](https://github.com/Nandhini1github/SafeDrive-RT/releases/download/mustang-20261215-004212/Mustang-approach.mp4) · [View the telemetry](demo/mustang-2026-12-15/telemetry.csv)

## How it works

The Windows program estimates speed and obstacle clearance from raw 3D lidar scans. It sends a sample to the QNX guest for each simulation step. Inside QNX, the controller requests the reading from a separate process using `MsgSend`, `MsgReceive`, and `MsgReply`. A predictive controller selects a brake command and CARLA applies it. The final event pauses the QNX sensor process. CARLA keeps producing scans, but the controller times out waiting for its reply and enters `FAULT`.

The guest logs decisions with `slog2`. The camera recording and CSV let you compare what happened on the road with the command from QNX. Stopping distances and timing measurements describe this simulation in QEMU.

### Recorded drive

| Simulation time | What happens |
| --- | --- |
| 3.9 s | The Mustang brakes for the child. The left lane is clear. |
| 6.5 to 8.7 s | The child reaches the median curb. The two traffic cars then enter from behind the camera. |
| 12.8 s | The struck Audi moves into the Mustang's path. QNX commands braking. |
| 27.0 to 32.4 s | The Mustang turns left while QNX reports `SAFE`. The crosswalk stripes remain visible. The roadside stop sign is hidden and an asphalt patch covers the painted STOP. |
| 36.0 s | The sensor process pauses 18.40 m beyond the turn. At a lidar-estimated 11.9 mph, QNX detects a timeout, enters `FAULT`, and commands full braking. |
| 38.2 s | The Mustang is stationary with the fault still active. |

CARLA recorded contact between the two traffic cars and zero vehicle-pedestrian collisions. The traffic movements are scripted. CARLA's actor positions and collision events stage and check the scene. QNX receives speed, clearance, and hit count derived from the Mustang's lidar. [CARLA recorder log](demo/mustang-2026-12-15/carla.log) · [Timed captions](demo/mustang-2026-12-15/readings.srt)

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

Each recording has its own `build/Mustang-sensor-outage-...` folder. Open `captioned.mp4` for the road scene with brake readings, or `telemetry.csv` for the measurements. Compare the `qnx_state`, `qnx_brake`, and `qnx_ipc` columns at the final stop. The expected transition is a sensor reply while driving, followed by a timeout, `FAULT` and a full brake command.

## Source files

| File | Purpose |
| --- | --- |
| `safedrive_ipc.cpp` | QNX processes, request timeouts, brake decisions, and guest logging |
| `aeb.hpp` and `brake_mpc.hpp` | Collision-risk thresholds and predictive brake selection |
| `carla_mustang.py` | Starts the Mustang drive, connects to QNX, and captions the recording |
| `lidar_drive.py` and `lidar_navigation.py` | Raw lidar processing, driving, and scenario checks |
