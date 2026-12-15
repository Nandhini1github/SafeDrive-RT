# SafeDrive-RT

An Automotive & Mobility submission for the [2026 QNX Global Hackathon](https://qnx.devpost.com/).

SafeDrive-RT is an automatic emergency braking simulation. CARLA runs the road scene on Windows. A C++ controller running on QNX 8.0 decides when to brake.

In the main demo, a child steps out from behind a parked van. Later, two moving cars collide and one enters the Ford Mustang's lane. The Mustang brakes for each hazard. It then takes the right-hand exit, stops at a marked crossing, and turns left. Farther along the new street, its QNX sensor process stops replying and the controller applies the emergency brake.

The Mustang starts braking for the child at 3.9 s and for the struck Audi at 12.9 s. The recording pairs the road scene with speed and QNX brake readings. [Watch the 43-second drive](demo/mustang-2026-12-15/captioned.mp4) · [View the telemetry](demo/mustang-2026-12-15/telemetry.csv)

## How it works

The Windows program estimates speed and obstacle clearance from raw 3D lidar scans. It sends a sample to the QNX guest for each simulation step. Inside QNX, the controller requests the reading from a separate process using `MsgSend`, `MsgReceive`, and `MsgReply`. A predictive controller selects a brake command and CARLA applies it. The final event pauses the QNX sensor process. CARLA keeps producing scans, but the controller times out waiting for its reply and enters `FAULT`.

The guest logs decisions with `slog2`. The camera recording and CSV let you compare what happened on the road with the command from QNX. Stopping distances and timing measurements describe this simulation in QEMU.

### The two stops at the end

The stop at the sign is scripted using distance measured from lidar scans. QNX is still receiving sensor replies. After the left turn, the car accelerates again before the sensor outage. The table shows readings from the December 15 Mustang run. Times are measured from the start of the simulation.

| Time | What happens | QNX sensor reply | Emergency brake |
| --- | --- | --- | --- |
| 28.0 s | Stopped at the crossing with the regular brake applied | Received | 0% (`SAFE`) |
| 37.4 s | Left turn complete, driving on the new street | Received | 0% (`SAFE`) |
| 41.2 s | Sensor process paused 18.14 m past the turn, at a lidar-estimated 11.3 mph | Timeout | 100% (`FAULT`) |
| 43.3 s | Stopped in the lane | Timeout | 100% (`FAULT`) |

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
| `carla_mustang.py` | Starts the demo with the Ford Mustang |
| `carla_tesla.py` | Shared Windows runner, guest connection, and recording |
| `lidar_drive.py` and `lidar_navigation.py` | Raw lidar processing, driving, and scenario checks |
| `safedrive_sim.cpp` | Standalone QNX baseline for clear, approaching, missing, and stale readings |
