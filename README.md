# ros2-obstacle-avoidance-rover

A differential-drive rover that learns to avoid obstacles from a **2D lidar** and
an **RGB-D depth camera**, simulated in Gazebo and trained on **CPU only**.

The robot is a real ~$70 3D-printable build, and simulation and hardware speak
the same ROS 2 topics, so the trained policy moves across unchanged.

**ROS 2 Jazzy · Gazebo Harmonic · PyTorch (CPU) · no GPU anywhere**

---

## Results

A scripted expert generates training data; a 21k-parameter network learns to
imitate it. Measured over a 60 s run in the arena:

| | Scripted expert | **Trained network** |
|---|---|---|
| Distance driven | 8.38 m / 45 s | **16.90 m / 60 s** |
| Closest approach to an obstacle | 0.383 m | **0.399 m** |
| Lidar returns under 0.20 m | 0 | **0 of 599** |
| Safety reflex triggered | — | **0 of 583 ticks** |

Training converged in under a minute on 12 CPU cores: validation loss
0.523 → **0.030**, steering error 0.402 → **0.127 rad/s**.

## The blind-spot demonstration

The arena contains four **40 mm-tall blocks**. The lidar scan plane sits 70 mm
up, so it reports them as clear floor. The depth camera sees every one:

| Situation | LIDAR | DEPTH | Detected |
|---|---|---|---|
| **40 mm block, 0.30 m ahead** | 1.15 m — *blind to it* | **0.30 m** | **120/120 frames** |
| 300 mm cylinder | 0.60 m | 0.64 m | 0/120 |
| Open floor | 1.42 m | clear | 0/120 |

The lidar is not broken in row one. It is doing exactly what a plane sensor
does, and that is the reason the robot carries both.

---

## Install

Tested on Ubuntu 24.04 with ROS 2 Jazzy (including inside WSL2).

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-dev-tools
pip3 install --user --break-system-packages     --index-url https://download.pytorch.org/whl/cpu torch
```

Clone into a workspace named `obstacle_rover_ws` — the data paths in the code
default to it:

```bash
mkdir -p ~/obstacle_rover_ws/src
git clone https://github.com/sachit0cs/ros2-obstacle-avoidance-rover.git     ~/obstacle_rover_ws/src/mini_car
cd ~/obstacle_rover_ws
colcon build --symlink-install
```

Then in every terminal:

```bash
source /opt/ros/jazzy/setup.bash && source ~/obstacle_rover_ws/install/setup.bash
```

## Quickstart

```bash
ros2 launch mini_car sim.launch.py rviz:=true
```

Full collect → train → drive workflow is in [The workflow](#the-workflow) below.

## Hardware

- [hardware/PRINTABLE_CHASSIS.md](hardware/PRINTABLE_CHASSIS.md) — vetted
  open-source printable chassis projects, with costs and trade-offs
- [hardware/BOM.md](hardware/BOM.md) — motors, driver, sensors, wiring, mass budget

Short version: **N20 6 V 200 RPM gearmotors** (10 g, ~$4 each) on a
**TB6612FNG** driver, a **Raspberry Pi 4** for the depth camera, and either a
$6 servo-swept ToF or an LD06 lidar.

## Licence

MIT — see [LICENSE](LICENSE).

---

## The two sensors, and why both

| | 2D lidar | RGB-D depth camera |
|---|---|---|
| Field of view | **270°** — wide | 66° — narrow |
| Dimensions | a single plane, 70 mm up | genuinely **3D** |
| Rate | 10 Hz, 72 rays | 10 Hz, 160×120 |
| Blind to | anything **shorter than 70 mm**, and overhangs | anything outside its cone |
| Cost | $6 (ToF sweep) – $99 (RPLidar) | $25 (OAK-D Lite) – $250 (RealSense) |

Neither is sufficient alone, and the simulation proves it rather than asserting
it. `worlds/obstacles.sdf` contains **four 40 mm-tall orange blocks**. The lidar
scan plane passes straight over them — it reports them as clear floor. The depth
camera sees every one. Measured, parked 0.30 m from one:

```
situation                    LIDAR front  DEPTH hazard   detected
LOW block 40mm, close             1.15 m        0.30 m    120/120
TALL cylinder 300mm               0.60 m        0.64 m      0/120
Open floor, clear                 1.42 m         clear      0/120
```

The lidar is not broken in row 1. It is doing exactly what a plane sensor does.

## How the two sensors are used

This split is deliberate and worth copying:

- **The learned policy reads lidar only.** That is what it was trained on.
  Feeding it depth without retraining would be a silent input mismatch.
- **The safety reflex reads both**, and takes the minimum. It is deterministic
  code, so it needs no training to be correct — which is exactly why it is the
  right place to add a second sensor.

The policy cannot learn to avoid what the lidar cannot see. It does not have to:
`depth_guard` closes that hole underneath it.

## Layout

```
mini_car/
├── description/mini_car.urdf.xacro   robot: 160x110 mm chassis, 60 mm wheels
├── worlds/obstacles.sdf              6x6 m arena, 9 tall + 4 low obstacles
├── mini_car/
│   ├── lidar_utils.py    scan -> 32 normalised bins (shared by everything)
│   ├── safety_wander.py  the scripted expert - reactive, no ML
│   ├── collect_data.py   records (scan, action) pairs -> latest.npz
│   ├── model.py          the network: 32 -> 128 -> 128 -> 2
│   ├── train_policy.py   behaviour cloning, pure CPU
│   ├── drive_policy.py   runs the net behind a two-sensor safety reflex
│   └── depth_guard.py    point cloud -> nearest low-obstacle distance
├── launch/{sim,collect,drive}.launch.py
└── hardware/             printable chassis sources, BOM, wiring
```

## Topics

| Topic | Type | From |
|---|---|---|
| `/scan` | LaserScan | Gazebo lidar |
| `/rgbd/points` | PointCloud2 | Gazebo depth camera |
| `/rgbd/image` | Image | Gazebo RGB |
| `/rgbd/depth_image` | Image | Gazebo depth |
| `/depth/obstacle_distance` | Float32 | `depth_guard` |
| `/depth/obstacle_detected` | Bool | `depth_guard` |
| `/depth/hazard_points` | PointCloud2 | `depth_guard` (RViz) |
| `/cmd_vel` | Twist | `drive_policy` |
| `/safety_override` | Bool | `drive_policy` |
| `/safety_source` | String | `drive_policy` — `lidar` or `depth` |

## Every terminal needs this first

```bash
source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash
```

Already appended to your `~/.bashrc`, so new terminals are ready to go.

## Build

```bash
cd ~/ros2_ws && colcon build --packages-select mini_car --symlink-install
```

`--symlink-install` means edits to Python files take effect without rebuilding.
You still need to rebuild after changing launch files, the URDF, or the world.

## The workflow

### 1. Look at it, with both sensors visible

```bash
ros2 launch mini_car sim.launch.py rviz:=true
```

RViz shows the lidar scan (red), the depth point cloud (height-coloured), and —
once `depth_guard` runs — the hazard points (orange) it has picked out of the
cloud. Gazebo shows the arena. The rover sits still; nothing commands it yet.

### 2. Collect training data

Terminal A — headless is the point here, the GUI is the expensive part:

```bash
ros2 launch mini_car sim.launch.py gui:=false
```

Terminal B:

```bash
ros2 launch mini_car collect.launch.py samples:=5000
```

The expert drives itself around avoiding obstacles while the collector records
what it sees and what it does. Roughly 8 minutes for 5000 samples, saved to
`~/ros2_ws/data/latest.npz`.

### 3. Train

```bash
python3 -m mini_car.train_policy --epochs 120
```

Well under a minute on your 12 cores. A good run on 5000 samples:

```
epoch    1  train 0.29  val 0.28   MAE v=0.089 m/s  w=0.402 rad/s
epoch  120  train 0.021 val 0.031  MAE v=0.010 m/s  w=0.127 rad/s
```

`MAE w` — average steering error — should land near **0.13 rad/s**. It will not
reach zero: `safety_wander` deliberately injects a random `wander_bias` of
+/-0.25 rad/s every ~4 seconds to keep the dataset varied, and that component is
unpredictable by construction. Chasing the last of it means memorising noise.

**If `MAE w` comes out around 0.35 instead, suspect your geometry, not your
hyperparameters.** That is what a tilted chassis looks like from the loss curve:
a sensor that is not level makes the same situation produce different readings,
so the mapping the network is asked to learn is genuinely inconsistent. Fixing a
10 mm caster error moved val loss from 0.278 to 0.030 here — a 9x improvement
that no amount of training would have bought.

Judge it behaviourally too — run step 4 and count safety overrides.

### 4. Drive with the trained network

Terminal A:

```bash
ros2 launch mini_car sim.launch.py rviz:=true
```

Terminal B:

```bash
ros2 launch mini_car drive.launch.py
```

Watch the log. When the reflex fires it names which sensor caught it:

```
[WARN] DEPTH override #3: low obstacle at 0.28 m (lidar saw 1.31 m - blind to it)
[WARN] lidar override #7: obstacle at 0.29 m
```

Useful experiments:

```bash
ros2 launch mini_car drive.launch.py safety:=false     # net alone, no reflex
ros2 launch mini_car drive.launch.py use_depth:=false  # lidar-only reflex
```

`use_depth:=false` is the one to try: aim the rover at an orange block and it
will drive straight over it, because nothing in the loop can see it any more.

## Useful while it runs

```bash
ros2 topic echo /depth/obstacle_distance   # metres to nearest low obstacle
ros2 topic echo /safety_source             # which sensor is in control
ros2 topic hz /scan /rgbd/points           # both should sit near 10 Hz
ros2 run rqt_image_view rqt_image_view     # pick /rgbd/depth_image
ros2 run rqt_graph rqt_graph               # see the node wiring
```

## WSL notes

**No GPU here, and that is fine.** The network is ~21k parameters; CPU training
is the right call, not a compromise. Gazebo renders through WSLg using software
rasterisation, so:

- Run headless (`gui:=false`) whenever you do not need to watch.
- The depth camera is 160x120 at 10 Hz on purpose. Raising it is the fastest way
  to lose real-time factor on a GPU-less machine.
- If Gazebo crashes on startup with a rendering error:
  ```bash
  export LIBGL_ALWAYS_SOFTWARE=1
  ```

**If `/scan` or `/rgbd/points` shows nothing:** the bridge only forwards topics
that exist. Check Gazebo is running and unpaused.

## A debugging lesson worth keeping

The depth camera initially reported obstacles on empty floor. The cause was not
the perception code — it was the **URDF**. The caster was mounted 10 mm too high,
so the chassis rested nose-up and tilted both sensors. The symptom was that
measured floor height climbed with distance (+0.013 m at 0.4 m, +0.20 m at 2.6 m)
instead of staying at zero.

If your depth obstacle detection produces false positives, **measure the floor
first**. A flat floor that reads flat means your geometry is right; a floor that
ramps means something upstream is tilted, and no amount of threshold tuning will
fix it. `depth_guard` has a `debug:=true` parameter that prints exactly this
check at two distances:

```bash
ros2 run mini_car depth_guard --ros-args -p debug:=true
```

## Making it harder

- Move the orange blocks in `worlds/obstacles.sdf`, then retrain. A policy
  trained on one layout generalises less than you would expect.
- Narrow `corridor_half_width` and watch the rover start clipping obstacles.
- Feed depth into the **policy** as well: append a few depth-derived features to
  the 32 lidar bins, widen `nn.Linear(32, 128)` to match, and retrain. Then the
  network can learn to avoid low obstacles itself rather than relying on the
  reflex to catch them.
