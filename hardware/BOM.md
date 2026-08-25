# mini_car — bill of materials

Every dimension in `description/mini_car.urdf.xacro` matches this list, so the
simulated rover and the printed one behave the same.

Two builds, depending on which sensors you fit:

| Build | Sensors | Cost | Mass |
|---|---|---|---|
| **Budget** | ToF sweep + OAK-D Lite | **~$70** | ~390 g |
| Full | RPLidar A1 + RealSense D435 | ~$400 | ~600 g |

## Printed parts (PLA, 0.2 mm layer, 25 % infill, no supports)

| Part | Qty | Print notes |
|---|---|---|
| Chassis plate — 160 × 110 × 3 mm with M3 hole grid | 1 | Flat on bed. Fits a 180 × 180 bed (A1 mini, Ender 3). |
| N20 motor bracket | 2 | Print upright, 40 % infill — this takes the drive load. |
| Wheel hub — 60 mm ⌀ × 12 mm | 2 | Add a 2 mm TPU tire, or a silicone O-ring in a groove. |
| Ball-caster socket (10 mm ball) | 1 | **Get the height right** — see the warning below. |
| Lidar mount | 1 | Puts the scan plane 70 mm above the floor. |
| Camera mast — 55 mm | 1 | Holds the depth camera at 100 mm, pitched 12° down. |

> ### ⚠ The caster height is not a detail
>
> The caster bottom must sit **exactly level with the wheel bottoms**. In
> simulation a 10 mm error tilted the whole chassis nose-up ~5°, which tilted
> both sensors, which made the depth camera report obstacles on empty floor. It
> cost a real debugging session to find.
>
> On the printed robot the same error is easier to make and harder to see. After
> assembly, stand the rover on a flat table and check the chassis plate is
> parallel to it. Shim the caster socket if it is not.

## Electronics — the cheap, light path

| Item | Qty | ~Cost | Mass | Why this one |
|---|---|---|---|---|
| **N20 6 V 200 RPM metal gearmotor** | 2 | $4 ea | 10 g | 200 RPM on a 60 mm wheel ⇒ **0.63 m/s**, so the 0.45 m/s the controllers command has real headroom. |
| **TB6612FNG** motor driver | 1 | $3 | 2 g | Use this, not an L298N — the L298N is 5× heavier, wastes ~2 V, and needs a heatsink. |
| Raspberry Pi 4 (2 GB+) or Pi 5 | 1 | $45 | 46 g | **Needed for the depth camera.** An ESP32 cannot process a point cloud; it can only forward a lidar scan. |
| 2S 7.4 V 1500 mAh LiPo | 1 | $12 | 80 g | ~40 min with the Pi and camera running. Mount it low and centred. |
| 5 V 3 A buck (or Pi UPS hat) | 1 | $6 | 10 g | The Pi 4 needs a genuine 3 A; do not feed it from an MP1584. |
| Magnetic encoders (optional) | 2 | $3 ea | 2 g | Only if you want real odometry rather than dead reckoning. |
| M3 hardware, JST leads, wire | — | $5 | 20 g | |

## Sensor 1 — the 2D lidar

| Option | Cost | Mass | Range | Trade-off |
|---|---|---|---|---|
| **SG90 servo + VL53L0X ToF** | ~$6 | 15 g | 2 m | Budget pick. Sweeps ~180° at 2–3 Hz. Slow, but genuinely cheap. |
| **LD06 / LD19** | ~$70 | 50 g | 12 m | The sweet spot. Real 360° at 10 Hz, light, well supported in ROS 2. |
| RPLidar A1M8 | ~$99 | 170 g | 12 m | Works, but it is 1/3 of the rover's mass. |

> If you use the ToF option, change `RANGE_MAX` in `mini_car/lidar_utils.py`
> from `6.0` to `2.0` and **retrain**. The network normalises its input by that
> constant, so a model trained at 6 m badly misreads a 2 m sensor — it sees
> everything as "very close" and crawls. One line, one retrain.

## Sensor 2 — the depth camera

| Option | Cost | Mass | Range | Notes |
|---|---|---|---|---|
| **OAK-D Lite** | ~$25–90 | 61 g | 0.2–19 m | Best value. Stereo depth computed on-camera, so the Pi stays free. |
| Intel RealSense D435 | ~$250 | 72 g | 0.3–3 m | The reference option. Excellent ROS 2 support, expensive. |
| Raspberry Pi Camera v2 + MiDaS | ~$25 | 3 g | — | *Monocular* depth from a neural net. Cheapest, but it estimates rather than measures, and it needs the CPU the policy is using. Not recommended for obstacle safety. |

Mount it at **100 mm above the floor, pitched 12° down** — those two numbers are
`cam_height` and `cam_pitch` in the URDF and `depth_guard.py`. Change the mount,
change both.

## Mass budget (budget build)

| Group | Mass |
|---|---|
| Printed parts | ~150 g |
| Motors + wheels + caster | ~95 g |
| Battery | 80 g |
| Pi 4 + buck | 56 g |
| Lidar (ToF sweep) + depth camera | ~76 g |
| Fasteners/wiring | ~20 g |
| **Total** | **~477 g** (URDF models 0.5 kg) |

## Wiring sketch

```
2S LiPo ──┬── TB6612 VM  ──── N20 left / N20 right
          └── 5V 3A buck ─┬── Raspberry Pi 4
                          └── SG90 servo (if using the ToF sweep)
Pi ── USB3 ──────────────── OAK-D Lite  (depth camera)
Pi ── USB / UART ────────── LD06 lidar   (or I2C to the VL53L0X)
Pi ── GPIO PWM x4 + STBY ── TB6612 control
```

## Sim → hardware

Simulation and robot speak the same topics, so the trained policy moves across
unchanged — `drive_policy.py` neither knows nor cares which is on the other end:

| Topic | In sim | On the robot |
|---|---|---|
| `/scan` | Gazebo `gpu_lidar` | `ldlidar_node`, or micro-ROS from the ToF sweep |
| `/rgbd/points` | Gazebo `rgbd_camera` | `depthai_ros_driver` (OAK-D) or `realsense2_camera` |
| `/cmd_vel` | Gazebo `DiffDrive` | your GPIO node → TB6612 PWM |
| `/odom` | Gazebo `DiffDrive` | wheel encoders, or dead reckoning |

`depth_guard.py` and `drive_policy.py` run **unmodified** on the real robot.
That is the whole point of matching the URDF to the physical build: the only
things that change are the two driver nodes at the edges.
