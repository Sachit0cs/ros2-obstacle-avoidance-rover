# Where to get the 3D-printable parts

I did not draw STLs for this — existing open-source projects already solved the
mechanical side, and their parts are print-tested by many people. Below is what
I actually checked, with honest trade-offs against your two constraints:
**light motors** and **not expensive**.

## The four real options

| Project | ROS 2 | Cost | Motors | Scanner | Files |
|---|---|---|---|---|---|
| **Generic N20 2WD chassis** ⭐ | you add it (this repo *is* it) | **~$40** | N20, 10 g | your pick | [Printables `n20` tag](https://www.printables.com/tag/n20) · [Cults3D `n20`](https://cults3d.com/en/tags/n20) · [Thingiverse 2WD chassis](https://www.thingiverse.com/thing:6771205) |
| **SMARTmBOT** | native ROS 2 | ~$210 | small DC | 8× ToF + 2 IR phototransistors | [arXiv 2203.08903](https://arxiv.org/abs/2203.08903) |
| **Articubot One** | ROS 2 + a full video course | ~$300–400 | 12 V DC w/ encoders | LD06 lidar | [github.com/joshnewans/articubot_one](https://github.com/joshnewans/articubot_one) · [Articulated Robotics](https://articulatedrobotics.xyz/mobile-robot-1-project-overview/) |
| **Remo / DiffBot** | ROS | **$500–600** | DG01D-E, $12.50 ea | RPLidar A1/A2 | [remo_description](https://github.com/ros-mobile-robots/remo_description) |

### My recommendation: the generic N20 chassis ⭐

This is the one that fits what you asked for. The reasoning:

The expensive projects above are expensive because of their *software* — the
ROS 2 packages, URDF, Nav2 config, and control stack. **You already have all of
that**, in this repo, working and verified in simulation. Paying $500 for Remo
buys you a second copy of software you have.

So take the cheapest mechanically-sound printable chassis you can find and drop
`mini_car` on top of it. Search Printables or Thingiverse for **"N20 2WD robot
chassis"** and pick one with:

- a **flat top deck** with an M3 hole grid (you need somewhere to bolt a scanner)
- **N20 bracket** slots, not TT-motor slots — TT motors are 3× the mass
- **60–65 mm wheels**, or printable hubs for that size
- a **ball-caster socket**, not a third driven wheel

### Two worth stealing ideas from

- [SMARTmBOT](https://arxiv.org/abs/2203.08903) — ROS 2 native, ~$210, and the
  closest in spirit to your build. Notably it uses **ToF sensors plus two IR
  phototransistors** rather than a lidar. Those phototransistors are doing
  a cheap approximation of a depth sensor - worth studying, though a real RGB-D
  camera gives you far more.
- [Articubot One](https://articulatedrobotics.xyz/mobile-robot-1-project-overview/) —
  by far the best-documented ROS 2 robot build anywhere. Even if you do not
  build it, the video series is the best explanation of ROS 2 + URDF + Nav2 on
  real hardware. Its 12 V motors are heavier than your N20 target.

Also worth a look: [ROS SLAM differential drive robot](https://www.thingiverse.com/thing:6423686),
[MakerWorld ROS2 robot](https://makerworld.com/en/models/1399477-ros2-robot),
and [pliam1105/3D-Printed-ROS-SLAM-Robot](https://github.com/pliam1105/3D-Printed-ROS-SLAM-Robot).

> Check each project's licence before reusing or reselling parts — they vary
> (CC-BY-NC-SA, CC0, MIT). Prices are what the sources stated when I looked;
> verify current ones.

## Making the URDF match your chassis

Whatever you print, measure these four numbers and edit the top of
`description/mini_car.urdf.xacro`:

```xml
<xacro:property name="base_len"  value="0.160"/>  <!-- chassis length, m -->
<xacro:property name="base_wid"  value="0.110"/>  <!-- chassis width       -->
<xacro:property name="wheel_rad" value="0.030"/>  <!-- wheel RADIUS, not ⌀ -->
<xacro:property name="wheel_sep" value="0.128"/>  <!-- centre-to-centre    -->
```

`wheel_rad` and `wheel_sep` are the two that matter most — the diff-drive
controller converts `/cmd_vel` into wheel speeds using exactly those. Get them
wrong and the robot's odometry drifts and it turns the wrong amount, in sim and
on hardware alike. Measure the real wheel with calipers; the nominal "60 mm"
printed wheel is usually 59–61 mm once you add a TPU tire.

Then rebuild and re-check in sim before you trust it on the robot:

```bash
cd ~/ros2_ws && colcon build --packages-select mini_car --symlink-install
```

## Sensor choice drives one more edit

| Scanner | Cost | Range | Set `RANGE_MAX` to |
|---|---|---|---|
| SG90 servo + VL53L0X | ~$6 | 2 m | `2.0` |
| LD06 / LD19 lidar | ~$70 | 12 m | `6.0` (arena-sized) |
| RPLidar A1M8 | ~$99 | 12 m | `6.0` |

`RANGE_MAX` lives in `mini_car/lidar_utils.py`. The network normalises its input
by it, so **a model trained at one range will misread a sensor with another** —
change it, then retrain. One line, one retrain, and it is the single most common
way a learned policy fails when it moves to real hardware.
