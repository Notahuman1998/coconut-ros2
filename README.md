# 🥥 Coconut in ROS 2

<p align="center"><img src="docs/media/rviz-fake-trot.gif" width="420" alt="Coconut's 3D model trotting in RViz, driven by the fake robot"></p>

A **ROS 2 Jazzy** package for [Coconut](https://github.com/Notahuman1998/coconut-quadruped), my 8-servo quadruped robot. Coconut's 3D model in **RViz** follows the real robot over Wi-Fi, and sliders in RViz move the real robot. Everything ROS runs in one Docker container, with RViz in a browser tab, on a Mac or a PC.

> **Credit:** Coconut is my build of the open-source [Sesame Robot](https://github.com/dorianborian/sesame-robot) by dorianborian. The leg geometry comes from the Sesame model in [lukehollis/sesame-ml](https://github.com/lukehollis/sesame-ml). The package started from Josh Newans' [`my_bot`](https://github.com/joshnewans/my_bot) template. All Apache-2.0, like this repo.

## ✨ What can it do?

- 🦴 **Model:** a URDF of Coconut with its 8 servos as joints, named like the firmware's channels (`R1 R2 L1 L2 R4 R3 L3 L4`)
- 📡 **Follow:** the model moves with the real robot, 10 times a second, over the robot's own Wi-Fi. **No firmware change**: it uses the robot's existing web API
- 🎚️ **Drive:** RViz sliders move the real robot. The robot's own angle limits still protect the servos
- 🧪 **No robot? No problem:** a fake robot answers the same web API and trots on its own
- 🐳 **One container:** ROS 2 + RViz in a browser tab. Nothing to install except Docker

## 🚀 Quick start (no robot needed)

You need [Docker Desktop](https://www.docker.com/products/docker-desktop/) and about 10 GB of free disk space.

```bash
git clone https://github.com/Notahuman1998/coconut-ros2.git
```

```bash
cd coconut-ros2 && make up
```

Open **http://127.0.0.1:6080/** in your browser: that's the container's desktop. Then:

```bash
make fake
```

Coconut appears in RViz and trots, moved by the fake robot. Press `Ctrl+C` to stop.

| Command | What it does |
| :--- | :--- |
| `make view` | Model + sliders, nothing else (look at the joints one by one) |
| `make fake` | Model moved by the fake robot |
| `make robot` | Model follows the **real** Coconut |
| `make drive` | Sliders move the **real** Coconut |
| `make test` | All 52 tests, inside the container |
| `make shell` | A terminal inside the container |
| `make down` | Stop the container |

## 🤖 With the real Coconut

1. **Download the image first** (`make up`). While your computer is on the robot's Wi-Fi it has no internet.
2. Switch Coconut on and put it **on the floor**. The legs will move.
3. Join the robot's Wi-Fi `Coconut_Controller` (the password is `AP_PASS` in the firmware's `include/config.h`).
4. Run `make robot`. Move the robot from its phone page (for example **Wave**), and the model moves too.
5. Run `make drive` to move the robot with the sliders. Small moves, one slider at a time.

Robot on your home Wi-Fi instead? Use its IP address: `make robot ROBOT=http://192.168.1.42`.

## 🔧 How it works

```
Coconut (ESP32-S3)                       your computer: Docker, ROS 2 Jazzy
GET /api/studio/live  ── 10 Hz ──▶  coconut_bridge ──▶ /joint_states ──▶ robot_state_publisher ──▶ RViz
GET /api/studio/pose  ◀── ≤5 Hz ──  coconut_bridge ◀── /coconut/joint_commands ◀── sliders (make drive)
```

- **`coconut_bridge`** (Python, rclpy) reads the robot's 8 servo angles over HTTP and publishes them as `sensor_msgs/JointState`. In drive mode it sends slider poses back, only when they change and at most 5 times a second.
- **The trick that keeps the math simple:** each joint's zero is built into the URDF, so a joint's value is just the servo angle in radians. No sign flips, no per-leg offsets.
- **The angle math** ([`joint_map.py`](coconut_ros2/joint_map.py)) and **the fake robot** ([`fake_robot.py`](coconut_ros2/fake_robot.py)) have no ROS imports, so their tests run anywhere with plain `pytest`.

## 🗺️ What's in here

| Folder | What it holds |
| :--- | :--- |
| [`description/`](description/) | The robot model, `coconut.urdf.xacro` |
| [`coconut_ros2/`](coconut_ros2/) | Python: angle math, fake robot, bridge node |
| [`launch/`](launch/) | `view`, `bridge` (with `fake:=true`, `drive:=true`, `robot_url:=…`) and the shared `rsp` |
| [`config/`](config/) | Bridge settings: poll rate, send rate, calibration offsets |
| [`rviz/`](rviz/) | The RViz view |
| [`test/`](test/) | Tests for the model, the math, the fake robot and the bridge |
| [`docker/`](docker/) | The container (ROS 2 Jazzy desktop in a browser) |
| [`docs/design/`](docs/design/) | The design and the build plan |

## ⚠️ Good to know

- **The angles are the ones the robot was told to go to, not measured.** Coconut's MG90S servos can't report their position.
- **After 30 s idle the robot cuts servo power** and slumps, but it still reports its last angles. So RViz keeps showing it standing.
- **Feet sent through the pose API lift at most 165°** (the robot's own guard), even if a slider goes further.
- **The browser desktop opens only on this computer** (`127.0.0.1`). The image fills in its VNC password by itself, so don't publish port 6080 to a network.

## 🧪 Tests

```bash
make test
```

That runs 52 tests in the container. Without Docker, `python3 -m pytest test/` runs the 30 that need no ROS. The model tests also run forward kinematics: in the stand pose, all four feet must sit at the same height in the four corners, and each joint must move its foot the right way.

## 🛣️ Next

- The real 3D-print shapes in RViz, instead of simple shapes
- **micro-ROS on the ESP32-S3**, so the robot speaks ROS 2 itself
- The robot's IMU (tilt) as a ROS topic

## 📄 License

Apache-2.0, see [LICENSE.md](LICENSE.md).
