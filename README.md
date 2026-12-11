# 🥥 Coconut in ROS 2

<p align="center"><img src="docs/media/rviz-fake-trot.gif" width="420" alt="Coconut's 3D model trotting in RViz, driven by the fake robot"></p>

A **ROS 2 Jazzy** package for [Coconut](https://github.com/Notahuman1998/coconut-quadruped), my 8-servo quadruped robot. Coconut's 3D model in **RViz** follows the real robot over Wi-Fi, and sliders in RViz move the real robot. Everything ROS runs in one Docker container, with RViz in a browser tab, on a Mac or a PC.

> **Credit:** Coconut is my build of the open-source [Sesame Robot](https://github.com/dorianborian/sesame-robot) by dorianborian, on the body of [Oreo](https://github.com/grim0000/oreo) by Sunil J (a Sesame remix whose housing fits all my electronics). The legs' geometry and printed parts come from the Sesame model in [lukehollis/sesame-ml](https://github.com/lukehollis/sesame-ml), which uses Sesame's printable STLs unchanged. The body parts are Oreo's, unchanged, in [`meshes/oreo/`](meshes/oreo/). The package started from Josh Newans' [`my_bot`](https://github.com/joshnewans/my_bot) template. Sesame, sesame-ml and `my_bot` are Apache-2.0, like this repo; Oreo's printed parts are CERN-OHL-S-2.0.

## ✨ What can it do?

- 🦴 **Model:** a URDF of Coconut made of its real 3D-printed parts (Sesame legs, Oreo body) and its 8 MG90S servos (simple shapes, each shaft on its joint), with the servos as joints, named like the firmware's channels (`R1 R2 L1 L2 R4 R3 L3 L4`)
- 📡 **Follow:** the model moves with the real robot over Wi-Fi. **No firmware change**: it uses the robot's existing web API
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
| `make test` | All the tests, inside the container |
| `make shell` | A terminal inside the container |
| `make down` | Stop the container |

## 🤖 With the real Coconut

<p align="center"><img src="docs/media/rviz-real-wave.gif" width="360" alt="The RViz model waving its front-left foot, driven by the real robot"></p>

*Above: the real Coconut was told to wave, and the model followed it, live.*

The easy way is to put the robot on **your normal Wi-Fi**, so your computer keeps its internet:

1. **Download the image first** (`make up`).
2. Switch Coconut on and put it **on the floor**. The legs will move.
3. On your phone, join the robot's Wi-Fi `Coconut_Controller` (the password is `AP_PASS` in the firmware's `include/config.h`). Open `http://192.168.4.1` → **Studio** → join your home Wi-Fi. Note the IP address it shows. (University Wi-Fi like eduroam won't work, but a phone hotspot does.)
4. With your computer on that same Wi-Fi: `make robot ROBOT=http://<the robot's IP>`. Tap **Wave Left** or **Wave Right** on the robot's phone page, and the model waves too.
5. `make drive ROBOT=http://<the robot's IP>`: now the sliders move the robot. Small moves, one slider at a time. The sliders start at the stand pose, so stand the robot first (or it goes back to standing).

Or join `Coconut_Controller` with your computer and use `make robot` / `make drive` as they are (the robot is then `192.168.4.1`). Your computer has no internet while it's on that network.

## 🔧 How it works

```
Coconut (ESP32-S3)                       your computer: Docker, ROS 2 Jazzy
GET /api/studio/live  ─ ≤10 Hz ──▶  coconut_bridge ──▶ /joint_states ──▶ robot_state_publisher ──▶ RViz
GET /api/studio/pose  ◀── ≤5 Hz ──  coconut_bridge ◀── /coconut/joint_commands ◀── sliders (make drive)
```

- **`coconut_bridge`** (Python, rclpy) reads the robot's 8 servo angles over HTTP and publishes them as `sensor_msgs/JointState`. In drive mode it sends slider poses back, only when a slider moves and at most 5 times a second. Sliders left alone never fight the robot: a wave from its phone page still plays.
- **How fast?** On home Wi-Fi each reply from the robot takes 0.1–0.4 s, so the model updates about **3–5 times a second** (measured), not the 10 the bridge asks for. The bridge waits for each answer. Pushing data from the robot instead is what micro-ROS (stage 2) is for.
- **The trick that keeps the math simple:** each joint's zero is built into the URDF, so a joint's value is just the servo angle in radians. No sign flips, no per-leg offsets.
- **The angle math** ([`joint_map.py`](coconut_ros2/joint_map.py)) and **the fake robot** ([`fake_robot.py`](coconut_ros2/fake_robot.py)) have no ROS imports, so their tests run anywhere with plain `pytest`.

## 🗺️ What's in here

| Folder | What it holds |
| :--- | :--- |
| [`description/`](description/) | The robot model, `coconut.urdf.xacro` |
| [`meshes/`](meshes/) | The 3D-printed parts as STL files: Sesame's legs, and Oreo's body in `oreo/` (2.8 MB) |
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
- **After 15 min idle the robot goes into deep sleep** and stops answering: RViz freezes and the bridge warns. Press its RST button to wake it. Moving it resets the timer; just watching does not.
- **Feet sent through the pose API lift at most 165°** (the robot's own guard), even if a slider goes further.
- **In drive mode, don't press `Randomize`** in the slider window: it sends a random pose to the real robot. `Center` is safe: it puts the sliders back to the stand pose.
- **The browser desktop opens only on this computer** (`127.0.0.1`). The image fills in its VNC password by itself, so don't publish port 6080 to a network.

## 🧪 Tests

```bash
make test
```

That runs every test in the container (`colcon test` runs the same suite). Without Docker, `python3 -m pytest test/` runs the ones that need no ROS (Python 3.9 or newer). The model tests also run forward kinematics: in the stand pose, all four feet must sit at the same height in the four corners, and each joint must move its foot the right way. Each printed part must also sit on its own joints, so a mirrored part fails a test, and the hips must sit where Oreo's middle block holds their servos (82 × 76 mm apart). Each servo body must sit in the part that holds it, with its shaft on its joint's axis in every pose.

## 🛣️ Next

- **micro-ROS on the ESP32-S3**, so the robot speaks ROS 2 itself
- The robot's IMU (tilt) as a ROS topic

📓 How it got built, day by day (what broke, what I learned): [LOG.md](LOG.md)

## 📄 License

Apache-2.0, see [LICENSE.md](LICENSE.md). Except Oreo's printed parts in [`meshes/oreo/`](meshes/oreo/): CERN-OHL-S-2.0, see [meshes/oreo/README.md](meshes/oreo/README.md).
