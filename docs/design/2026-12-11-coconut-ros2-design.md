# Coconut in ROS 2, stage 1: design

Date: 2026-12-11 · Status: approved and built (stage 1 is on `main`)

## Why

Coconut is an 8-servo quadruped (a build of the open-source [Sesame Robot](https://github.com/dorianborian/sesame-robot)), with firmware in [coconut-quadruped](https://github.com/Notahuman1998/coconut-quadruped). It has no ROS 2 yet. Stage 1 brings it into ROS 2 the fastest safe way: a 3D model in RViz that moves with the real robot, and sliders that move the real robot. Stage 2 (later, its own design) puts micro-ROS on the robot's ESP32-S3.

**Success:** someone clones the repo, runs one command, and sees Coconut in RViz moving, either with the real robot or with a fake one.

## Goals

1. ROS 2 **Jazzy** package `coconut_ros2` (this repo, renamed from `my_bot` to `coconut-ros2`).
2. **Model:** URDF (xacro) with a body and 4 legs, 2 revolute joints per leg (8 joints), shown in RViz. Simple boxes first.
3. **Bridge node** (Python, rclpy), on the laptop:
   - **Read:** polls `GET /api/studio/live`, publishes `/joint_states` (8 joints, radians).
   - **Write:** subscribes to a command topic and sends `GET /api/studio/pose?a=…`, so RViz sliders move the real robot.
4. **Fake robot:** a small HTTP server that answers the same two URLs, so the whole thing runs without hardware (for visitors, and for testing).
5. **Docker:** `docker compose up`, then RViz is in a browser tab (noVNC desktop). Must run on an Apple Silicon Mac (arm64) and on a Linux PC.
6. **README:** short map plus links, like coconut-quadruped's, with a GIF of RViz next to the real robot.

## Non-goals (stage 1)

micro-ROS, any firmware change, Gazebo, ros2_control, walking or IK in ROS, IMU topic, odometry, real 3D-print meshes (planned right after stage 1).

## Anti-goals

- Anything that gets around the robot's own angle clamps and could stall a servo.
- A setup that only works on one Mac.
- Hiding what is real: the joint states are **commanded** angles. MG90S servos give no position feedback. The README says so.

## Facts the build relies on

From coconut-quadruped `main` (`include/config.h`, `include/studio/studio-api.h`, `docs/robotics-math.md`):

- `GET /api/studio/live` returns JSON with `"pose":[8 ints]`, degrees, in channel order **CH0..CH7 = R1 R2 L1 L2 R4 R3 L3 L4**.
- `GET /api/studio/pose?a=a0,…,a7` sets all 8. The robot clamps each channel and glides (at least 250 ms, 3 ms per degree). It answers HTTP during gaits too (`delayWithFace()` calls `server.handleClient()`).
- Channel meaning:

  | CH | Name | Joint | Stand | Range (notes) |
  |---|---|---|---|---|
  | 0 | R1 | front-right hip | 135 | 90 sideways … 175 forward |
  | 1 | R2 | rear-right hip | 45 | 5 backward … 90 sideways |
  | 2 | L1 | front-left hip | 45 | 5 forward … 90 sideways |
  | 3 | L2 | rear-left hip | 135 | 90 sideways … 175 backward |
  | 4 | R4 | rear-right foot | 0 | 0 = down |
  | 5 | R3 | front-right foot | 180 | 180 = down |
  | 6 | L3 | front-left foot | 0 | 0 = down |
  | 7 | L4 | rear-left foot | 180 | 180 = down |

- Frames (robotics-math.md): body X forward, Y left, Z up. Hips at (±L/2, ±W/2, 0). Hip joint = yaw about Z. Foot joint = pitch, axis horizontal and turning with the hip.
- After 30 s idle the robot cuts servo power (`SERVO_IDLE_RELAX_MS`). The angles it reports stay the same, so the model keeps standing while the real robot slumps. README note.
- Network: by default the robot is its own Wi-Fi access point at `192.168.4.1`. A Mac on that network has no internet, so pull the Docker images first. The robot can also join home Wi-Fi; then use its IP (`.local` names don't resolve inside Docker). The robot address is a launch argument.

## Approaches considered

| | Approach | Trade-off | Decision |
|---|---|---|---|
| A | Laptop bridge over the existing HTTP API | Zero firmware change, first win fast, testable with a fake robot. Polling (about 10 Hz), one extra hop. | **Chosen for stage 1** |
| B | micro-ROS on the ESP32-S3 | Native ROS topics at the robot's 50 Hz, strongest embedded result. Firmware change, library build, agent, slower first win. | Stage 2 |

Where ROS 2 runs: **Docker with a browser desktop** (chosen: same everywhere, the official micro-ROS agent image fits in later) over RoboStack (native Mac, but less standard) and an Ubuntu VM in UTM (heavy).

## Decided

ROS 2 Jazzy · Docker + noVNC · repo `coconut-ros2`, package `coconut_ros2` · boxes first, meshes later · read first, then write · firmware untouched.

## Build order (each step ends in something you can see)

1. Docker up: empty RViz in a browser tab.
2. Box model: `joint_state_publisher_gui` sliders bend the legs in RViz.
3. Fake robot + bridge (read): the model moves from fake data.
4. Real robot (read): the model follows the real Coconut. Record the GIF.
5. Write: sliders move the real robot.
6. README, secret check, rename the repo, push.

## Left to the builder

- **Dimensions** (body L and W, leg link lengths): from the upstream Sesame CAD (`hardware/cad/Sesame-ESP32-v122.step`, Apache-2.0), checked with a ruler on Coconut.
- **Angle mapping:** `joint_rad = sign × (servo_deg − zero_deg) × π/180`, with `sign` and `zero_deg` per channel in one YAML file, so calibration is data, not code. Pick zeros so the URDF's default pose is easy to read. Check each sign by commanding a known pose on the real robot. Pure function, unit-tested.
- **Write path:** the sliders must not publish on `/joint_states` (the bridge owns it). Remap them to a command topic (e.g. `/coconut/joint_commands`, `sensor_msgs/JointState`). Send to the robot at most about 5 Hz and only when something changed. The robot's clamps stay the last guard.
- **Robustness:** on timeout or bad JSON, log a warning, keep running, publish nothing new.
- **Docker image:** any Jazzy desktop + noVNC base with arm64 builds.
- **Package layout:** keep the `ament_cmake` package from the template and install the Python nodes as scripts, or split into two packages. Pick the simplest that builds.
