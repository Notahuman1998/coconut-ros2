# Coconut in ROS 2, stage 1: implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A ROS 2 Jazzy package `coconut_ros2` that shows Coconut in RViz, moves the model from the real (or a fake) robot's HTTP API, and lets RViz sliders move the real robot.

**Architecture:** A ROS-free Python core (`joint_map.py`, `fake_robot.py`) does the angle math and mimics the robot's API, so it is unit-tested on the Mac with plain pytest. A thin rclpy node (`bridge_node.py`) polls `GET /api/studio/live` and sends `GET /api/studio/pose`. Everything ROS runs in one Docker container with a noVNC desktop.

**Tech Stack:** ROS 2 Jazzy, rclpy, xacro, robot_state_publisher, joint_state_publisher_gui, RViz 2, Python stdlib (`urllib`, `http.server`, `json`), pytest, Docker (`tiryoh/ros2-desktop-vnc:jazzy`, arm64 + amd64).

**Spec:** [`2026-12-11-coconut-ros2-design.md`](2026-12-11-coconut-ros2-design.md)

## Global Constraints

- ROS 2 **Jazzy** (micro-ROS for PlatformIO supports humble/jazzy/kilted/rolling, not Lyrical, so stage 2 needs Jazzy).
- Package `coconut_ros2`, `ament_cmake` build type, Python installed with `ament_cmake_python`. GitHub repo `coconut-ros2`.
- Joint names = firmware channel names, in channel order: `R1 R2 L1 L2 R4 R3 L3 L4` (CH0..CH7).
- **Joint value = servo angle in radians** (no sign flips). Optional per-channel `zero_offsets_deg` parameter: `rad = (deg − zero) × π/180`. This is the convention of [lukehollis/sesame-ml](https://github.com/lukehollis/sesame-ml) `src/sesame_ml/assets/urdf/sesame.urdf` @ `a3910f67b4ae` (Apache-2.0), whose joint origins bake in the zero offsets.
- Coconut limits (from `include/config.h`): `MIN_DEG = 90,5,5,90,0,0,0,0`, `MAX_DEG = 175,90,90,175,180,180,180,180`. `STAND_POSE_DEG = 135,45,45,135,0,180,0,180`.
- Robot API: `GET /api/studio/live` → `{"padConnected":…,"lastButton":…,"lastAgoMs":…,"cmd":…,"pose":[8 ints]}`. `GET /api/studio/pose?a=a0,…,a7` → 200 + live JSON, or 400 `{"error":"need 8 angles"}` when fewer than 8 values. Non-numbers count as 0, extra values are ignored, the result is clamped.
- Default robot URL `http://192.168.4.1`. Fake robot URL `http://127.0.0.1:8080`.
- Command topic `/coconut/joint_commands` (`sensor_msgs/JointState`). Sends to the robot at most `command_hz = 5.0`, only when the target changed.
- The firmware repo is never touched. No Wi-Fi passwords in this repo.
- Commits: name `NotahumanSs`, noreply email (already set), trailer `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`. **Always `git add` explicit paths**: the working tree has stray untracked folders (`ESD2026/`, `coconut-publish/`, …) that must never be committed.
- Credit sesame-ml (kinematics numbers) and Sesame Robot (design) in the xacro header and the README.

## Review Focus

1. **Starting drive mode must not jerk the robot.** The sliders start at the stand pose (`zeros` parameter), and a command equal to the robot's last known pose sends nothing. Test in Task 5.
2. **Robot unreachable or Wi-Fi drops.** The bridge keeps running, warns at most once every 5 s, publishes nothing new, and resumes when the robot is back. Test in Task 5.
3. **Out-of-range or NaN command values** are clamped or ignored before anything is sent. Test in Task 3.
4. **Partial or unknown joint names in a command:** missing joints keep the current angle, unknown names are ignored. Test in Task 3.
5. **Malformed `/live` replies** (no `pose`, 7 values, HTML error page) raise `ValueError` in the parser, never crash the node. Test in Task 3.

---

### Task 1: Rename the package and get RViz in a browser tab

**Files:**
- Modify: `package.xml`, `CMakeLists.txt`, `launch/rsp.launch.py` (`my_bot` → `coconut_ros2`)
- Delete: `worlds/empty.world`, `config/empty.yaml`, `description/robot.urdf.xacro` (template placeholders)
- Create: `docker/Dockerfile`, `compose.yaml`, `.dockerignore`, `coconut_ros2/__init__.py`

**Interfaces:**
- Produces: container service `coconut`, workspace `/ws` (package mounted at `/ws/src/coconut_ros2`), `DISPLAY` set to the VNC display, noVNC at `http://127.0.0.1:6080/`. Command pattern for later tasks: `docker compose exec coconut bash -lc 'source /ws/install/setup.bash && <cmd>'`.

- [ ] **Step 1:** Fill in `package.xml`: name `coconut_ros2`, version `0.1.0`, a one-line description, maintainer `NotahumanSs` with the noreply email from `git config user.email`, license `Apache-2.0`, `buildtool_depend` `ament_cmake` + `ament_cmake_python`, `exec_depend` `rclpy sensor_msgs robot_state_publisher joint_state_publisher_gui xacro rviz2`, `test_depend` `python3-pytest`. Drop the `ament_lint_*` deps.
- [ ] **Step 2:** `CMakeLists.txt`: project `coconut_ros2`, `find_package(ament_cmake_python REQUIRED)`, `ament_python_install_package(${PROJECT_NAME})`, install `config description launch rviz` to `share/${PROJECT_NAME}`, `install(PROGRAMS scripts/coconut_bridge scripts/fake_robot DESTINATION lib/${PROJECT_NAME})` (add the install lines as the files appear in later tasks, so each task builds). Remove the lint block and the `worlds` install.
- [ ] **Step 3:** `docker/Dockerfile` `FROM tiryoh/ros2-desktop-vnc:jazzy`, apt-install `ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui python3-pytest`. `compose.yaml`: build from `docker/Dockerfile`, ports `6080:80`, `shm_size: 512m`, `security_opt: [seccomp=unconfined]`, mount `.` at `/ws/src/coconut_ros2`. `.dockerignore` as an allowlist (ignore `*`, then allow `docker/`), so stray folders never reach the image.
- [ ] **Step 4:** Pull the image first (`docker compose build`): the Mac has no internet while it is on the robot's Wi-Fi. Start Docker Desktop if the daemon is down (`open -a Docker`).
- [ ] **Step 5: Verify.** `docker compose up -d`, then `colcon build --symlink-install` in `/ws`, then `ros2 pkg prefix coconut_ros2` prints a path. `rviz2` started through the exec pattern shows up in `http://127.0.0.1:6080/` (check with a Browser-pane screenshot).
- [ ] **Step 6: Commit** the renamed template files and the Docker files.

### Task 2: Box model of Coconut in RViz

**Files:**
- Create: `description/coconut.urdf.xacro`, `launch/view.launch.py`, `rviz/coconut.rviz`, `test/test_urdf.py`
- Modify: `launch/rsp.launch.py` (load `coconut.urdf.xacro`)

**Interfaces:**
- Consumes: Task 1 container.
- Produces: `rsp.launch.py` (includable, publishes `robot_description` and TF), root link `base_link`, joints `R1…L4`, foot frames `r3_foot r4_foot l3_foot l4_foot`.

- [ ] **Step 1: Write the failing test** `test/test_urdf.py` (runs in the container: needs `xacro`):

```python
def test_joints_are_the_eight_servos_in_channel_order(): ...
    # revolute joint names == ["R1","R2","L1","L2","R4","R3","L3","L4"]
def test_limits_match_coconut_clamps():
    # MIN_DEG / MAX_DEG copied into the test from Global Constraints (joint_map.py comes in Task 3)
    # for each channel: lower == radians(MIN_DEG[i]), upper == radians(MAX_DEG[i]), abs tol 1e-6
def test_root_link_is_base_link(): ...
```

- [ ] **Step 2:** Run `python3 -m pytest test/test_urdf.py -v` in the container. Expected: FAIL (file missing).
- [ ] **Step 3:** Write `coconut.urdf.xacro`. Copy the joint `origin`, `axis` (`0 0 -1`), parent/child chain and foot frames **verbatim** from the pinned sesame-ml URDF, but rename `base` → `base_link`. Use Coconut's limits (Global Constraints), not sesame-ml's. Visuals are simple shapes built from sesame-ml's collision primitives (base box, hip and shin cylinders, foot spheres), with two colours. A `leg` macro is welcome if the values stay the same. Header comment credits sesame-ml and Sesame Robot.
- [ ] **Step 4:** Run the test again. Expected: PASS. Also `xacro description/coconut.urdf.xacro > /tmp/c.urdf && check_urdf /tmp/c.urdf` prints no errors.
- [ ] **Step 5:** `view.launch.py`: include `rsp.launch.py`, start `joint_state_publisher_gui` with parameter `zeros` = stand pose in radians per joint, start `rviz2 -d rviz/coconut.rviz` (fixed frame `base_link`, RobotModel + TF displays).
- [ ] **Step 6: Verify visually.** Launch `view.launch.py`. The browser tab shows Coconut standing: four legs splayed at 45°, feet down. Moving the `R3` slider lifts the front-right foot. If a leg looks wrong, the copied origins are wrong: fix them, never add offsets.
- [ ] **Step 7: Commit.**

### Task 3: `joint_map.py`, the angle math (ROS-free)

**Files:**
- Create: `coconut_ros2/joint_map.py`, `test/test_joint_map.py`

**Interfaces:**
- Produces:
  - `CHANNEL_NAMES: tuple[str, ...]`, `STAND_POSE_DEG`, `MIN_DEG`, `MAX_DEG: tuple[int, ...]`
  - `parse_live(body: str | bytes) -> list[int]` (raises `ValueError`)
  - `clamp_deg(pose_deg: Sequence[float]) -> list[int]` (round, then clamp per channel)
  - `deg_to_rad(pose_deg: Sequence[float], zero_offsets_deg: Sequence[float] = (0.0,) * 8) -> list[float]`
  - `command_to_deg(names: Sequence[str], positions: Sequence[float], current_deg: Sequence[int], zero_offsets_deg: Sequence[float] = (0.0,) * 8) -> list[int]`
  - `pose_query(pose_deg: Sequence[int]) -> str` (returns `"a=135,45,45,135,0,180,0,180"` for the stand pose)

- [ ] **Step 1: Write the failing tests** (run on the Mac: `python3 -m pytest test/test_joint_map.py -v`):

```python
def test_parse_live_reads_pose():
    body = '{"padConnected":false,"lastButton":"","lastAgoMs":999999,"cmd":"","pose":[135,45,45,135,0,180,0,180]}'
    assert parse_live(body) == [135, 45, 45, 135, 0, 180, 0, 180]
@pytest.mark.parametrize("bad", ['{"cmd":""}', '{"pose":[1,2,3,4,5,6,7]}', '<html>500</html>', '{"pose":[1,2,3,4,5,6,7,"x"]}'])
def test_parse_live_rejects_bad_replies(bad):
    with pytest.raises(ValueError): parse_live(bad)
def test_deg_to_rad_stand():
    assert deg_to_rad([135]+[0]*7)[0] == pytest.approx(2.35619449)
def test_zero_offset_shifts_angle():
    assert deg_to_rad([100]+[0]*7, [10]+[0]*7)[0] == pytest.approx(math.radians(90))
def test_command_round_trip_is_exact():
    rad = deg_to_rad(STAND_POSE_DEG)
    assert command_to_deg(CHANNEL_NAMES, rad, [0]*8) == list(STAND_POSE_DEG)
def test_command_clamps_to_coconut_limits():
    assert command_to_deg(["R1"], [math.radians(200)], STAND_POSE_DEG)[0] == 175
def test_command_ignores_nan_and_unknown_names():
    assert command_to_deg(["R1", "tail"], [float("nan"), 1.0], STAND_POSE_DEG) == list(STAND_POSE_DEG)
def test_command_keeps_missing_joints():
    out = command_to_deg(["R3"], [math.radians(120)], STAND_POSE_DEG)
    assert out == [135, 45, 45, 135, 0, 120, 0, 180]
def test_pose_query_stand():
    assert pose_query(STAND_POSE_DEG) == "a=135,45,45,135,0,180,0,180"
```

- [ ] **Step 2:** Run them. Expected: FAIL (`ModuleNotFoundError`).
- [ ] **Step 3:** Implement `joint_map.py` with exactly the signatures above. stdlib only (`json`, `math`).
- [ ] **Step 4:** Run them. Expected: all PASS.
- [ ] **Step 5: Commit.**

### Task 4: Fake robot (ROS-free)

**Files:**
- Create: `coconut_ros2/fake_robot.py`, `scripts/fake_robot`, `test/test_fake_robot.py`
- Modify: `CMakeLists.txt` (install `scripts/fake_robot`)

**Interfaces:**
- Consumes: `joint_map` constants and `clamp_deg`.
- Produces:
  - `demo_pose(t: float) -> list[int]` (slow sine around the stand pose, always within limits)
  - `class FakeRobot(demo: bool = True)` with `live_json(now: float | None = None) -> dict` and `handle_pose(query: str) -> tuple[int, dict]`
  - `make_server(robot: FakeRobot, host: str = "127.0.0.1", port: int = 0) -> ThreadingHTTPServer`
  - `main(argv: list[str] | None = None) -> None`, CLI `--host` (default `127.0.0.1`), `--port` (default `8080`), `--no-demo`. `scripts/fake_robot` calls `main()`.

- [ ] **Step 1: Write the failing tests** (Mac, plain pytest; start `make_server` on port 0 in a thread, call it with `urllib`):

```python
def test_live_returns_stand_pose_without_demo(): ...   # GET /api/studio/live -> pose == STAND_POSE_DEG
def test_demo_pose_stays_inside_limits():
    for t in [i * 0.1 for i in range(200)]:
        assert all(MIN_DEG[i] <= a <= MAX_DEG[i] for i, a in enumerate(demo_pose(t)))
def test_demo_pose_moves():
    assert demo_pose(0.0) != demo_pose(1.0)
def test_pose_sets_and_clamps():  # GET /api/studio/pose?a=200,45,45,135,0,120,0,180
    # -> 200, live pose == [175,45,45,135,0,120,0,180], cmd == "studio_pose", demo stops
def test_pose_with_seven_values_is_400_and_keeps_state():
    # -> 400 {"error":"need 8 angles"}; live pose unchanged
def test_pose_non_numbers_count_as_zero_then_clamp():
    # a=x,45,45,135,0,180,0,180 -> pose[0] == 90 (0 clamped to R1's min)
def test_unknown_path_is_404(): ...
```

- [ ] **Step 2:** Run them. Expected: FAIL.
- [ ] **Step 3:** Implement with `http.server.ThreadingHTTPServer`, stdlib only. The server never logs each request (override `log_message`).
- [ ] **Step 4:** Run them. Expected: all PASS.
- [ ] **Step 5: Commit.**

### Task 5: Bridge node and launch file

**Files:**
- Create: `coconut_ros2/bridge_node.py`, `scripts/coconut_bridge`, `launch/bridge.launch.py`, `config/bridge.yaml`, `test/test_bridge_node.py`
- Modify: `CMakeLists.txt` (install `scripts/coconut_bridge`)

**Interfaces:**
- Consumes: everything from `joint_map`, `FakeRobot` + `make_server` for the test, `rsp.launch.py`.
- Produces:
  - `class CoconutBridge(rclpy.node.Node)`, node name `coconut_bridge`. Parameters: `robot_url` (str, `http://192.168.4.1`), `poll_hz` (`10.0`), `timeout_s` (`0.5`), `command_hz` (`5.0`), `zero_offsets_deg` (8 × `0.0`). Publishes `/joint_states`, subscribes `/coconut/joint_commands`.
  - `poll_once() -> bool` (True if a JointState was published), `send_pending() -> bool` (True if a pose was sent). The timers call these.
  - `main(args=None) -> None`, wrapped by `scripts/coconut_bridge`.
  - `bridge.launch.py` arguments: `robot_url`, `fake` (`false`), `drive` (`false`).

- [ ] **Step 1: Write the failing tests** (container only: `pytest.importorskip("rclpy")`. Each test starts a `FakeRobot(demo=False)` server on port 0 and a `CoconutBridge` pointed at it, then spins with `rclpy.spin_once` instead of waiting for timers):

```python
def test_poll_publishes_eight_joints_in_radians():
    # poll_once() is True; received JointState.name == CHANNEL_NAMES; position[0] == approx(radians(135))
def test_command_reaches_robot():
    # publish JointState(name=["R3"], position=[radians(120)]); send_pending() is True; fake live pose[5] == 120
def test_command_equal_to_current_pose_sends_nothing():
    # after one poll_once(), publish the stand pose; send_pending() is False
def test_unchanged_command_is_sent_once():
    # same command twice -> first send_pending() True, second False
def test_robot_offline_does_not_raise():
    # bridge pointed at a closed port: poll_once() is False, no exception; server started later -> poll_once() True
```

- [ ] **Step 2:** Run `python3 -m pytest test/test_bridge_node.py -v` in the container. Expected: FAIL.
- [ ] **Step 3:** Implement `bridge_node.py`. Use `urllib.request` with `timeout_s`. On any HTTP/JSON error: `self.get_logger().warning(..., throttle_duration_sec=5.0)`, return False. Send rule: target = `command_to_deg(names, positions, last_known_pose)`; send only if target ≠ (last sent, or the last polled pose if nothing was sent yet).
- [ ] **Step 4:** Run the tests. Expected: all PASS.
- [ ] **Step 5:** `bridge.launch.py`: include `rsp.launch.py`, start `coconut_bridge` with `config/bridge.yaml`. `fake:=true` also starts the `fake_robot` executable and defaults `robot_url` to `http://127.0.0.1:8080`. `drive:=true` starts `joint_state_publisher_gui` (stand `zeros`) remapped `joint_states → /coconut/joint_commands`. Always starts RViz with `rviz/coconut.rviz`.
- [ ] **Step 6: Verify.** `ros2 launch coconut_ros2 bridge.launch.py fake:=true`: `ros2 topic hz /joint_states` shows about 10 Hz, and the browser tab shows the model moving on its own. With `fake:=true drive:=true`, moving a slider moves the model (round trip through the fake robot).
- [ ] **Step 7: Commit.**

### Task 6: Real robot (with the user next to Coconut)

**Files:** possibly `config/bridge.yaml` (zero offsets, if a leg is off).

- [ ] **Step 1:** Images already built (Task 1). The user powers Coconut, puts it on the floor, and joins the `Coconut_Controller` Wi-Fi themselves.
- [ ] **Step 2: Read.** `curl -s http://192.168.4.1/api/studio/live` from the Mac returns JSON. Then `bridge.launch.py` (default URL): the model matches the real pose. Trigger `wave` from the robot's web page: the model waves too.
- [ ] **Step 3: Check each leg.** Compare model and robot per leg. A constant offset goes into `zero_offsets_deg`. A mirrored leg means a wrong copied origin (fix in the xacro).
- [ ] **Step 4: Write.** `drive:=true`: one slider at a time, small moves. Each joint moves the matching real servo the matching way.
- [ ] **Step 5:** The user records a short phone video, RViz next to the robot, for the README GIF (`docs/media/`).
- [ ] **Step 6: Commit** any calibration change.

### Task 7: README, secret check, rename, push

**Files:**
- Modify: `README.md` (replace the template text), `LICENSE.md` (keep, Apache-2.0)
- Create: `docs/media/` (GIF/screenshot)

- [ ] **Step 1:** README in coconut-quadruped's style: one-line pitch + GIF; a "What's in here" map (table of folders); quick start with copy-paste blocks (`docker compose up -d`, open `http://127.0.0.1:6080/`, fake robot, real robot, drive mode); "How it works" (one diagram line: robot HTTP → bridge → `/joint_states` → RViz); honest notes (commanded not measured angles, 30 s idle relax, Mac has no internet on the robot Wi-Fi); credits; "Next: micro-ROS on the ESP32-S3".
- [ ] **Step 2: Secret check.** `git grep -n -i -E 'pass|ssid|token|key|@gmail'` on tracked files and `git log -p | grep -i -E 'pass|token'` find nothing sensitive. Run the Mac test suite one last time.
- [ ] **Step 3:** Ask the user: pull request or direct merge into `main` (superpowers:finishing-a-development-branch).
- [ ] **Step 4:** Rename on GitHub (`gh repo rename coconut-ros2 -R Notahuman1998/my_bot`), update the description, `git remote set-url origin https://github.com/Notahuman1998/coconut-ros2.git`, push.
- [ ] **Step 5: Verify.** The repo page renders the README and GIF. `gh repo view Notahuman1998/coconut-ros2` works.
