# 📓 Dev log

A short diary of building Coconut in ROS 2: what I built, what broke, and what I learned. Newest entry first.

**New entry:** copy this, keep each line short.

```markdown
## YYYY-MM-DD: title
- **Built:**
- **Broke:**
- **Learned:**
- **Next:**
```

---

## 2026-12-12: Stage 2 design started (micro-ROS)
- **Built:** nothing yet. A design talk for micro-ROS on the ESP32-S3, so Coconut speaks ROS 2 itself instead of through the HTTP bridge.
- **Broke:** nothing yet.
- **Learned:** micro-ROS supports Jazzy, but not the newest ROS release (Lyrical). Docker on a Mac is fine for stage 1. A VM is only needed for multicast to other computers, Gazebo, or USB devices. micro-ROS over Wi-Fi (UDP 8888) into Docker needs an early test.
- **Next:** decide what stage 2 must give (faster control? IMU? walking with `/cmd_vel`?), then test UDP 8888 into the container.

## 2026-12-12: Real printed parts in RViz + `/record-move`
- **Built:** the RViz model now uses the real 3D-printed STL parts: Sesame legs on Oreo's body, in the print's colours (merged as PR #1). Re-recorded the real-robot wave GIF with the new model. Added `/record-move`, a Claude Code skill that records a real move as a GIF and checks the model showed every pose (PR #2). The session that built it reported 93 tests passing in the container.
- **Broke:** found while making `/record-move`: the firmware forgets the joined Wi-Fi after deep sleep, a Docker network can overlap a phone hotspot's subnet, and the container's screensaver blanks recordings.
- **Learned:** compare poses by order, not by time: on slow Wi-Fi the model lags up to a second. A test that each part sits on its own joints catches a mirrored part.
- **Next:** pin the repo on my GitHub profile.

## 2026-12-11: Stage 1 works on the real robot
- **Built:** in one day: the design and plan, `joint_map` (servo degrees ⇄ joint radians), a fake robot with the same web API, a Docker desktop with RViz in the browser, the URDF, and the bridge node (robot HTTP API ⇄ `/joint_states` and `/coconut/joint_commands`). Then tested it on the real Coconut over home Wi-Fi: read mode, wave and slider drive all work, no calibration needed. Renamed the repo to `coconut-ros2` and pushed it.
- **Broke:** the bridge only reached 3.3 Hz, with timeouts, so I raised the timeout to 1 s and wrote the real rate (3–5 Hz) in the README. A code review found 3 bugs: idle sliders could send poses nobody asked for, an infinite value crashed the node, and my README said `Center` puts the feet at 90° (it goes back to the stand pose).
- **Learned:** send a command only when it changes, not on every slider message. Check numbers with `math.isfinite` before converting. Polling `/live` doesn't keep the robot awake, but moving a servo does (servos relax after 30 s, deep sleep after 15 min). After the fixes and polish: 69 tests, 0 failures in `colcon test`.
- **Next:** the robot's real 3D parts in RViz.

## 2026-08-25: Started from a template
- **Built:** created this repo from Josh Newans' [`my_bot`](https://github.com/joshnewans/my_bot) ROS 2 template.
- **Broke:** nothing.
- **Learned:** nothing yet: the real work started in December.
- **Next:** turn it into Coconut.
