---
name: record-move
description: Record a GIF of Coconut's RViz model following the real robot through one move (wave, dance, walk...) that the user taps on the robot's phone page, and check that the model showed every pose the robot held. Use this whenever the real Coconut is switched on and the user wants to see, film, capture or check a move in RViz, make or re-record a real-robot GIF such as docs/media/rviz-real-wave.gif, or test `make robot` after changing the URDF, meshes, joint map, calibration or bridge, even if they only say "the robot is on, what now?" or "take another gif".
---

# Record a move

The user taps a move on Coconut's phone page; you record RViz following it live and check
the model against what the robot reported. Only the user sees the real robot, so the check
ends with asking them whether the model did the same thing.

**Read-only.** Everything here only reads `GET /api/studio/live`. Never use `make drive`
or `/api/studio/pose` in this skill: moving the robot is the user's job, on their phone.

## 1. Find the robot

Ask for the address the robot's Studio page shows under "Network" (home Wi-Fi or a phone
hotspot), or use `http://192.168.4.1` if this computer is on the robot's own `Coconut_Controller`
Wi-Fi. Check it from the host first:

```bash
curl -s -m 3 http://ROBOT_IP/api/studio/live
```

A JSON reply with `"pose":[8 angles]` means it's up. No reply: see "Robot not answering" below.

## 2. Container and live model

Work from the repo root of the **main checkout**. `compose.yaml` fixes the project name
`coconut-ros2` and port 6080, so a second checkout (a worktree) would fight over the same
container; there, use a copy of compose.yaml with another `name:` and port and `-f`.

```bash
docker compose up -d                       # if not running; desktop at http://127.0.0.1:6080/
docker compose exec -T -u ubuntu coconut curl -s -m 4 http://ROBOT_IP/api/studio/live
```

If the host gets a reply and the container doesn't, see "Docker network clash" below.

Start the live model in the background (`run_in_background`), unless `make robot` already
runs for this robot. Stop an older launch first, e.g. one following the fake robot:

```bash
docker compose exec -T -u ubuntu coconut pkill -INT -f "ros2 launch"   # only if one runs
make robot ROBOT=http://ROBOT_IP RUN="docker compose exec -T -u ubuntu coconut /ws/src/coconut_ros2/docker/ros.sh"
```

## 3. Record

Start the recorder in the background. Name the output after the move and the date:

```bash
docker compose exec -T -u ubuntu coconut /ws/src/coconut_ros2/docker/ros.sh \
  python3 /ws/src/coconut_ros2/.claude/skills/record-move/scripts/record_move.py \
  --robot http://ROBOT_IP --out /ws/src/coconut_ros2/.record-move/wave-2026-12-12
```

Its first line says `RECORDING` (or `NOT READY: ...` with the reason, exit code 2). Then tell
the user, briefly:
- tap **one** move on the phone page now, ideally within a few minutes: Coconut goes into
  deep sleep after 15 minutes idle;
- recording stops by itself 3 s after the robot is still (for moves that pause longer
  mid-way, rerun with `--still 6`);
- filming the real robot with a second phone at the same time makes the comparison easy.

Don't poll; the background task's notification arrives when the move is over.

## 4. Report

`.record-move/<name>/` on the host (gitignored) holds `move.gif`, `report.md`, the
robot's samples (`robot.csv`) and what the model was given (`joint_states.csv`).

1. Read `report.md` and show the user `move.gif` (SendUserFile, render).
2. Say what the robot did in plain words, using the report's pose list (which legs, roughly
   what angles), and whether the model showed every pose.
3. Ask whether the model did what the real Coconut did. You can't see the robot; they can.

The report names each held pose with a letter (S = the pose before the move) and lines up
the robot's order against the model's:

```
  robot: A B A B A B A B S
  model: A B A B A B S
The model skipped 2 of 9 poses ...
```

Matching by order, not by time, is deliberate: on a slow network the model shows a pose up to
a second late. One pose missed between two equal ones also hides the return, so one lost
swing counts as 2.

How to read it:
- **Every pose reached the model, user says it matches:** the model and the bridge are right.
- **Skipped poses, longest bridge gap > 0.5 s:** the network answered late (a phone hotspot
  often takes over 1 s). Not a model bug: home Wi-Fi is faster.
- **`CHECK: ... another order`:** shouldn't happen; look at `robot.csv` and `joint_states.csv`.
- **User says a leg looks wrong while the report shows the pose arrived:** the model or
  its calibration is off. Suspects, in order: `zero_offsets_deg` in `config/bridge.yaml`
  (a leg always off by the same few degrees), then the joint origins in
  `description/coconut.urdf.xacro`. Run `make test` (with the launch stopped, see below).
- **`WARNING: RViz did not move`:** RViz wasn't following this robot, or the `--crop` misses
  the 3D view (default `600x480+385+200` fits RViz's layout on the 1024x768 desktop).

Only if the user asks: copy the GIF into `docs/media/` (e.g. over `rviz-real-wave.gif`),
update the README caption, and commit. GIFs in the README are 480 px wide and under 0.5 MB.

## 5. Clean up

When the user is done with the robot, stop the live model:

```bash
docker compose exec -T -u ubuntu coconut pkill -INT -f "ros2 launch"
```

Leave the container running unless they ask (`make down`).

## Troubleshooting

**Robot not answering.** The firmware does not remember the home Wi-Fi it joined: after a
restart or its 15-minute deep sleep it only runs its own `Coconut_Controller` network. Ask
the user to press RST, join `Coconut_Controller` on the phone, open `http://192.168.4.1` →
Studio, join the network this computer is on (2.4 GHz, not a guest network), and read the
new address. `sesame-robot.local` may still resolve to an old address from a cache.

**Docker network clash.** If the host reaches the robot but the container times out, a Docker
network probably overlaps the robot's subnet (an iPhone hotspot is 172.20.10.x; Compose
networks use 172.17-172.31.x). List them:

```bash
for n in $(docker network ls -q); do docker network inspect $n --format '{{.Name}} {{range .IPAM.Config}}{{.Subnet}} {{end}}'; done
```

A network that belongs to another project is the user's to remove (`docker network rm NAME`,
Compose recreates it when that project starts again): tell them which one and why, and let
them run it.

**Black desktop with a floating logo.** The container's screensaver; the recorder turns it
off. To wake it by hand:
`docker compose exec -T -u ubuntu coconut env DISPLAY=:1 mate-screensaver-command --deactivate`.

**`make test` fails in `test_robot_offline_publishes_nothing`** while `make robot` or
`make fake` runs: they share a ROS domain. Stop the launch first.
