# Depth student (hurdle leaping) on the Go2

The `h40s_rr` policy is the quadjump depth student: 45 proprioceptive values with a
30-step history, plus a history of 30 head-camera depth frames → 12 joint-position
actions. It runs fully on board: the RealSense D435i on the Go2 feeds a small Python
sender, and `rl_real_go2` runs the policy with ONNX Runtime on the Jetson's CPU (about
1.5 ms per step on a laptop core; expect a few ms on the Orin, well inside the 20 ms
step). It does not use the VLA bridge.

```text
D435i --ROS 2 depth (Foxy)--> depth_sender_d435i.py --UDP 127.0.0.1:5570--> rl_real_go2 --rt/lowcmd--> motors
```

## What the policy expects

| | Value |
|---|---|
| Observation order | ang_vel, projected gravity, command (vx, vy, wz), joint_pos − default, joint_vel, last action (no scaling) |
| History | 30 × 45, oldest → newest, filled with the first observation at start |
| Depth image | 87 × 58 px, z-depth, square pixels (fx = fy = 45.84 px): 87° × 64.6° field of view |
| Depth encoding | 0.25 / clip(d, 0.25, 10) − 0.5; no reading = 10 m |
| Depth history | 30 frames, a new frame every 2 policy steps (25 Hz), filled with the first frame at start |
| Camera mount | 0.30 m ahead of and 0.10 m above the base centre, pitched 10–20° down (trained 15 ± 5°) |
| Command | vx 1.3–1.7 m/s on hurdle runs (0–2 m/s without a hurdle), vy = 0, \|wz\| ≤ 1 |
| Actions | joint target = default + 0.25 × action, kp 25, kd 0.5 |

The simulated camera was configured as 87° × 58°, but the renderer kept square pixels,
so the student was trained on 87° × 64.6° (measured from Isaac renders: a ray-cast with
square pixels reproduces them exactly). A D435 depth stream at 848 × 480 covers about
87° × 56.5°, so the top and bottom ~4 rows of the student's image are outside the real
camera's view. The sender fills them with the nearest edge row (`--outside edge`):
those bottom rows show the floor just ahead, and an empty (10 m) band there would look
like a drop.

## Build and check on the robot

The changes are C++ (`rl_sdk`, `rl_real_go2`) and need the usual rebuild:

```bash
cd ~/go2_onboard_deployment
./build.sh --cmake
```

Then, without connecting to the motors:

```bash
# model signature and the merged policy configuration
./cmake_build/bin/validate_policy_model policy/go2/h40s_rr/policy.onnx obs_history_depth 45 30 12
./cmake_build/bin/validate_policy_config go2 h40s_rr

# replay a recorded Isaac episode (a 33 cm leap) through this build's observation,
# history and depth code and the Jetson's ONNX Runtime; actions must match simulation
./cmake_build/bin/replay_policy_log go2 h40s_rr policy/go2/h40s_rr/replay_h33

# the sender's resampling, on a synthetic floor (needs only numpy)
python3 scripts/depth_sender_d435i.py --selftest
```

All four must pass before the policy runs on hardware.

## Run

Terminal 1: camera. Use the same environment as the camera service in the quadloco
VLA runbook, but stream the depth module only, full width (16:9), not aligned to colour
(alignment reprojects depth into the narrower RGB view).

This robot's D435i (serial 332522071606) is on a **USB 2.1** link, where the driver
rejects 848 × 480 at 30 fps. Use 480 × 270 at 30 fps; the driver's decimation halves it
to 240 × 136 (fx = fy = 121.5, 89.3° × 58.5°), still about 2.6 camera pixels per
student pixel. Measured on 2026-12-18: 30 Hz, 31 ms from capture to the ROS message,
38 ms (max 69) to the sender's UDP packet, 5.7 ms of sender processing. On a USB 3 link,
848 × 480 at 30 fps also works with the same sender.

```bash
source /opt/ros/foxy/setup.bash
source /home/unitree/cyclonedds_ws/install/setup.bash
source /home/unitree/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0

ros2 launch go2_depth_camera realsense_d435i.launch.py \
    depth_module.profile:=480,270,30 \
    enable_color:=false \
    align_depth.enable:=false \
    enable_sync:=false \
    pointcloud.enable:=false
```

The topics are `/d435i/depth/image_rect_raw` and `/d435i/depth/camera_info` (the node's
namespace is the camera name). They are best-effort: `ros2 topic echo` without
`--qos-profile sensor_data` shows nothing. Write each argument on one line or end lines
with `\`; a broken continuation runs the arguments as shell commands (that is where
files named `depth_module.profile:=640,480,15` etc. in the home directory came from).

Terminal 2: depth sender, in the same ROS environment as terminal 1:

```bash
cd ~/go2_onboard_deployment
python3 scripts/depth_sender_d435i.py --report_mount
```

It logs the camera's field of view, how much of the student's view it covers (87.9 % at
240 × 136) and the median window (sized automatically to one student pixel). Runs of up
to 8 missing pixels along a row are filled with the farther neighbour (`--fill_run`): the
D435 has a no-reading band at its left edge, several student pixels wide at hurdle
range, and the student was trained with only ~1 % isolated holes. With
the robot standing on open, flat floor, `--report_mount` prints the camera pitch and
height fitted to the floor every 2 s. Expect a pitch of 10–20° down and a height of about
0.43 m. If the pitch is outside 10–20°, adjust the mount before running the policy.
Every 5 s it also prints the frame rate and the capture-to-send latency.
`--dump frames.npy` saves 30 encoded frames for inspection.

Terminal 3: policy. Policy selection is as for the other policies:

```bash
cd ~/go2_onboard_deployment
RL_SAR_POLICY_CONFIG_NAME=h40s_rr ./cmake_build/bin/rl_real_go2 eth0
```

Every 10 s `rl_real_go2` prints `[DEPTH] <rate> Hz, capture-to-receive latency mean …`.
The student never saw camera latency in training (frames were at most 40 ms old), so
this latency is the main thing to note on the first runs.

Controls, set in `policy/go2/h40s_rr/config.yaml`:

- `0` to get up, then `1` for policy mode. The policy runs from then on, also with the
  stick centred (it stands at zero command).
- Left stick forward: vx = 1.7 × stick (no backward or sideways command).
- Right stick: yaw rate up to 0.5 rad/s. Nothing holds the heading for you: in training
  Isaac's heading controller generated the yaw command, so steer to keep it straight.
- The command is rate-limited (`command_rate_limit`, 0.75 m/s²): a full stick takes 2 s
  to reach 1.5 m/s, and releasing the stick ramps down over 2 s.
- `9` to get down; `P` / L1+X for passive.

Why the ramp and no zero-command hold: the student was trained on constant commands only
(each episode keeps one command, and episodes end at the finish line), so it never learned
to change speed abruptly. In Gazebo (2026-12-21), a step from 1.5 m/s to 0 flipped it within
1 s, both with `hold_zero_command` (which snaps the legs to the standing pose at speed) and
without it. With a 2 s ramp it stops and stands every time.
## Gazebo first (development computer)

Build the ROS workspace once (`./build.sh robot_msgs robot_joint_controller go2_description rl_sar`),
then in three terminals:

```bash
# 1. Gazebo with the student's camera (0.30 m ahead, 0.10 m up, 15° down) and a 20 cm hurdle 3 m ahead
./scripts/run_gazebo_go2.sh depth_camera:=true world:=hurdle      # world:=earth for flat ground
# 2. the same depth sender as on the robot, on the Gazebo topics
source /opt/ros/humble/setup.bash
python3 scripts/depth_sender_d435i.py --report_mount \
  --depth_topic /d435i_sim/camera/depth/image_raw --info_topic /d435i_sim/camera/depth/camera_info
# 3. the policy
RL_SAR_POLICY_CONFIG_NAME=h40s_rr ./scripts/run_rl_sim_go2.sh
```

`--report_mount` should print about 15° pitch and 0.42 m height once the robot stands. In
`rl_sim`, `0` gets up, `1` starts the policy, `W`/`S` change vx by 0.05 (keyboard maximum
1.0); for 1.5 m/s press `N` (navigation mode) and publish `/cmd_vel`. `rl_sim` prints
`[DEPTH] ... Hz` every 10 s. Without the sender the policy sees a blank (far) view, with a
warning: useful only as a blind check.

## Safety behaviour

- **Depth watchdog:** in policy mode the robot drops to damping (passive) whenever the
  newest depth frame was captured more than `depth_max_age_s` (0.20 s) ago. Entering
  policy mode fails if no fresh frame has arrived (the start-up validation reads one).
- **Policy step errors:** an error during a policy step (for example a wrong frame size)
  also switches to damping instead of ending the process.
- **Policy safety limits:** `real_policy_safety_enabled` is on, with limits loosened for
  leaps (the trajopt references reach 35° pitch and 7 rad/s): tilt 55°, angular speed
  12 rad/s, and joint tracking error 1.0 rad for 0.2 s.

Damping at running speed means the robot falls, so test in stages:

1. Robot hanging or held: policy mode with a small command, the camera seeing open floor.
2. On the ground, low speed (stick slightly forward), no hurdle, open floor ahead.
3. Full speed (1.3–1.7 m/s) without a hurdle: at least 3 m of runway and 3 m to stop.
4. A low hurdle (15 cm, as in training: 1 m wide, 15 cm deep, solid), started 2–4 m
   before it, then higher ones.

## Depth packet (loopback UDP, port 5570, `RL_SAR_DEPTH_PORT` to change)

Native byte order (little-endian on the Jetson):

| Offset | Type | Value |
|---|---|---|
| 0 | char[4] | `QDEP` |
| 4 | uint8 | version 1 |
| 5 | uint8[3] | reserved |
| 8 | uint32 | sequence number |
| 12 | uint16 | height (58) |
| 14 | uint16 | width (87) |
| 16 | int64 | capture time, CLOCK_MONOTONIC ns |
| 24 | float32[h × w] | encoded depth, row-major, row 0 = top |

The capture time is the frame's ROS header stamp, converted to the monotonic clock.

## Updating the policy

```bash
# in quadjump (Isaac Lab environment)
python scripts/dagger/export_student.py --ckpt logs/dagger/<run>/student_7999.pt \
    --out_dir ~/go2_ws/go2_onboard_deployment/policy/go2/<name>
python scripts/dagger/record_replay_log.py --student logs/dagger/<run>/student_7999.pt --hurdle 0.33 \
    --out ~/go2_ws/go2_onboard_deployment/policy/go2/<name>/replay_h33 --headless --enable_cameras
```

Then copy `config.yaml` from `h40s_rr`, and rerun the checks above.
