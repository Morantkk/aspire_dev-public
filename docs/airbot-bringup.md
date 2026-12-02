# AIRBOT bring-up test plan

This is the procedure to take the bimanual AIRBOT Play station from a fresh
checkout to a first agent task. A person or a coding agent can follow it.
[Real AIRBOT Play](airbot-real.md) is the reference for how the parts work.

Do the stages in order. Do not start a stage before the previous one passed.

## Rules

1. **Human gates.** A step marked **[HUMAN]** needs a person at the robot. An
   agent must stop, tell the person what to do or check, and wait for the answer.
   Every stage that moves hardware starts with a human gate.
2. **Pass lines.** The check commands end with a line such as `JOG PASS` or
   `JOG FAIL`. A stage passes only when every listed check passes.
3. **On failure, stop.** Do not retry a motion command with larger values, and do
   not edit safety limits (`MAX_TARGET_STEP_RAD`, `STATE_TIMEOUT_S`, joint
   limits) to make a check pass. Record the output and find the cause first.
4. **One owner.** Start each service once. Do not start a second arm server,
   vendor runtime or camera owner for the same station.
5. **Stopping.** `Ctrl+C` in an arm-server terminal stops the bridge; the vendor
   runtime keeps holding the arm. `pixi run -e ros2 vendor-down` parks the arms
   and powers them down. The person at the robot keeps the hardware emergency
   stop within reach during every motion stage.
6. **Report.** Write results to `bringup-reports/<YYYYMMDD>.md`: for each stage
   the commands run, the pass/fail lines, measured numbers, and any file changed.
   Code fixes go in separate commits with an English message.

Long-running commands (`vendor-up`, `arm-server`, `system2`, `providers-up`)
each need their own terminal, or `tmux` window, and stay running.

## Stage 0: host

Purpose: the host has what the later stages need.

```bash
pixi --version
docker ps
ip -br link | grep -i can          # expect two CAN interfaces, state UP
nvidia-smi --query-gpu=name,memory.total --format=csv
lsusb | grep -i realsense           # expect three devices
```

Pass:

- `pixi` and `docker` work without `sudo`.
- Two CAN interfaces are UP. Their names (`can0`, `can1`) follow USB
  enumeration order and can swap after a reboot or replug; nothing below
  depends on them. Arms are identified by their serial numbers.
- Three RealSense cameras are listed.
- A GPU is listed (needed from stage 9).

If a CAN interface is missing, a person must bind it (root is needed); this
repository does not do that.

## Stage 1: install and off-robot tests

Purpose: the software works before any hardware is used.

```bash
pixi install
pixi install -e ros2
pixi run -e ros2 build-msgs
pixi run test-airbot
```

Pass: `build-msgs` reports `2 packages finished`; `test-airbot` reports
`20 passed` (one test is skipped if `fastapi` is absent; that is also a pass).

## Stage 2: dry run without arms

Purpose: the ROS 2 bridge, the arm servers and the checks work on this host.
The vendor runtime must **not** be running in this stage.

Terminal A, B, C:

```bash
pixi run -e ros2 fake-vendor --station airbot-example
pixi run -e ros2 arm-server left  --station airbot-example
pixi run -e ros2 arm-server right --station airbot-example
```

Terminal D:

```bash
pixi run -e ros2 ros-check --station airbot-example
pixi run bringup server-check --station airbot-example
pixi run bringup jog --station airbot-example --arm left --joint 6 --delta 0.1 --confirm-motion
pixi run bringup gripper --station airbot-example --arm right --confirm-motion
pixi run bringup sweep --station airbot-example --arm left --joint 2 --amplitude -0.3 --confirm-motion
```

Pass: `ROS-CHECK PASS`, `SERVER-CHECK PASS`, `JOG PASS`, `GRIPPER PASS`,
`SWEEP PASS`.

Then stop terminals A, B and C. Confirm that nothing is left:

```bash
pgrep -af "fake_vendor|server.launch" || echo "clean"
```

## Stage 3: vendor runtime and ROS interface

Purpose: the real arms are up, and their ROS interface is what the bridge expects.

1. **[HUMAN]** Clear the space around both arms. Power the arms. Confirm that
   the emergency stop is within reach.
2. Start the vendor runtime (terminal A). The arms may move to their start pose.

   ```bash
   pixi run -e ros2 vendor-up
   ```

   Without `-i` it starts one container on every CAN interface that is UP. It
   ends with `All arms started` and one line per arm, `<can> -> /<SERIAL>`. On
   any error (docker, CAN, an arm that does not come up) it stops what it
   started and exits non-zero.
3. Read the arm namespaces. Each arm's namespace is its serial number.

   ```bash
   pixi run -e ros2 ros2 node list
   pixi run -e ros2 ros2 topic list | grep -E "joint_states|joint_pos_cmds|gripper_control"
   pixi run -e ros2 ros2 service list | grep -E "set_control_mode|switch_command_type"
   ```

4. Read one state message per arm and record it in the report:

   ```bash
   pixi run -e ros2 ros2 topic echo --once /<NAMESPACE>/joint_states
   ```

Pass:

- Two namespaces are present.
- Each has the topics `joint_states`, `servo_node/joint_pos_cmds`,
  `gripper_control` and the services `fsm/set_control_mode`,
  `servo_node/switch_command_type`.
- `joint_states` names include `joint1` .. `joint6` and
  `gripper_mapping_controller`.

If a name differs, stop. The names are constants at the top of
`src/cap_harness/yam_real/server/airbot_robot.py`; change them there, run
`pixi run test-airbot`, repeat stage 2, and record the change.

## Stage 4: station profile

Purpose: a profile for this bench exists and matches the hardware.

1. List the camera serials:

   ```bash
   pixi run python -c "import pyrealsense2 as rs; [print(d.get_info(rs.camera_info.serial_number), d.get_info(rs.camera_info.name)) for d in rs.context().query_devices()]"
   ```

2. **[HUMAN]** Say which serial is the fixed camera, the left wrist camera and
   the right wrist camera (cover one lens at a time in `realsense-viewer`, or
   read the labels). Say which arm namespace is the left arm. The left arm is
   the one on the left when you stand behind the arms and look at the table.
   If unknown, make a guess; stage 6 checks it.
3. Create the profile. Choose a station name with letters, digits and hyphens.

   ```bash
   export ASPIRE_STATION=<station>
   export ASPIRE_CONFIG_ROOT="$PWD/stations"
   pixi run bringup init-station --station "$ASPIRE_STATION" --config-root "$ASPIRE_CONFIG_ROOT" \
     --left-namespace <LEFT_SN> --right-namespace <RIGHT_SN> \
     --top-serial <TOP> --wrist-left-serial <WL> --wrist-right-serial <WR>
   ```

   Set the two `export` lines in every terminal used from here on.
4. Check the ROS interface against the profile:

   ```bash
   pixi run -e ros2 ros-check --station "$ASPIRE_STATION" --config-root "$ASPIRE_CONFIG_ROOT"
   ```

Pass: `INIT-STATION PASS` and `ROS-CHECK PASS`. In the `ros-check` output,
`gripper_opening_m` must be a plausible jaw opening in metres (0 closed to about
0.072 open).

**[HUMAN]** If the gripper is visibly open but `gripper_opening_m` is near 0, or
the value is not in metres, stop: the unit assumption is wrong and
`airbot.gripper_open_m` or the bridge must be corrected first.

## Stage 5: arm servers

Purpose: both arm servers run against the real arms. No motion is commanded.

Terminals B and C:

```bash
pixi run -e ros2 arm-server left  --station "$ASPIRE_STATION" --config-root "$ASPIRE_CONFIG_ROOT"
pixi run -e ros2 arm-server right --station "$ASPIRE_STATION" --config-root "$ASPIRE_CONFIG_ROOT"
```

Each server switches its arm to joint-position servo mode on start. The arm must
stay where it is. Then:

```bash
pixi run bringup server-check --station "$ASPIRE_STATION" --config-root "$ASPIRE_CONFIG_ROOT"
```

Pass: both servers print `serving :<port>`; **[HUMAN]** neither arm moved when
its server started; `SERVER-CHECK PASS`.

## Stage 6: first motion

Purpose: small commanded motions arrive at the correct arm, in the correct
direction, and are tracked.

1. **[HUMAN]** Confirm: workspace clear, emergency stop in hand, ready for a
   motion of a few degrees on one wrist joint.
2. Jog the last joint of the left arm by 0.05 rad (about 3 degrees) and back:

   ```bash
   pixi run bringup jog --station "$ASPIRE_STATION" --config-root "$ASPIRE_CONFIG_ROOT" \
     --arm left --joint 6 --delta 0.05 --confirm-motion
   ```

3. **[HUMAN]** Confirm that the **left** arm's gripper rotated a little and
   returned. If the right arm moved, the namespaces are swapped: stop the arm
   servers, swap `airbot.namespaces` in `station.yaml`, restart from stage 5.
4. Repeat for the right arm, joint 6. Then, with a human gate before each one,
   jog joints 5, 4, 3, 2 and 1 of each arm by `--delta 0.05`. If a jog reports
   that the target is outside the joint limits, use `--delta -0.05`.
5. Test each gripper. Nothing may be between the fingers.

   ```bash
   pixi run bringup gripper --station "$ASPIRE_STATION" --config-root "$ASPIRE_CONFIG_ROOT" \
     --arm left --confirm-motion
   pixi run bringup gripper --station "$ASPIRE_STATION" --config-root "$ASPIRE_CONFIG_ROOT" \
     --arm right --confirm-motion
   ```

Pass: `JOG PASS` for all twelve joints, with `max_error_rad` at most 0.03;
`GRIPPER PASS` for both; **[HUMAN]** the gripper opened fully, closed fully and
reopened. Record every `max_error_rad`.

If `JOG FAIL` with the arm visibly moving and settling slowly, record the error
and the time behaviour; do not raise the tolerance. If the gripper measures
about half of its range, `airbot.gripper_open_m` is wrong.

## Stage 7: System 2, read-only, and model check

Purpose: the CAP server, cameras and the robot model agree with the real robot.
No motion is possible in this stage: the server runs without `--allow-motion`.

Terminal D:

```bash
pixi run system2 --station "$ASPIRE_STATION" --station-config-root "$ASPIRE_CONFIG_ROOT"
```

Terminal E:

```bash
curl --noproxy '*' --fail --silent http://127.0.0.1:8222/health
pixi run mcp-call
pixi run mcp-call cap_get_robot_state
pixi run mcp-call cap_program_go_home
```

Open http://127.0.0.1:8080 (Viser).

Pass:

- `/health` returns `"ok": true`; `mcp-call` lists the tools.
- `cap_get_robot_state` returns six joints per arm and two end-effector poses.
- `cap_program_go_home` is **refused**: its output contains `safety_interlock`
  and ends with `MCP-CALL FAIL`. This proves the motion interlock; a successful
  Home here is a failure of this stage.
- Viser shows three camera views that update.
- **[HUMAN]** The Viser model has the same pose as the real arms: same arm on
  the same side, same elbow and wrist angles, grippers pointing the same way.

If the model is mirrored or one joint bends the other way, stop and record which
joint. Do not continue to stage 8.

Record the end-effector positions from `cap_get_robot_state`. **[HUMAN]** Measure
with a tape the real height of one gripper tip above the table and its distance
in front of the arm base; they should match the reported `z` and `x` of that
arm within about 3 cm. A larger error means the nominal mount geometry is wrong
(see "Station description" in the reference).

## Stage 8: Home with motion enabled

Purpose: the full motion path works: MCP, adapter, level-1 controller, arm
server, vendor runtime.

1. Stop terminal D (`Ctrl+C`).
2. **[HUMAN]** Home is a straight joint-space move to the vendor zero pose with
   **no obstacle planning**, and it opens both grippers. Confirm that the path
   from the current pose to the zero pose is clear, for both arms.
3. Start the server with motion (terminal D), then call Home (terminal E):

   ```bash
   pixi run system2 --station "$ASPIRE_STATION" --station-config-root "$ASPIRE_CONFIG_ROOT" --allow-motion
   ```

   ```bash
   pixi run mcp-call cap_program_go_home
   pixi run mcp-call cap_get_robot_state
   ```

4. Move one arm a little in joint space and one gripper:

   ```bash
   pixi run mcp-call cap_move_to_joints '{"arm": "left", "target": [0.0, -0.3, 0.3, 0.0, 0.0, 0.0]}'
   pixi run mcp-call cap_set_gripper '{"arm": "left", "position": 0.5}'
   pixi run mcp-call cap_program_go_home
   ```

Pass: Home returns `"home_verified": true` with joint residuals at most 0.03 rad
and both grippers open; the joint move and gripper command return
`"status": "success"`; **[HUMAN]** the motions were smooth, with no jerk at the
start or end.

## Stage 8b: motion smoke

Purpose: measure how the arms track at working speed, and check three things
the earlier stages did not: the direction of each joint, what happens when a
motion is interrupted, and taking an arm back after hand guiding. Stage 9
releases an arm for hand guiding, so this stage comes first.

Stop terminal D (`Ctrl+C`) before you start: `bringup` commands the arm servers
directly and must be their only client. The arms are at Home from stage 8.

### Recorded sweep

`sweep` swings one joint out and back at each speed, several times, and records
the target and the measured joints at 60 Hz. It refuses a swing above 0.4 rad or
a speed above 1.0 rad/s. It stops by itself, and holds the arm where it is, when
the tracking error exceeds `controller.max_tracking_error_rad`.

1. **[HUMAN]** Confirm: workspace clear, emergency stop in hand. The motion is a
   swing of 0.3 rad (17 degrees) on one joint, repeated.
2. Sweep joint 6, then joint 3, then joint 2 of the left arm:

   ```bash
   pixi run bringup sweep --station "$ASPIRE_STATION" --config-root "$ASPIRE_CONFIG_ROOT" \
     --arm left --joint 6 --confirm-motion
   pixi run bringup sweep --station "$ASPIRE_STATION" --config-root "$ASPIRE_CONFIG_ROOT" \
     --arm left --joint 3 --confirm-motion
   pixi run bringup sweep --station "$ASPIRE_STATION" --config-root "$ASPIRE_CONFIG_ROOT" \
     --arm left --joint 2 --amplitude -0.3 --confirm-motion
   ```

   The defaults are `--amplitude 0.3 --speeds 0.1 0.2 --repeats 3`. If a sweep
   reports that the target is outside the joint limits, use the other sign.
3. **[HUMAN]** Direction. Before it moves, `sweep` prints
   `predicted_tip_motion_m`: where the model expects the gripper tip to go on the
   first stroke, in metres, with `x` away from the arm bases, `y` to the left
   and `z` up. Confirm that the real tip moved that way on joints 3 and 2. Joint
   6 only rotates the gripper, so its prediction is near zero. A tip that moves
   the opposite way means the model and the arm disagree on that joint: stop.
4. Repeat steps 2 and 3 for the right arm.
5. Optional, with a new **[HUMAN]** gate, and only after the default speeds
   passed: add a faster tier, for example `--speeds 0.1 0.2 0.4`, on one joint.
   `controller.max_joint_velocity_rad_s` is 0.2, so the runtime does not move
   faster than the default tiers; the extra tier shows how much margin there is.

How to read one speed tier of the report:

| Field | Meaning |
| --- | --- |
| `lag_s` | delay of the arm behind the moving target. It includes one sample period of the tool, about 0.017 s; the fake vendor runtime of stage 2 gives 0.018 |
| `max_tracking_error_rad` | largest distance from the target while it was moving |
| `overshoot_rad` | how far the joint went past the goal |
| `settle_s` | time after the target stopped until the error stayed within `tolerance_rad` |
| `final_error_rad` | error at the end of the hold |

Each field has `mean`, `max` and `std` over the strokes of that tier; `std`
shows how repeatable the arm is. The full recording is the CSV file named in
`csv`, under `bringup-reports/sweeps/`. Commit these files with the report: they
are the data for choosing `max_joint_velocity_rad_s`.

Do not change `controller` speeds or tolerances during this stage. Record the
numbers; a person decides on changes afterwards.

### Interrupted motion

1. **[HUMAN]** Confirm ready. Start a slow sweep and press `Ctrl+C` while the
   joint is moving:

   ```bash
   pixi run bringup sweep --station "$ASPIRE_STATION" --config-root "$ASPIRE_CONFIG_ROOT" \
     --arm left --joint 6 --speeds 0.1 --repeats 1 --confirm-motion
   ```

2. The command ends with `SWEEP FAIL`; here that line is expected. Check
   `"stopped": "interrupted by the operator"` and `drift_after_stop_rad`.
3. **[HUMAN]** Confirm that the arm stopped at once and holds its pose.

The joint stays where it stopped, not at its start. That is fine: the next
command starts from the measured pose.

### Taking the arm back after hand guiding

`handguide` switches one arm to gravity compensation for `--duration` seconds
(default 15), then commands it to hold its measured pose and reports the largest
motion in the next two seconds as `jump_on_retake_rad`.

1. **[HUMAN]** Hold the left arm by its forearm before the command starts. When
   the countdown runs, move the arm so that at least one joint turns by more
   than 0.1 rad (6 degrees). For the last three seconds hold it still, and keep
   your hand on it until the command ends.

   ```bash
   pixi run bringup handguide --station "$ASPIRE_STATION" --config-root "$ASPIRE_CONFIG_ROOT" \
     --arm left --confirm-motion
   ```

2. Repeat for the right arm.

`HANDGUIDE FAIL` with `moved_by_hand_rad` below 0.1 only means the arm was not
moved far enough: repeat. `HANDGUIDE FAIL` with a large `jump_on_retake_rad`
means the arm went back toward an old target when it left gravity compensation:
stop, and do not run stage 9.

### Optional: vendor speed scale

The vendor `servo_node` has the MoveIt Servo parameter `moveit_servo.scale.joint`.
Whether it limits joint **position** commands is not known. To find out, read
the value, lower it, repeat one sweep and compare `lag_s` and
`max_tracking_error_rad`, then restore the value you read:

```bash
pixi run -e ros2 ros2 param get /<arm-serial>/servo_node moveit_servo.scale.joint
pixi run -e ros2 ros2 param set /<arm-serial>/servo_node moveit_servo.scale.joint 0.3
```

**[HUMAN]** gate before the sweep at the lowered scale: if the scale does limit
position commands, the arm falls behind and `sweep` stops on the tracking error.

Pass:

- `SWEEP PASS` for joints 6, 3 and 2 of both arms at the default speeds.
- **[HUMAN]** The tip moved as predicted on joints 3 and 2 of both arms.
- The interrupted sweep reports `drift_after_stop_rad` at most 0.01, and
  **[HUMAN]** the arm held its pose.
- `HANDGUIDE PASS` for both arms.

## Stage 9: camera calibration

Purpose: the fixed camera's pose in the world frame is measured and installed.
The method is described in the
[calibration workflow](../src/cap_harness/yam_real/calibration/README.md).

1. Make the board:

   ```bash
   pixi run calibrate board --output board.png
   ```

   **[HUMAN]** Print `board.png` at actual size (no "fit to page"). Measure one
   square. If it is not 40 mm, pass the measured `--square-length` and
   `--marker-length` (metres) in step 4. Glue the print to a rigid flat plate and
   fix the plate rigidly to the **left** gripper (the gripper may hold it).
2. Stop the System 2 server (terminal D). Keep the vendor runtime and both arm
   servers running. A camera belongs to one process.
3. **[HUMAN]** This step needs a desktop session on the host: a preview window
   opens. The arm will become hand-guidable, then run a 15-pose sweep at
   0.2 rad/s with joint-limit checks but **no obstacle planning**.
4. Run:

   ```bash
   pixi run calibrate calibrate --serial <TOP> --camera-name top --mode fixed --arm left \
     --resolution 1280 720 \
     --model src/cap_harness/yam_real/description/airbot_station/station.xml \
     --output-dir outputs/calibration/top --confirm-motion
   ```

   **[HUMAN]** In the window: guide the arm until `BOARD OK` shows with the board
   near the centre of the image, press Space. Check the printed sweep targets,
   make sure the sweep volume is clear, press Space again. `Q` or `Esc` aborts
   and holds the arm.
5. Install the result:

   ```bash
   pixi run bringup install-calibration --station "$ASPIRE_STATION" --config-root "$ASPIRE_CONFIG_ROOT" \
     --calibration outputs/calibration/top/calibration.json
   ```

Pass:

- The left arm became hand-guidable in step 4 and held its pose after Space.
- The solve used at least 12 samples, with `translation_rms_mm` at most 10 and
  `rotation_rms_deg` at most 3. Under 3 mm and 1 degree is a good result.
- `INSTALL-CALIBRATION PASS`. **[HUMAN]** The reported `camera_position_m`
  matches a tape measurement of the camera within about 3 cm.

If the sweep is refused with "exceeds joint limits", choose another start pose:
joint 5 has only ±101 degrees and must be away from its limits. If the arm does
not become hand-guidable, stop; the gravity-compensation mapping needs work.

Remove the board from the gripper afterwards.

### Alternative: board on the table

A board that is too large or heavy to fix to the gripper can rest on the table
instead; no position is measured by hand. This also measures where the right
arm base is relative to the left, and both wrist cameras. The method and its
options are in the
[calibration workflow](../src/cap_harness/yam_real/calibration/README.md); a
command sheet for this bench is in
[airbot-platform-calibrate.md](airbot-platform-calibrate.md).

1. Stop the System 2 server. Keep the vendor runtime and both arm servers
   running. The arms must be near Home; the pose they power on in is.
2. **[HUMAN]** Lay the board face up, flat, its centre about 0.40 m in front of
   the line between the arm bases and midway between them, long side left to
   right. It must not move until the command ends. Clear everything else from
   the table between the arms. Each arm swings over the board and takes 21
   poses at 0.2 rad/s, looking at the board from its own side.
3. Run, with the board's own dimensions. The first time on a bench use `--step`
   (Enter before every move). Without it the command runs through, the left
   arm and then the right; `--together` moves both arms at once.

   ```bash
   pixi run calibrate tabletop --station "$ASPIRE_STATION" --config-root "$ASPIRE_CONFIG_ROOT" \
     --squares-x 9 --squares-y 7 --square-length 0.045 --marker-length 0.033 \
     --dictionary DICT_5X5_1000 \
     --output-dir outputs/calibration/tabletop --confirm-motion --step
   ```

   The command first checks the whole trajectory in the station model and
   refuses to move if it is not clear. **[HUMAN]** With `--together` the arms
   come within about 16 cm of each other over the board; watch the first run.

4. Read `tabletop.json`: `right_base_shift_mm` is how far the right arm base
   is from where the model has it, and `board_height_m` minus the board's
   thickness is how far the table is from the model's z = 0. Move the model
   to the measurement (the board's thickness in metres), then install the
   fixed camera from the re-solved result:

   ```bash
   pixi run bringup apply-tabletop --station "$ASPIRE_STATION" --config-root "$ASPIRE_CONFIG_ROOT" \
     --tabletop outputs/calibration/tabletop --board-thickness 0.008 \
     --output-dir outputs/calibration/tabletop-applied
   pixi run bringup install-calibration --station "$ASPIRE_STATION" --config-root "$ASPIRE_CONFIG_ROOT" \
     --calibration outputs/calibration/tabletop-applied/calibration.json
   ```

   `apply-tabletop` writes both arm bases into the station model (MuJoCo XML
   and both URDFs) and the profile's `base_transform`, then re-solves the saved
   capture against the changed model. The packaged `airbot-example` profile
   shares that model: run `apply-tabletop --station airbot-example` (no
   `--config-root`) as well, or `test-airbot` fails.

Pass: both wrist solves report at most 10 mm and 3 degrees; `APPLY-TABLETOP
PASS` (after it, the right base shift is under 1 mm and the board is at its
thickness); `INSTALL-CALIBRATION PASS`; `pixi run test-airbot` passes. Record
`arm_base_distance_m` and `board_tilt_deg` (a tilt above about 1 degree is the
left arm's mount or its sag under gravity; it is not corrected).

## Stage 10: providers

Purpose: SAM3 (segmentation) and cuRobo (collision-aware planning) run on the GPU.
Read [host setup](host-setup.md) first: SAM3 needs a Hugging Face token with
access to the gated weights. `<profile>` is one of the names in
`configs/profiles` (for example `rtx4090`).

```bash
pixi run providers-bootstrap --profile <profile>
.venv-sam3/bin/hf auth login       # once per host; the token stays in ~/.cache/huggingface
pixi run sam3-weights              # 3.45 GB into models/huggingface; rerun to resume
export CAP_HARNESS_CUROBO_YAM_REAL_CONFIG="$PWD/src/cap_harness/yam_real/description/airbot_station/curobo/airbot_dual.yml"
pixi run providers-up --profile <profile> --ready-timeout 900
```

The SAM3 service would download its weights on first start, but that can take
longer than `providers-up` waits (300 s by default); download them first.
`pixi run` sets `HF_HUB_CACHE` to `models/huggingface` in the repository
(ignored by git), so the weights are not in `~/.cache`. Behind a proxy, set it
in the terminal before the bootstrap and the download. cuRobo has no weights;
it compiles its GPU kernels into `~/.cache/curobo` on first use, which is what
the longer `--ready-timeout` is for.

In another terminal, after `all provider services ready`:

```bash
curl --noproxy '*' --fail --silent http://127.0.0.1:8114/healthz
curl --noproxy '*' --fail --silent http://127.0.0.1:8118/healthz
```

Pass: both health checks answer. The bootstrap is long (source builds and model
downloads); record its duration and any error text.

## Stage 11: perception and planned motion

Purpose: an object is localized in the world frame, and cuRobo plans a
collision-aware motion with the generated AIRBOT model.

1. Start the server with both providers (terminal D):

   ```bash
   pixi run system2 --station "$ASPIRE_STATION" --station-config-root "$ASPIRE_CONFIG_ROOT" --allow-motion \
     --sam3-url http://127.0.0.1:8114 --curobo-url http://127.0.0.1:8118
   ```

2. **[HUMAN]** The table must have a matt, patterned surface, laid flat: the
   fixed camera cannot measure a plain one (see "What cuRobo avoids" in the
   reference). Put one small object (a cube of about 4 cm) on the table about
   0.35 m in front of the right arm base. Measure its position: `x` forward from
   the line between the arm bases, `y` to the left of the midpoint between them.
3. Home, then localize. `pixi run mcp-call` prints each tool's arguments; use
   them to form the `cap_localize_object` call for the object.

   ```bash
   pixi run mcp-call cap_program_go_home
   pixi run mcp-call
   pixi run mcp-call cap_localize_object '<arguments from the tool list>'
   ```

4. Planned motion. Read the right arm's pose with `cap_get_robot_state`. Command
   the **same quaternion** and a position 0.05 m higher in `z`:

   ```bash
   pixi run mcp-call cap_move_to_pose '{"arm": "right", "target_pose": {"position": [X, Y, Z_PLUS_0.05], "frame": "world", "quaternion_wxyz": [W, X, Y, Z]}, "strategy": {"ik_solver": "mink", "trajectory_planner": "curobo"}}'
   ```

5. **[HUMAN gate]** Move the right gripper to 0.12 m above the localized object,
   pointing down and tilted 20 degrees forward. Use the localized `x`, `y`,
   `z + 0.12`, and the orientation `"rpy_deg": [180, -20, -90]`. A straight-down
   pose (`[180, 0, -90]`) puts joint 5 near its limit and IK often refuses it.

Pass:

- The localized position matches the tape measurement within 2 cm in `x` and `y`.
- The planned motion in step 4 succeeds with position error under 5 mm.
- **[HUMAN]** In step 5 the gripper stops above the object, within about 2 cm
  horizontally.
- The server log has no "start state in collision" refusals at Home or at rest.

If cuRobo refuses every plan from Home with a self-collision or start-state
error, the generated planning spheres are too large for this pose. Record the
refusal text. The spheres come from `scripts/build_airbot_station.py`
(`planning_spheres`); do not disable collision checking.

## Stage 12: first task

Purpose: an agent completes one pick with the CAP tools.

Attach a coding agent to the MCP server at `http://127.0.0.1:8222/mcp/`. For
Claude Code, in a new terminal in this repository:

```bash
claude mcp add --transport http cap http://127.0.0.1:8222/mcp/
claude
```

In that session the agent follows [AGENTS.md](../AGENTS.md) and reads
[cap-tool-usage](../.agents/skills/cap-tool-usage/SKILL.md) first. Task:

```text
Call cap_program_go_home once. Then pick up the cube with the right arm using
cap_localize_object, cap_move_to_pose and cap_set_gripper. Lift it 10 cm, verify
from the camera views that it left the table, put it back and release it.
```

**[HUMAN]** Watch the whole task with the emergency stop in hand.

Pass: the cube is lifted and put back; the agent's report is based on camera
evidence. Record the number of attempts, any refusals, and what failed.

The task recipes under `examples/yam_real` (Rubik's Cube and others) were
written for the YAM gripper. Do not run them before this stage passes, and
expect to adapt grasp widths and approach poses to the G2 gripper.

## Shutdown

```bash
# Ctrl+C: system2, providers-up, both arm servers
pixi run -e ros2 vendor-down
```

**[HUMAN]** Support the arms if the vendor runtime does not park them before it
powers them down.

## Known unknowns

These were assumed during development without hardware. The stage that checks
each one is in brackets.

- ROS 2 topic, service and joint names of the vendor runtime [3].
- `gripper_mapping_controller` is the jaw opening in metres [4, 6].
- Switching to `SERVO_JOINT_POS` on server start does not move the arm [5].
- Streaming joint targets at 100 Hz into MoveIt Servo tracks within 0.03 rad [6].
- The nominal mount: arm bases at `y = ±0.30 m`, 0.03 m above the table [7].
- Leaving gravity compensation does not pull the arm back to an old target [8b].
- Stopping the command stream leaves the arm holding its last target [8b].
- The arms track 0.2 rad/s targets within `max_tracking_error_rad` [8b].
- Zero arm stiffness maps to a usable hand-guiding mode [8b, 9].
- The fixed D405 gives usable depth at its mounting distance [11]. Measured at
  0.76 m: about 9 mm too close, noisy; see "Not yet validated" in the reference.
- The generated cuRobo spheres allow planning from Home and near the table [11].
- The grasp point is 25 mm behind the fingertips (`--grasp-z`) [12].
