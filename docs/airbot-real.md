# Real AIRBOT Play (bimanual, G2 gripper)

A bimanual AIRBOT Play station runs on the [real-YAM](yam-real.md) runtime. Both
platforms are two six-joint arms with one gripper each, so the adapter, the
level-1 controller, Mink IK, cuRobo planning, the MCP server and the agent rules
are shared. Three things are AIRBOT-specific:

| Part | YAM | AIRBOT |
| --- | --- | --- |
| Arm server (level 2) | drives DaMiao motors over CAN | bridges to the vendor `fsm_node` over ROS 2 |
| Robot description | `yam_real/description/station` | `yam_real/description/airbot_station` (generated) |
| Station profile | `yam-example` | `airbot-example`, with `arm_driver: airbot_ros2` |

The profile selects the arm server: a station whose profile sets
`arm_driver: airbot_ros2` gets the ROS 2 bridge.

> [!WARNING]
> `airbot-example` is **not calibrated** and has **not been run on hardware**.
> Its camera serials, calibration bundle and mount geometry are placeholders.
> Work through the [bring-up test plan](airbot-bringup.md) before allowing motion.

This page is the reference. The test plan is the procedure.

## Environments

[`pixi.toml`](../pixi.toml) defines the two environments this path needs:

| Environment | Holds | Used for |
| --- | --- | --- |
| `default` | `cap_harness` with the client, agent and calibration dependencies | CAP MCP server, Viser, calibration, bring-up checks, tests |
| `ros2` | ROS 2 Jazzy, the AIRBOT message packages, `portal` | arm servers, vendor runtime launch, ROS checks |

```bash
pixi install
pixi install -e ros2
pixi run -e ros2 build-msgs
```

`pixi run <task>` uses `default`; `pixi run -e ros2 <task>` uses `ros2`. The GPU
providers (SAM3, cuRobo) keep their own source-built environments, created by
the existing bootstrap scripts through `pixi run providers-bootstrap`.

| Task | Environment | What it does |
| --- | --- | --- |
| `test-airbot` | default | off-robot tests of the AIRBOT station |
| `system2` | default | CAP MCP server and Viser page |
| `bringup` | default | station profile, arm-server checks and motion smoke tests ([`scripts/airbot/bringup.py`](../scripts/airbot/bringup.py)) |
| `mcp-call` | default | call one MCP tool of the running server |
| `calibrate` | default | camera calibration |
| `providers-bootstrap`, `providers-up` | default | build and start SAM3 and cuRobo |
| `sam3-weights` | default | download the SAM3 weights into `models/huggingface` |
| `build-msgs` | ros | build the AIRBOT message packages in `ros_ws` |
| `vendor-up`, `vendor-down` | ros | start and stop the vendor runtime containers |
| `ros-check` | ros | read-only check of the vendor ROS interface |
| `arm-server` | ros | one arm server |
| `fake-vendor` | ros | stand-in for the vendor runtime, without arms |

## Off-robot check

No robot or GPU is needed:

```bash
pixi run test-airbot
pixi run system2 --sim --station airbot-example --allow-motion
```

`--sim` substitutes the MuJoCo plant and synthetic cameras under the same
environment and adapter. Open http://127.0.0.1:8080 for the live model. This
checks control plumbing and kinematics, not perception or the vendor runtime.

## Arm servers

The vendor runtime owns CAN, the motor gains and gravity compensation. Start it
first, one container per arm:

```bash
pixi run -e ros2 vendor-up            # every CAN interface that is UP
pixi run -e ros2 vendor-up -i can0    # or only the named ones
```

Each arm then appears under a ROS 2 namespace equal to its serial number;
`vendor-up` prints which serial came up on which interface. CAN interface names
follow USB enumeration order and can swap after a reboot, so the station
profile does not record them: `airbot.namespaces` maps left and right to arm
serials, and a profile with `arms.<side>.can_interface` is refused. The bridge
uses these names inside that namespace:

| Direction | Name | Type |
| --- | --- | --- |
| state | `joint_states` (`joint1`..`joint6`, `gripper_mapping_controller`) | `sensor_msgs/JointState` |
| arm command | `servo_node/joint_pos_cmds` | `sensor_msgs/JointState` |
| gripper command | `gripper_control` (`eef_gripper_joint`, metres) | `airbot_controller_msgs/GripperControl` |
| mode | `fsm/set_control_mode` (`SERVO_JOINT_POS`, `GRAVITY_COMP`) | `fsm_msgs/SetControlMode` |
| servo input | `servo_node/switch_command_type` (joint) | `moveit_msgs/ServoCommandType` |

These names are constants at the top of
[`airbot_robot.py`](../src/cap_harness/yam_real/server/airbot_robot.py). The
message packages are in [`ros_ws/src`](../ros_ws/src). Start one server per arm,
in separate terminals:

```bash
pixi run -e ros2 arm-server left  --station "$ASPIRE_STATION" --config-root "$ASPIRE_CONFIG_ROOT"
pixi run -e ros2 arm-server right --station "$ASPIRE_STATION" --config-root "$ASPIRE_CONFIG_ROOT"
```

On start a server waits for the arm's joint state, selects joint commands in
MoveIt Servo and switches the vendor FSM to `SERVO_JOINT_POS`. It sends no
target until a client commands one. Differences from the YAM server:

- **Gains are the vendor's.** `controller.kp`/`kd` drive the off-robot station
  only. A command whose six arm `kp` values are all zero switches the arm to
  `GRAVITY_COMP` for hand guiding (camera calibration uses this); any other
  command switches back to `SERVO_JOINT_POS`.
- **The gripper needs no travel calibration.** A normalized command is scaled
  by `airbot.gripper_open_m`. `--calibrate-gripper` is refused.
- **Stale state stops everything.** With no joint state for 0.5 s, reads and
  commands both fail. A target more than 0.5 rad from the measured joint is
  rejected; level 1 always interpolates, so this only catches caller errors.
- Stopping a server stops the bridge. The vendor runtime keeps holding the arm;
  stop that with `pixi run -e ros2 vendor-down`.

`pixi run -e ros2 fake-vendor --station <station>` serves the same ROS interface
without arms, so the bridge can be exercised end to end on any machine. Do not
run it while the real vendor runtime is up: both would answer on one namespace.
With `--guide-speed 0.05` joint 1 of a released arm drifts, as if a person moved
it, which lets `bringup handguide` run without hardware.

## cuRobo

The cuRobo service keeps the model name `yam_real` and reads the station from
one variable. Set it in the terminal that runs `pixi run providers-up`:

```bash
export CAP_HARNESS_CUROBO_YAM_REAL_CONFIG="$PWD/src/cap_harness/yam_real/description/airbot_station/curobo/airbot_dual.yml"
```

The URDF is resolved relative to that file's description directory, and the
segmentation spheres are read from `airbot_dual_segmentation_spheres.yml` beside
it.

### What cuRobo avoids

cuRobo has no model of the bench. Its obstacles are the fixed camera's depth
image, voxelized at 1 cm, minus the points that lie on the robot (the dense
segmentation spheres plus 2 cm). A plan is refused when the arms already touch
that scene where they stand: `start state infeasible (scene_collision)`. Wrong
depth is therefore an obstacle. Three things keep it honest on this station:

- **The table needs texture.** A D405 is passive stereo with no projector. On
  a plain white table at 0.8 m it returned depth for 25 % of the pixels, and
  most of the table cells it did return floated more than 3 cm above the
  surface. A matt cloth with an irregular pattern, laid flat and fixed, gave
  76 % and a measured table. Folds in the cloth are real obstacles.
- **`camera.depth_preset: High Accuracy`** in the profile. At the default
  settings the near gripper's depth bleeds into the pixels around it, which
  puts phantom points beside the gripper, just outside the carve. This preset
  drops low-confidence depth instead (46 % of pixels remain).
- **The base's planning spheres are part of its segmentation set.** They are
  4.7 cm balls that reach below the table surface, so the table beside the
  base would otherwise be inside them. The base does not move; moving links
  keep the tight set.

Not in any model: the wrist cameras with their brackets, and the cables. The
fixed camera sees them as obstacles next to the arm. A cable hanging from the
right wrist did block goals over the middle of the table; for that case the
cuRobo service has a table-only scene (`CAP_HARNESS_CUROBO_TABLE_ONLY_Z`, see
[optional backends](optional-backends.md)).

## Station description

`scripts/build_airbot_station.py` generates the whole description from the
vendor single-arm URDF and meshes: the MuJoCo station, both URDFs, the cuRobo
planning spheres, the segmentation spheres and decimated meshes. Names and the
`qpos` layout follow the YAM station, which is why the runtime needs no
AIRBOT-specific code.

```bash
uv run --no-project --python 3.12 --with mujoco==3.3.0 --with trimesh --with scipy \
  --with fast-simplification --with pyyaml --with numpy \
  scripts/build_airbot_station.py \
  --urdf /path/to/airbot_play_description/urdf/arm-with-g2.urdf \
  --package-root /path/to/airbot_play_description \
  --arm-y 0.40 --mount-z 0.01 \
  --ready 0 -1.1 1.2 -1.571 1.3 1.571  0 -1.1 1.2 -1.571 1.3 1.571
```

Conventions of the generated model:

- `world` is on the table surface, midway between the arm bases; `+x` points
  away from the arms and `+z` up. Both arms face `+x`, the left arm at `+y`.
- `left_grasp_site` / `right_grasp_site` sit on link 6's axis, 25 mm behind the
  fingertips (`--grasp-z`). The frame's `z` is the approach direction and the
  fingers close along its `x`, as on YAM.
- Home is the vendor zero pose: gripper level, pointing along `+x`, about
  0.24 m above the table. Ready tilts the gripper down over the table.
- Joint 5 has ±101° of travel, so a straight-down grasp is only reachable in
  part of the workspace. Expect IK refusals near the arm base and at height.

The generator places the arms symmetrically (`--arm-y`, `--mount-z`, `--arm-x`).
The packaged model no longer is: its arm bases are the ones measured on the
bench by the tabletop board calibration (`pixi run bringup apply-tabletop`,
see the [test plan](airbot-bringup.md)), which sets world to the left arm's
frame with `z = 0` on the table and the right arm where the board put it,
about 0.79 m away and turned by 1.2 degrees. After regenerating, run
`apply-tabletop` again. `tests/test_airbot_station.py` fails when the packaged
profile and model disagree.

## Station profile

`pixi run bringup init-station` copies `airbot-example` into your configuration
root with your arm namespaces and camera serials, and
`pixi run bringup install-calibration` installs a solved camera calibration as a
new immutable bundle. Both keep the profile's SHA-256 digests consistent; see the
[test plan](airbot-bringup.md) for when to run them.

## Not yet validated on hardware

- the ROS 2 interface names above against your vendor runtime version;
- the unit of `gripper_mapping_controller` (assumed metres, 0 to 0.072);
- the nominal mount geometry and the grasp-point offset `--grasp-z`;
- the cuRobo planning spheres, which are generated rather than hand-tuned;
- depth accuracy of a D405 as the fixed camera. Its working range is 7 to
  50 cm. Measured once on the bench (2026-11-29) at 0.76 m: the board surface
  read about 9 mm too close to the camera (world `z` 16.8 mm for a surface at
  8 mm), with 80 % of the pixels between 4 and 26 mm. Expect localized heights
  to be off by about 1 cm until this is corrected or the camera is moved closer.
