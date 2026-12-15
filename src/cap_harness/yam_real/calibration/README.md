# YAM camera calibration

Calibrate one RealSense camera at a time using a ChArUco board and the existing
ASPIRE arm service. Adapted from ENPIRE's Apache-2.0 YAM calibration pipeline
(revision `99ee90acf65b5b18957c8382ad580db999528be3`). Everything added lives in this
directory; it uses the robot model already shipped with ASPIRE.

## Install

From the repository root, create a separate environment for the OpenCV desktop
preview (requires a graphical desktop):

```bash
uv venv --python 3.12 .venv-yam-calibration
uv pip install --python .venv-yam-calibration/bin/python \
  -r src/cap_harness/yam_real/calibration/requirements.txt
uv pip install --python .venv-yam-calibration/bin/python --no-deps -e .
source .venv-yam-calibration/bin/activate
```

## Prepare the board

```bash
python -m cap_harness.yam_real.calibration board --output board.png
```

Print at **actual size**: five squares per side, 40 mm squares, 30 mm markers,
plus a white border. Measure the printed squares and mount the board flat and
rigid. For different dimensions, pass matching `--square-length` and
`--marker-length` values in metres to both `board` and `calibrate`.

| Camera mounting | Mode | Board mounting |
| --- | --- | --- |
| Fixed to the station | `fixed` | Rigidly attached to the selected arm |
| On the wrist | `wrist` | Stationary on the table or another fixed support |

## Capture and solve

Keep the selected arm's ASPIRE follower service running. Stop the agent/MCP
session and other camera or arm clients before calibration. Use the camera's
RealSense serial (or its `/dev/video_*` alias). Select the same color resolution
you intend to use afterward.

Fixed camera example:

```bash
python -m cap_harness.yam_real.calibration calibrate \
  --serial CAMERA_SERIAL --camera-name top --mode fixed --arm left \
  --resolution 1280 720 --output-dir outputs/calibration/top --confirm-motion
```

The command connects to localhost port 11333 for the left arm or 11334 for the
right arm; override with `--host` and `--port`. `--model` selects the MuJoCo XML
used for arm forward kinematics and export; the default is the packaged
`yam_real/description/station/station.xml`. Its arm geometry and mounting must
match the physical station.

1. With gravity compensation active, guide the arm until the board is visible.
2. Press **Space** in the preview to hold this nominal pose.
3. Review the printed sweep targets; press **Space** again to move through them.
   The 15-pose sweep checks joint limits and moves at 0.2 rad/s. Choose a clear
   nominal pose: this calibration sweep has no obstacle planner.
4. The arm returns to the nominal pose, and the solver writes the results.
   **Q**, **Esc**, or **Ctrl+C** aborts and requests a hold at the measured pose.
   The gripper target stays fixed throughout capture.

Wrist camera example, retaining the previous camera calibration in the XML:

```bash
python -m cap_harness.yam_real.calibration calibrate \
  --serial WRIST_CAMERA_SERIAL --camera-name wrist_left --mode wrist --arm left \
  --model outputs/calibration/top/station_calibrated.xml \
  --output-dir outputs/calibration/wrist_left --confirm-motion
```

Repeat for each installed camera; there is no fixed camera count. `--camera-body`
can select an existing XML body. Defaults are `top_camera_d405` for `top`,
`left_camera_d405`/`right_camera_d405` for wrist cameras, and `<camera-name>_camera`
for other fixed cameras.

## Board on the table (no hand measurement)

`tabletop` calibrates a bimanual AIRBOT station from one board that rests on
the table and does not move. Each arm carries its wrist camera through a fixed
trajectory of 21 joint poses, every one looking at the same point on the table
from another direction, spin and distance; the fixed camera looks once. Keep
both arm servers running and stop every other arm and camera client. The arms
start near Home (the power-on pose is near enough) and end at Home.

```bash
python -m cap_harness.yam_real.calibration tabletop \
  --station STATION --config-root CONFIG_ROOT \
  --squares-x 9 --squares-y 7 --square-length 0.045 --marker-length 0.033 \
  --dictionary DICT_5X5_1000 \
  --output-dir outputs/calibration/tabletop --confirm-motion
```

| Option | Motion |
| --- | --- |
| (none) | runs through without stopping, the left arm and then the right |
| `--together` | both arms move at once; about half the time |
| `--step` | waits for Enter before every move; combines with `--together` |

Put the board's centre where the trajectory looks: `AIM_POINT_M` in
[`airbot_tabletop_poses.py`](airbot_tabletop_poses.py), 0.40 m in front of the
line between the arm bases and midway between them, long side left to right.
The poses were chosen to keep the board in view when it is up to 6 cm off and
turned by up to 15 degrees.

Before the first move the whole trajectory is checked in the station model:
joint limits, 5 cm above the table, 12 cm between the arms (for `--together`,
every position of one arm on a leg against every position of the other), with
the wrist cameras included. A trajectory that is not clear is refused and
nothing moves. Nothing outside the model is avoided. A wrist camera that does
not see the board at the first pose sends the arms back Home and stops.
`samples.json` is written after every pose, so an interrupted run keeps what
it captured.

The trajectory is generated, not hand-written:
[`scripts/airbot/design_tabletop_poses.py`](../../../../scripts/airbot/design_tabletop_poses.py)
solves each view with the station model and a measured wrist camera mount,
keeps the views both arms can take, picks 21 for rotation diversity and orders
them for short moves. Run it again after a change to the camera bracket, the
arm spacing or the aim point.

The left arm defines world. The output directory gets `samples.json`,
`tabletop.json` (wrist camera to link 6 for both arms, the board pose, the
right arm base as measured against the model, the fixed camera) and a
fixed-camera `calibration.json` in the same format as `calibrate`. Check in
`tabletop.json`: `board_height_m` should be the board's thickness and
`board_tilt_deg` near zero, otherwise the left arm's mount or kinematics in
the model are off; `right_base_shift_mm` is how far the right base is from
where the model has it.

## Results

Each output directory contains `samples.json`, captured PNGs, `calibration.json`,
and `station_calibrated.xml` with its mesh assets. The source model is preserved.
At least 12 usable samples with rotation about multiple axes are required.
Solutions must have consistency RMS at most 10 mm and 3 degrees; inspect these
residuals before using the result. Intrinsics and distortion come from the
RealSense factory calibration; this workflow solves **camera extrinsics**.

`solution.T_parent_from_camera` maps OpenCV optical coordinates (+Z forward,
+Y down) to world for a fixed camera, or to the selected arm's `link_6` for a wrist
camera. The XML applies the optical-to-MuJoCo camera-axis conversion. The full
intrinsics and distortion are retained in JSON; XML uses the vertical field of view.

Re-solve saved samples without hardware:

```bash
python -m cap_harness.yam_real.calibration solve \
  outputs/calibration/top/samples.json --output-dir outputs/calibration/top-resolved
```

Output is calibration data, not an installed station profile. Selecting these
results for the existing runtime remains a separate station configuration step.

Offline checks:

```bash
uv pip install --python .venv-yam-calibration/bin/python pytest
python -m pytest src/cap_harness/yam_real/calibration/test_pipeline.py -q
```
