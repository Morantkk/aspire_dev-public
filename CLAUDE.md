# ASPIRE on a bimanual AIRBOT Play station

This repository is NVlabs ASPIRE v1.0 plus an adaptation of its real-robot path
(System 2) to two AIRBOT Play arms with G2 grippers and three RealSense D405
cameras. The adaptation has passed off-robot tests only. It has not run on
hardware.

## Where to start

- Procedure for hardware bring-up: [docs/airbot-bringup.md](docs/airbot-bringup.md).
  Follow it stage by stage. Its rules section is binding.
- Reference for the AIRBOT parts: [docs/airbot-real.md](docs/airbot-real.md).
- Upstream operator runbook: [docs/system2.md](docs/system2.md). Its commands use
  `.venv-system2` and `yam-servers`; on AIRBOT use the pixi tasks instead.

## Environment

Use pixi. Do not create other virtual environments and do not `pip install`.

```bash
pixi install && pixi install -e ros2 && pixi run -e ros2 build-msgs
pixi run test-airbot            # off-robot tests, expect 20 passed
```

`pixi run <task>` is the `default` environment (CAP server, calibration,
checks). `pixi run -e ros2 <task>` is the ROS 2 environment (arm servers, vendor
runtime). The task table is in docs/airbot-real.md.

## Rules for work on the real robot

- A person must be at the robot for every step marked **[HUMAN]** in the test
  plan. Stop and wait for that person; do not assume the answer.
- Move hardware only with the documented commands: `pixi run bringup ...` and
  `pixi run mcp-call ...`. Do not write ad-hoc scripts that publish ROS commands
  or call the arm servers.
- When a check fails, stop and report. Do not raise tolerances, widen joint
  limits or change `MAX_TARGET_STEP_RAD` / `STATE_TIMEOUT_S` to pass a check.
- Write results to `bringup-reports/<YYYYMMDD>.md` as you go.
- [AGENTS.md](AGENTS.md) holds the rules for the agent that operates the robot
  through MCP in the last stage. They do not replace the rules above.

## Code layout of the adaptation

| Path | Content |
| --- | --- |
| `src/cap_harness/yam_real/server/airbot_robot.py` | arm server: portal RPC to vendor ROS 2 interface |
| `src/cap_harness/yam_real/description/airbot_station/` | generated robot models (do not edit by hand) |
| `scripts/build_airbot_station.py` | generator of those models |
| `src/cap_harness/configs/yam_real/airbot-example/` | uncalibrated reference station profile |
| `scripts/airbot/` | bring-up checks, vendor runtime launch, fake vendor node |
| `ros_ws/src/` | AIRBOT ROS 2 message packages |
| `tests/test_airbot_station.py` | off-robot tests |

Commit messages are in English. One finished task is one commit.
