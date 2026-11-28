# 04. ROS API, Simulation Operations & Troubleshooting Reference

A concise, practical cheatsheet covering every ROS interface, simulator environment variable, log file, and common failure mode in Kibo-RPC 7th.

---

## 1. Complete ROS Interface Cheatsheet

### 1.1 Mission Event API (Served by `krpc_api_node`)

| ROS Name | Kind | Type (Python Import) | Purpose & Key Notes |
|---|---|---|---|
| `/event/mission_start` | Service | `krpc_ib2_msgs.srv.MissionStart` | Starts the 300 s mission timer. Call **first** before any checkpoint evaluation. |
| `/mission/get_checkpoints` | Service | `krpc_ib2_msgs.srv.CheckPoints` | Returns `res.success` and `res.message` (JSON string with `checkpoints`, `checkpoint_count`, `goalpoint_id`). |
| `/event/checkpoint_passed` | Action | `krpc_ib2_msgs.msg.CheckpointPassedAction` / `CheckpointPassedGoal` | Sends `checkpoint_id`. Blocks for **1.0 s** while Judge samples pose at 30 Hz. Returns `result.success` and `result.message` (e.g., `"checkpoint accepted: band=3"`). |
| `/event/mission_finished` | Service | `krpc_ib2_msgs.srv.MissionFinished` | Triggers final 1.0 s Goal hold evaluation at `goalpoint_id`, verifies all CPs passed, stops timer, and terminates simulation. |

### 1.2 Navigation, Control & Camera API (Served by Int-Ball2 Platform)

| ROS Name | Kind | Type (Python Import) | Purpose & Key Notes |
|---|---|---|---|
| `/sensor_fusion/navigation` | Topic | `ib2_msgs.msg.Navigation` | Live pose (`pose.pose.position`, `pose.pose.orientation`), velocity (`twist.linear`, `twist.angular`), acceleration (`a`), and `status` (~200 Hz, 0.1 s delay). |
| `/ctl/command` | Action | `ib2_msgs.msg.CtlCommandAction` / `CtlCommandGoal` / `CtlCommandResult` / `CtlStatusType` | High-level movement (`MOVE_TO_ABSOLUTE_TARGET=40`, `MOVE_TO_RELATIVE_TARGET=30`, `STOP_MOVING=20`). Success = `CtlCommandResult.TERMINATE_SUCCESS (0)`. |
| `/ctl/status` | Topic | `ib2_msgs.msg.CtlStatus` | Current control state (`KEEP_POSE=10`, `MOVE_TO_ABSOLUTE_TARGET=40`, `KEEPING_POSE_BY_COLLISION=11`, etc.). |
| `/ctl/wrench` | Topic | `geometry_msgs.msg.WrenchStamped` | Direct `body`-frame translational `force` [N] and rotational `torque` [N·m]. Do not mix with active `/ctl/command` goals. |
| `/camera_main/image_raw` | Topic | `sensor_msgs.msg.Image` | Raw front camera image. Use `cv_bridge` to convert to OpenCV `numpy` array. |
| `/camera_main/camera_info` | Topic | `sensor_msgs.msg.CameraInfo` | Camera intrinsics `K` (3×3) and distortion `D` for `cv2.aruco.estimatePoseSingleMarkers`. |

### 1.3 Mandatory User Program Lifecycle API

| ROS Name | Kind | Type | Mandatory Requirement |
|---|---|---|---|
| `/ib2_user/start` | Topic (Sub) | `platform_msgs.msg.UserLogic` | Triggers mission start. Guard against duplicate delivery. |
| `/ib2_user/stop` | Service (Srv) | `platform_msgs.srv.StopProcessingUserNode` | Cancel all active Actions, stop mission loops, return `SUCCESS (0)`. |
| `/ib2_user/ready` | Param | `bool` (`True`) | Set **last** in `__init__` after all subscribers/services are registered. |

---

## 2. Local Simulator Environment Variables

You can pass environment variables directly before `bash ./simulation.sh` to customize local testing without editing any simulator files:

| Variable | Values (Default) | Effect |
|---|---|---|
| `LEVELS` | `easy`, `normal` *(default)*, `hard`, `veryhard` | Controls number of checkpoints (6, 8, 10, or 12). |
| `SIM_MODE` | `regular` *(default)*, `beginners` | `regular` evaluates Position + Centering + Roll; `beginners` evaluates Position only. |
| `ENABLE_DEBUG_MODE` | `false` *(default)*, `true` | Displays Int-Ball2's live `X, Y, Z` coordinates in the top-right corner of the RViz window! |
| `execution_time` | e.g., `6m`, `10m` *(default)* | Container watchdog timeout (minutes). |
| `USERS_DIR_OVERRIDE` | path *(default `./users`)* | Run an alternate user workspace directory without overwriting `./users`. |

**Examples:**
```bash
# Test maximum difficulty with live XYZ overlay in RViz
LEVELS=veryhard ENABLE_DEBUG_MODE=true bash ./simulation.sh

# Test beginner mode (position-only scoring) with 6 checkpoints
LEVELS=easy SIM_MODE=beginners bash ./simulation.sh

# Replay the latest run at 3x speed starting from 15 seconds
bash ./replay.sh 3 15
```

---

## 3. Where to Find Every Log & Artifact

After each run, artifacts are archived in `share/logs/<YYYYMMDDHHMMSS>/` and copied to `share/logs/latest/`:

| File Path (under `share/logs/latest/`) | What It Contains & When to Check It |
|---|---|
| `judge_module_logs/result.json` | **Primary Scorecard**: `Illegal`, `mission.duration_sec`, per-checkpoint `success` / `level` / `reason`, and `goal.success` / `reason`. |
| `user_programs_logs/user_program_output.log` | **Your Node's Logs**: Clean filtered stdout + `rospy.log*` output from `/krpc_user`. Check this first when debugging your code! |
| `user_programs_logs/ros/krpc_user_console.log` | Full raw console output of `krpc_user.launch` (includes both `krpc_api_node` and `krpc_user`, plus Python tracebacks). |
| `cheat_sheet.json` | Exact randomized checkpoints, `marker_pose`, `score_bands`, `attitude`, and `Goal` for that run. |
| `judge_module_logs/judge.log` | Detailed Judge evaluation logs (including `samples`, `inside_ratio`, and exact rejection reasons). |
| `judge_module_logs/game.log` | High-level simulator boot, handshake, and shutdown timeline from `run.sh`. |
| `judge_module_logs/localization_history.txt` | 10 Hz JSONL log of Int-Ball2's pose throughout the mission. |
| `simulation.bag` | Full ROS bag recording (replayed via `bash ./replay.sh`). |

---

## 4. Troubleshooting Playbook

| Symptom | Root Cause | Fix |
|---|---|---|
| **`goal.success` is `false` with `"checkpoint left outermost margin"`** | Called `/event/mission_finished` while not at `goalpoint_id` (CP 12), or drifted away from CP 12 before calling finish. | Always visit `goalpoint_id` **last**, pass it, and call `/event/mission_finished` immediately while still holding steady inside CP 12. |
| **`goal.success` is `false` with `"checkpoints not passed: ..."`** | Reached CP 12 and called `/event/mission_finished`, but skipped one or more checkpoints (or forgot to call `/event/checkpoint_passed(12)` itself!). | Ensure **every** active checkpoint — **including `goalpoint_id` (12)** — returns `success == True` from `/event/checkpoint_passed` before calling `/event/mission_finished`. |
| **Checkpoint fails with `"checkpoint left outermost margin"` / `"centering..."` / `"roll..."`** | Int-Ball2 was still moving/overshooting or pushed by airflow during the 1.0 s hold window. | Wait for `/sensor_fusion/navigation` to confirm position `≤ 0.08 m`, centering `≤ 8°`, roll `≤ 8°`, and low velocity before calling `/event/checkpoint_passed`. Retry on failure. |
| **Got Lv2 or Lv1 instead of Lv3** | At least 1 of the ~30 samples in the 1.0 s hold window exceeded `0.10 m` or `10°`. | Tighten your pre-evaluation gate (`≤ 0.07–0.08 m`, `≤ 7–8°`) and ensure velocity is near zero (`≤ 0.015 m/s`). |
| **`/ib2_user/start was not delivered ... Aborting`** | Your node crashed on startup (syntax/import error), changed node name from `'krpc_user'`, or never set `/ib2_user/ready = True`. | Inspect `share/logs/latest/user_programs_logs/ros/krpc_user_console.log` for Python tracebacks or build errors. |
| **First `/ctl/command` move does nothing or hangs** | `send_goal()` called before `/ctl/command` action server connected. | Always call `self.__command.wait_for_server(rospy.Duration(10.0))` before sending goals. |
| **Cannot open `http://localhost` in browser** | Port 80 is already in use on the host, or `krpc` container exited early. | Check `docker ps` / terminal logs; if port 80 conflicts, change `80:80` to e.g. `8080:80` in `docker-compose.yaml` (locally only) and open `http://localhost:8080`. |
| **Python script fails with `Permission denied` or runs Python 2** | Missing executable bit or wrong shebang. | Ensure line 1 is `#!/usr/bin/python3` and run `chmod +x users/catkin_ws/src/krpc_user/scripts/user_template.py`. |

---

## 5. Pre-Submission Checklist (`packing.sh`)

Before uploading to `https://jaxa.krpc.jp/user-auth`:
- [ ] Removed any temporary/backup files (e.g., `user_template.py.backup`) from `users/catkin_ws/src/krpc_user/`.
- [ ] Did **not** modify `krpc_api_server`, `krpc_ib2_msgs`, package name, or `krpc_user.launch` filename.
- [ ] Verified `/ib2_user/start`, `/ib2_user/stop`, and `/ib2_user/ready` are intact and tested.
- [ ] Passed local tests on `normal` and `veryhard` with `Illegal: false` and `goal.success: true` under 300 s.
- [ ] Created clean archive from `users/`:
  ```bash
  cd users
  bash ./packing.sh my_submission
  ```
- [ ] Confirmed `users/my_submission.tar.gz` contains `catkin_ws/src/krpc_user/...` and tested it on the Web Simulator (ARM64).
