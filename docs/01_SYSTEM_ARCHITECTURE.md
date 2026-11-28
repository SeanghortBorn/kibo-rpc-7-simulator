# 01. System Architecture & Software Engineering

This document provides a comprehensive engineering breakdown of the **Kibo-RPC 7th (Int-Ball2) Simulator** workspace: how its containers, ROS nodes, physics plugins, random environment generator, API server, and Judge engine fit together, followed by a software engineering review of the current project state.

---

## 1. High-Level System Overview

Kibo-RPC 7th simulates **JAXA's Int-Ball2**, a spherical free-flying intra-vehicular camera drone operating inside the **Japanese Experiment Module ("Kibo" / JPM)** aboard the International Space Station (ISS).

The simulator is built on:
- **OS & Container Runtime**: Ubuntu 18.04 (`bionic`) inside Docker (`krpc/intball-simulator:latest` and `krpc/krpc-replay:latest`)
- **Robotics Middleware**: **ROS 1 Melodic** with a **Python 3.6.9** overlay (`~/ros_python3_ws` providing Python 3 `cv_bridge`, `tf2_py`, and `tf2_ros`)
- **Physics & Visualization**: **Gazebo 9.19** (headless simulation) + **RViz** rendered over **noVNC** at `http://localhost:80`
- **Computer Vision & Scientific Stack**: **OpenCV 3.3.1** (compiled from source with `opencv_contrib` / `cv2.aruco`), `numpy`, `scipy`, `scikit-learn`, `C++14` (GCC 7.5.0)

---

## 2. Container & Network Architecture

The local simulator (`docker-compose.yaml`) orchestrates **two isolated Docker containers** communicating over a private Docker bridge network named `krpc`:

```mermaid
flowchart LR
    subgraph Host["Host Machine (Linux / WSL2)"]
        Browser["Web Browser<br/>http://localhost:80"]
        Share["./share/logs/<br/>(Shared Volume)"]
        UsersVol["./users/<br/>(Participant Code)"]
    end

    subgraph Net["Docker Bridge Network: krpc"]
        subgraph Sim["Container: krpc (ROS Master :11311)"]
            VNC["noVNC + Xvfb (:1)<br/>Port 80"]
            Gen["generate_objects.py<br/>(Random Env Generator)"]
            Gazebo["Gazebo 9.19<br/>(ISS + Int-Ball2 Physics)"]
            FS["Flight Software<br/>(ctl_only, fsm, nav)"]
            RViz["RViz + Status Indicator"]
            Judge["judge.py<br/>(Referee & Scorer)"]
            Rec["Flight Recorder &<br/>rosbag record"]
        end

        subgraph User["Container: krpc-user"]
            Build["build-user.sh<br/>(catkin_make)"]
            API["krpc_api_node.py<br/>(Mission Event API)"]
            UserNode["krpc_user<br/>(user_template.py / C++)"]
        end
    end

    Browser <--> VNC
    Gen --> Share
    Judge --> Share
    Rec --> Share
    UsersVol <--> User
    UserNode <-->|"Topics / Services / Actions"| FS
    UserNode <-->|"Mission API"| API
    API <-->|"/gs/data & /krpc/judge/evaluate_checkpoint"| Judge
    FS <--> Gazebo
```

### Key Container Details

| Component | Container `krpc` | Container `krpc-user` |
|---|---|---|
| **Image** | `krpc/intball-simulator:latest` | `krpc/intball-simulator:latest` |
| **ROS Master** | `ROS_MASTER_URI=http://krpc:11311` | `ROS_MASTER_URI=http://krpc:11311` |
| **ROS Hostname** | `ROS_HOSTNAME=krpc` | `ROS_HOSTNAME=krpc-user` |
| **Entrypoint** | `/startup.sh` (VNC) + `/run.sh` | `./build-user.sh && ../../bootstrap/boot-ib2.sh` |
| **Shared Mounts** | `./share:/tmp/share`, `./rootfs/krpc:/krpc:ro`, `./rviz/...` | `./share:/tmp/share`, `./users:/users` |
| **Responsibility** | Simulation physics, scoring, visualization, recording, watchdog | Compiles participant workspace and runs `krpc_api_node` + `krpc_user` |

> [!NOTE]
> `simulation.sh` runs `docker compose up --abort-on-container-exit --exit-code-from krpc`, meaning the entire simulation tears down automatically as soon as `krpc` finishes (either when your program calls `/event/mission_finished` or when the watchdog timer expires).

---

## 3. End-to-End Lifecycle & Synchronization Handshake

Because two containers boot concurrently, the simulator uses **ROS Parameters** and **latched Topics** as synchronization barriers so your program never starts before Gazebo, navigation, and the Judge are ready.

```mermaid
sequenceDiagram
    participant Run as krpc (/run.sh)
    participant Gen as generate_objects.py
    participant Sim as Gazebo / RViz / ctl_only
    participant Judge as judge.py
    participant Boot as krpc-user (boot-ib2.sh)
    participant API as krpc_api_node
    participant User as krpc_user (Your Code)

    Run->>Gen: Generate cheat_sheet.json (-l LEVELS)
    Gen-->>Run: Save to share/logs/<ts> & latest/
    Run->>Sim: Launch Gazebo, spawn ISS, launch RViz, nav, ctl_only, fsm
    Run->>Sim: Delete /iss_description (anti-cheat)
    Run->>Judge: Start judge.py, status_indicator, flight_recorder, rosbag
    Run->>Sim: Unpause Gazebo (gz world -p 0)
    Judge-->>Run: Set /krpc/judge_ready = true
    Run-->>Boot: Set /krpc/ready = true

    Note over Boot: build-user.sh (catkin_make) completes.<br/>Waits for /krpc/ready == true.
    Boot->>API: Launch krpc_api_node (loads cheat_sheet.json)
    Boot->>User: Launch krpc_user
    User-->>Run: Set /ib2_user/ready = true

    Run->>User: Publish latched /ib2_user/start (UserLogic id=0)
    User->>API: Service /event/mission_start
    API->>Judge: Publish /gs/data {"status": "Mission Start"}
    User->>API: Service /mission/get_checkpoints
    API-->>User: JSON list of checkpoints + goalpoint_id

    loop For each checkpoint (ending with goalpoint_id)
        User->>Sim: Action /ctl/command (MOVE_TO_ABSOLUTE_TARGET)
        Sim-->>User: TERMINATE_SUCCESS
        User->>API: Action /event/checkpoint_passed(id)
        API->>Judge: Service /krpc/judge/evaluate_checkpoint(id)
        Note over Judge: Collects /sensor_fusion/navigation<br/>at 30 Hz for 1.0s hold window
        Judge-->>API: success, selected_band (Lv1-Lv3)
        API-->>User: CheckpointPassedResult
    end

    User->>API: Service /event/mission_finished
    API->>Judge: Publish /gs/data {"status": "Mission Finish"}
    Note over Judge: Re-evaluates goal CP for 1.0s<br/>& checks all CPs passed
    Judge-->>Run: Writes result.json & finish_report
    Run->>User: Service /ib2_user/stop & rosnode kill /krpc_user
    Run->>Run: Stop rosbag & save all logs to share/logs/<ts> & latest/
```

---

## 4. Subsystem Engineering Deep Dive

### 4.1 Physics, Dynamics & Sensor Model (`sim.yaml`)

Located at `docker/ros_overlay/src/platform_sim/simulation/ib2_gazebo/sim/sim.yaml`, the Gazebo simulation models real microgravity orbital effects inside Kibo:

| Property | Value / Behavior | Impact on Your Program |
|---|---|---|
| **Mass & Radius** | `mass = 3.216 kg`, `radius = 0.10 m` (20 cm diameter) | High inertia for a small drone; stopping takes time and braking force. Keep ≥ 0.10 m clearance from walls/racks. |
| **Propulsion (8 Fans)** | 8 canted fans, `0.06 N` nominal thrust each (`stddev = 0.012 N`), 2nd-order low-pass filter (`tau = 0.01 s`) | Maximum acceleration is small (~0.04–0.06 m/s²). Fast, aggressive maneuvers can saturate fans and cause overshoot. |
| **Airflow Disturbance** | 3D wind field (`jpm_airflow_*.pcd`), drag torque `kappa = 0.06`, `0.5%` force/torque noise | **Critical**: Int-Ball2 experiences real cabin ventilation currents! Even when stationary, airflow can gently push the vehicle out of a 0.10 m Lv3 sphere during the 1.0 s hold window. |
| **Navigation Delay & Noise** | `delay = 0.1 s`, nominal `200 Hz`, Gaussian noise on pos (~2 mm), vel (~5 mm/s), att (~0.01°) | Control loops using `/ctl/wrench` must account for 100 ms latency. |
| **Orbital Dynamics (Hill's Eq.)** | ISS orbit rate `0.0667 deg/s` | Small Coriolis/centrifugal accelerations during long flights. |
| **Magnetic Docking Force** | Active within `0.058 m` of the Docking Station | Near the dock (`[0, 0, 0]`), magnetic forces pull Int-Ball2 toward the dock interface. |
| **Camera Mounting** | Front-mounted at `[x=+0.14, y=0.0, z=0.0]` m in `body` frame | Camera optical axis aligns with Int-Ball2's `+X` (forward) axis. |

### 4.2 Coordinate Systems

Understanding coordinate frames is essential for navigation, attitude control, and vision:

1. **DS / ISS Reference Frame (`iss_body`) — Primary Navigation Frame**
   - Origin `[0, 0, 0]` is at the Docking Station (DS) reference inside Kibo.
   - All checkpoint positions (`position`), marker positions (`marker_pose.position`), `/sensor_fusion/navigation` poses, and `MOVE_TO_ABSOLUTE_TARGET` goals use this frame.
   - **Safe Area (Flyable Box)**:
     - `X ∈ [0.20, 7.00]` m (along the length of the Kibo JPM aisle)
     - `Y ∈ [-0.80, 0.85]` m (port/starboard width)
     - `Z ∈ [0.00, 1.68]` m (deck/overhead height)
2. **Vehicle Body Frame (`body`)**
   - `+X`: Forward (main camera optical axis)
   - `+Y`: Left
   - `+Z`: Up
   - Used by `MOVE_TO_RELATIVE_TARGET` and `/ctl/wrench` (`force` in Newtons, `torque` in N·m).
3. **OpenCV Camera Frame (for ArUco Pose Estimation)**
   - `+X_cam`: Right in image (corresponds to `-Y_body`)
   - `+Y_cam`: Down in image (corresponds to `-Z_body`)
   - `+Z_cam`: Forward out of lens (corresponds to `+X_body`)
4. **Gazebo World Frame** (internal to simulator/RViz visualization only)
   - Related to DS coordinates by:
     `Gazebo.x = 10.9358938 - DS.y`, `Gazebo.y = -3.4765598 - DS.x`, `Gazebo.z = 5.6432212 - DS.z`.
   - Your user code does **not** need Gazebo world coordinates — always work in `iss_body` (or `body` for relative commands).

### 4.3 Random Environment Generator (`generate_objects.py`)

At the start of each simulation, `rootfs/krpc/random_env_generator/generate_objects.py` reads `files/input/area_config.json` (which defines 12 fixed AR markers on Kibo racks/panels) and generates `cheat_sheet.json`:

- **Difficulty Presets (`LEVELS` env var)**:
  - `easy`: 6 checkpoints
  - `normal`: 8 checkpoints *(default)*
  - `hard`: 10 checkpoints
  - `veryhard`: 12 checkpoints
- **Goal Checkpoint**: Marker **ID 12** (`Bay0_Closeout_Panel` at `[0.0, -0.059, -0.1024]`) is **always** selected as the goal (`Goal.checkpoint_id = 12`).
- **Randomized Checkpoint Pose**:
  - For each selected marker, a target position is sampled `0.5 m` in front of the marker with random yaw (`±20°`) and pitch (`±15°`), constrained to lie inside `SafeArea`.
  - A target attitude quaternion (`attitude.quaternion`) is generated pointing `+X` directly from the checkpoint position toward the marker, with a **random roll angle (`-180°` to `+180°`)** around the line of sight!

### 4.4 API Server (`krpc_api_node.py` & `cheat_sheet_loader.py`)

Runs inside the `krpc-user` container (launched by `krpc_user.launch`):
- Loads `cheat_sheet.json` once at startup via `CheatSheetLoader`.
- Exposes the participant-facing Mission Event API:
  - `/mission/get_checkpoints` (Service) → returns serialized JSON of all active checkpoints and `goalpoint_id`.
  - `/event/mission_start` (Service) → publishes `{"status": "Mission Start"}` to `/gs/data`.
  - `/event/mission_finished` (Service) → publishes `{"status": "Mission Finish"}` to `/gs/data`.
  - `/event/checkpoint_passed` (Action) → calls `/krpc/judge/evaluate_checkpoint` synchronously on the Judge node and returns `CheckpointPassedResult(success, message)`.

### 4.5 Judge Engine (`judge.py`)

Runs inside the `krpc` container (`kibo_rpc_judge` node) and is the source of truth for scoring:

1. **Mission Timer**: Starts on `Mission Start`, stops on `Mission Finish`. The mission time limit displayed on the scoreboard is **300 seconds (5 minutes)**.
2. **Hold-Time Evaluation (`evaluate_checkpoint_hold`)**:
   - When `/event/checkpoint_passed(id)` is invoked, the Judge opens a **1.0-second** sampling window (`checkpoint_hold_seconds = 1.0`) and collects poses from `/sensor_fusion/navigation` at **30 Hz** (~30 samples).
   - **Strict All-Samples Rule**: **Every single sample** in the 1.0 s window must stay within the outermost band (`Lv1`). If even 1 sample drifts outside, the checkpoint fails (`success = False`).
   - **Worst-Case Level Rule**: For each sample, the Judge computes three independent levels:
     - **Position (`distance_band`)**: Euclidean distance to `checkpoint.position`:
       - `≤ 0.10 m` → Lv3 | `≤ 0.20 m` → Lv2 | `≤ 0.30 m` → Lv1 | `> 0.30 m` → Fail (0)
     - **Camera Centering (`centering_band`)**: Angle between Int-Ball2's actual `+X` forward axis and the vector `(marker_position - ib2_position)`:
       - `≤ 10.0°` → Lv3 | `≤ 20.0°` → Lv2 | `≤ 30.0°` → Lv1 | `> 30.0°` → Fail (0)
     - **Roll around Line of Sight (`roll_band`)**: Difference in twist angle around `view_axis` between `ib2_quaternion` and `attitude.quaternion`:
       - `≤ 10.0°` → Lv3 | `≤ 20.0°` → Lv2 | `≤ 30.0°` → Lv1 | `> 30.0°` → Fail (0)
     - Sample level = `min(distance_band, centering_band, roll_band)`.
     - Final checkpoint level = `min(sample level across all ~30 samples)`.
   - *Note*: In `SIM_MODE=beginners`, centering and roll are ignored (only position is evaluated).
   - **Retry & Duplicate Rules**:
     - If a checkpoint **fails**, you may adjust your pose and call `/event/checkpoint_passed(id)` again.
     - Once a checkpoint **succeeds**, calling it again returns `False` (`"checkpoint already passed"`).
3. **Goal Evaluation (`judge_finish`)**:
   - Triggered when you call `/event/mission_finished`.
   - Performs **two mandatory checks**:
     1. Re-evaluates the goal checkpoint (`goalpoint_id = 12`) over a **1.0-second hold window** right at `Mission Finish`.
     2. Verifies that **every active checkpoint (including `goalpoint_id`)** has already passed via `/event/checkpoint_passed`.
   - Therefore, your robot **must pass `goalpoint_id` last and remain stationary inside its Lv3 zone while calling `/event/mission_finished`**.
4. **Anti-Cheat (`illegal_callback`)**:
   - `/iss_description` is deleted from ROS params after RViz loads. Any unauthorized access published to `/krpc/comm/illegal` marks `"Illegal": true` in `result.json`.

### 4.6 Observability & Replay Subsystem

- **`krpc_status_indicator.py`**: Publishes RViz `OverlayText` HUDs (status, scoreboard, countdown timer, optional `--debug` live XYZ pose) and 3D `Marker` spheres (red = Lv3, green = Lv2, cyan = Lv1), white Lv3 centering cones, and the yellow `SafeArea` bounding box.
- **`krpc_flight_recorder.py`**: Samples pose at 1 Hz to `data.json` and `ib2.log`.
- **`rosbag record`**: Records all topics (except `*airflow*`) into `simulation.bag` (bzip2 compressed) for deterministic offline replay via `bash ./replay.sh`.
- **Log Extraction (`run.sh`)**: Parses `krpc_user_console.log` to produce a clean `share/logs/latest/user_programs_logs/user_program_output.log` containing only `/krpc_user` logs.

---

## 5. Software Engineering Audit of Your Current Project

A review of the current workspace (`users/catkin_ws/src/krpc_user/`) and latest simulation log (`share/logs/latest/judge_module_logs/result.json`) reveals the following baseline state and engineering gaps:

| Area | Current State in `user_template.py` | Risk / Gap | Recommended Engineering Fix |
|---|---|---|---|
| **Mission Scope** | Only visits the single lowest-ID checkpoint (`CP 1`), then calls `mission_finished`. | Latest run passed only 1/8 checkpoints (33.83 s) and failed `goal` (`"checkpoint left outermost margin"`). | Parse all checkpoints, compute optimal route ending at `goalpoint_id`, and visit every checkpoint. |
| **Action Server Startup Race** | Calls `self.__command.send_goal(goal)` without calling `self.__command.wait_for_server()` first. | If `/ctl/command` is slow to connect, the first movement goal can be silently dropped. | Call `self.__command.wait_for_server(rospy.Duration(10.0))` before sending goals. |
| **Infinite Waits** | `wait_for_service()`, `wait_for_server()`, and `wait_for_result()` loops have no finite timeouts. | A stalled service or stuck controller will hang the node until the 10-minute container watchdog kills it. | Add explicit per-call timeouts and a global mission deadline check (`< 300 s`). |
| **No Pose/Stability Verification** | Immediately calls `/event/checkpoint_passed` after `TERMINATE_SUCCESS` without checking `/sensor_fusion/navigation`. | Airflow or controller deadband can leave Int-Ball2 at Lv2/Lv1 or drifting out during the 1.0 s hold. | Subscribe to `/sensor_fusion/navigation`, verify distance, centering, roll, and low velocity before triggering evaluation. |
| **No Retry / Error Recovery** | Returns immediately from `__run_user_flow` if any move or checkpoint fails. | A single transient abort or hold-window drift aborts the entire mission (0 goal score). | Implement bounded retries (e.g., 2–3 attempts) with re-commanding on failure. |
| **Stop Handling** | `__stop_processing` only cancels `self.__command`, not `self.__checkpoint_client`, and doesn't set a stop flag to break out of loops. | A multi-checkpoint loop could continue sending goals after `/ib2_user/stop` is called. | Add a thread-safe `self.__stop_requested` event (`threading.Event`) checked before every step, and cancel both action clients on stop. |
| **Workspace Hygiene** | `user_template.py.backup` exists alongside `user_template.py`. | `packing.sh` archives everything in `catkin_ws/src`; stray backup files bloat submissions. | Use Git for version control and remove `.backup` files before submitting. |

---

**Next**: Read [02. Beginner's Line-by-Line Code Customization Guide](./02_CODE_CUSTOMIZATION_GUIDE.md) to master every single line of `user_template.py` and the `krpc_user` package.
