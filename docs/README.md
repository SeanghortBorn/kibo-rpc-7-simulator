# Kibo-RPC 7th Developer Documentation Suite

Welcome to the comprehensive engineering, learning, and mission-mastery documentation for the **Kibo-RPC 7th (Int-Ball2) Simulator** workspace.

These guides are written directly from a full audit of the simulator's Docker infrastructure, ROS Melodic / Python 3 runtime, Gazebo physics configuration, Judge scoring engine, and user template code.

---

## Documentation Map

| # | Document | Audience | What You Will Learn |
|---|---|---|---|
| **01** | [System Architecture & Software Engineering](./01_SYSTEM_ARCHITECTURE.md) | All developers | Two-container Docker/ROS architecture, startup handshake, physics & coordinate systems, judge engine internals, and a technical review of the current codebase. |
| **02** | [Beginner's Line-by-Line Code Customization Guide](./02_CODE_CUSTOMIZATION_GUIDE.md) | Beginners | Safe vs. forbidden edits, line-by-line breakdown of `user_template.py` (every import, ROS client, callback, and method), `krpc_user.launch`, `CMakeLists.txt`, and safe coding patterns. |
| **03** | [Mission Completion Guide (Beginner → Expert)](./03_MISSION_COMPLETION_GUIDE.md) | Beginner → Expert | Step-by-step progression from a basic multi-checkpoint script to exact TSP route optimization, real-time pose/stability verification, smart retries, and expert `/ctl/wrench` + OpenCV ArUco strategies to beat the 300-second limit with Lv3 scores. |
| **04** | [API, Simulation & Troubleshooting Reference](./04_API_AND_SIMULATION_REFERENCE.md) | All developers | Quick-reference cheatsheet for all ROS Topics/Services/Actions/Params, environment flags (`LEVELS`, `SIM_MODE`, `ENABLE_DEBUG_MODE`), log inspection, and a troubleshooting playbook. |
| **05** | [Practice Workbook (Coach's 5-Milestone Plan)](./05_PRACTICE_WORKBOOK.md) | Self-paced learners | Hands-on coaching checklist with 5 progressive milestones, coding challenges, collapsible hints, and acceptance tests so you can conquer the mission yourself. |
| **Official** | [JAXA Programming Manual (EN)](./ProgrammingManual.md) / [(JA)](./ProgrammingManual_ja.md) | All developers | Official JAXA Kibo-RPC 7th setup, Web Simulator submission, and baseline API documentation. |

---

## Recommended Reading Path

- **Just starting out?**
  1. Read [02_CODE_CUSTOMIZATION_GUIDE.md](./02_CODE_CUSTOMIZATION_GUIDE.md) to understand every line of `user_template.py`.
  2. Follow **Stage 1** and **Stage 2** of [03_MISSION_COMPLETION_GUIDE.md](./03_MISSION_COMPLETION_GUIDE.md) to visit all checkpoints in optimal order and pass the goal.
  3. Keep [04_API_AND_SIMULATION_REFERENCE.md](./04_API_AND_SIMULATION_REFERENCE.md) open while running local simulations and reading logs.
- **Aiming for top leaderboard scores (All Lv3 + Maximum Time Bonus)?**
  1. Study the exact Judge math and physics parameters in [01_SYSTEM_ARCHITECTURE.md](./01_SYSTEM_ARCHITECTURE.md).
  2. Implement **Stage 2** (Held-Karp TSP + live pose/velocity gating) and **Stage 3** (custom `/ctl/wrench` trajectory control, pre-rotation, and vision verification) in [03_MISSION_COMPLETION_GUIDE.md](./03_MISSION_COMPLETION_GUIDE.md).

---

## Quick Command Cheatsheet

Run these from the repository root (`/home/seanghortborn/Projects/kibo-rpc-7/simulator` or your extracted `krpc7th-simulator/` directory):

```bash
# 1. Build the local simulator Docker images (first time or after updates)
bash ./build.sh

# 2. Run a local simulation (default: LEVELS=normal, SIM_MODE=regular)
bash ./simulation.sh

# 3. Run with custom difficulty and on-screen debug pose overlay
LEVELS=veryhard ENABLE_DEBUG_MODE=true bash ./simulation.sh

# 4. View the live simulation in your browser
# Open http://localhost

# 5. Replay the most recent simulation rosbag (e.g., 2x speed starting at 10s)
bash ./replay.sh 2 10

# 6. Package your code for Web Simulator submission
cd users && bash ./packing.sh my_submission
# Output: users/my_submission.tar.gz
```

---

## The Golden Rules of Safe Editing

> [!IMPORTANT]
> Only edit files inside **`users/catkin_ws/src/krpc_user/`**.
>
> **Do NOT modify**:
> - `users/catkin_ws/src/krpc_api_server/` or `users/catkin_ws/src/krpc_ib2_msgs/`
> - `docker/`, `rootfs/`, `rviz/`, `users/bootstrap/`, or `users/packing.sh`
> - Package name (`krpc_user`) in `package.xml` / `CMakeLists.txt` or the launch filename `krpc_user.launch`
> - The mandatory ROS interfaces in your node: `/ib2_user/start`, `/ib2_user/stop`, and `/ib2_user/ready`
