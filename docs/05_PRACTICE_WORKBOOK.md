# 05. Kibo-RPC 7th Practice Workbook (Coach's 5-Milestone Plan)

Welcome to your hands-on **Mission Conquest Workbook**!
Unlike [03_MISSION_COMPLETION_GUIDE.md](./03_MISSION_COMPLETION_GUIDE.md) (which gives full reference solutions), this workbook is structured like a **personal coaching program**: you write the code yourself, test it in the simulator, verify your results in `result.json`, and only open the collapsible **Hints** if you get stuck.

---

## Your Progress Tracker

Check off each milestone as you conquer it:

- [ ] **Milestone 1**: Multi-Checkpoint & Goal Basics (`easy` — 6/6 CPs + Goal Pass)
- [ ] **Milestone 2**: Defensive ROS, Timeouts, Stop Safety & Retries (`normal` — 8/8 CPs + Goal Pass)
- [ ] **Milestone 3**: Optimal Route Planning / TSP (`veryhard` — 12/12 CPs under 300 s)
- [ ] **Milestone 4**: Live Pose & Stability Gating (`veryhard` — 12/12 **all Lv3** + Goal Pass)
- [ ] **Milestone 5**: Speed Optimization, Stress Testing & Web Simulator Submission (ARM64 verified)

---

## Milestone 1 — Multi-Checkpoint & Goal Basics

### Goal
Transform `users/catkin_ws/src/krpc_user/scripts/user_template.py` from visiting 1 checkpoint to visiting **every** active checkpoint and passing the **Goal**.

### What You Need to Know
1. `/mission/get_checkpoints` returns a JSON string with:
   - `"checkpoints"`: list of all active checkpoints (`6`, `8`, `10`, or `12` depending on `LEVELS`)
   - `"goalpoint_id"`: integer ID of the Goal checkpoint (usually `12`)
2. When you call `/event/mission_finished`, the Judge checks **both**:
   - Every active checkpoint (including `goalpoint_id`) has already passed via `/event/checkpoint_passed`.
   - Int-Ball2 is **currently holding inside `goalpoint_id`** for `1.0 s` right at `Mission Finish`.

### Your Coding Tasks
1. Replace `__resolve_first_checkpoint_target()` with a method that parses and returns **all** checkpoints (each with `checkpoint_id`, `position`, `quaternion`) **and** `goalpoint_id`.
2. In `__run_user_flow()`, split the list so `goalpoint_id` is **always last**.
3. Call `self.__command.wait_for_server(...)` before sending your first movement goal.
4. Loop through every checkpoint in order: move to it, then call `__notify_checkpoint_passed(cp['checkpoint_id'])`.
5. Only after the loop finishes (while still sitting at `goalpoint_id`), call `__notify_mission_finished()`.

<details>
<summary>Need a Hint? (Click to expand)</summary>

- Parse `goal_id = payload.get('goalpoint_id')`.
- Separate checkpoints cleanly:
  ```python
  regular = [cp for cp in checkpoints if cp['checkpoint_id'] != goal_id]
  goal = [cp for cp in checkpoints if cp['checkpoint_id'] == goal_id]
  route = sorted(regular, key=lambda c: c['checkpoint_id']) + goal
  ```
- Remember to also keep `marker_pose['position']` in each parsed dict—you'll need it in Milestone 4!

</details>

### Test & Acceptance Criteria
```bash
LEVELS=easy bash ./simulation.sh
```
Open `share/logs/latest/judge_module_logs/result.json` and confirm:
- [ ] `"Illegal": false`
- [ ] All 6 checkpoints have `"success": true`
- [ ] `"goal": { "success": true, ... }`
- [ ] Check `"duration_sec"` — note how long it took!

---

## Milestone 2 — Defensive ROS, Timeouts, Stop Safety & Retries

### Goal
Make your program rock-solid so a single hiccup (slow startup, movement abort, airflow drift, or stop signal) never hangs or kills your mission.

### What You Need to Know
- `wait_for_service()` and `wait_for_server()` without timeouts can hang forever.
- If a checkpoint evaluation fails (`result.success == False`), the Judge **allows you to retry**! (Whereas if it already passed, calling it again returns `"checkpoint already passed"`.)
- `/ib2_user/stop` runs on a separate ROS thread; your mission loop needs a thread-safe flag (`threading.Event`) so it exits cleanly if stopped.

### Your Coding Tasks
1. Add `self.__stop_event = threading.Event()` in `__init__` (before `/ib2_user/ready`!). Set it in `__stop_processing`, cancel **both** `self.__command` and `self.__checkpoint_client`, and check `self.__stop_event.is_set()` in all loops.
2. Add finite timeouts to `wait_for_service(..., timeout=10.0)`, `wait_for_server(rospy.Duration(10.0))`, and your movement wait loop (e.g., `45.0 s` max per move; call `cancel_goal()` on timeout).
3. Add a bounded retry loop (e.g., up to 2–3 attempts) per checkpoint: if moving fails or `checkpoint_passed` returns `False`, re-command the pose and try again.
4. Track elapsed mission time using `rospy.Time.now()` after `/event/mission_start` and log it after every checkpoint.

<details>
<summary>Need a Hint? (Click to expand)</summary>

- Track elapsed seconds:
  ```python
  elapsed = (rospy.Time.now() - self.__mission_start_time).to_sec()
  ```
- In `__move_to_checkpoint`, record `start = rospy.Time.now()` before `send_goal(goal)` and inside the `while` loop check:
  ```python
  if (rospy.Time.now() - start).to_sec() > timeout_sec:
      self.__command.cancel_goal()
      return False
  ```
- Set `target.header.frame_id = 'iss_body'` and `target.header.stamp = rospy.Time.now()` on your `PoseStamped`.

</details>

### Test & Acceptance Criteria
```bash
LEVELS=normal bash ./simulation.sh
```
Check `share/logs/latest/judge_module_logs/result.json` and `user_program_output.log`:
- [ ] All 8 checkpoints pass (`"success": true`) + `"goal": { "success": true }`
- [ ] Your logs clearly print elapsed time and result for every checkpoint
- [ ] No unhandled exceptions or stack traces in `user_programs_logs/ros/krpc_user_console.log`

---

## Milestone 3 — Optimal Route Planning (Beat the 300s Clock)

### Goal
Clear **`LEVELS=veryhard` (all 12 checkpoints)** comfortably under the 300-second time limit by eliminating wasted zigzag travel.

### Why This Matters
In Kibo (`X ∈ [0.2, 7.0]` m), visiting checkpoints in numerical ID order (`1 → 2 → ... → 11 → 12`) makes Int-Ball2 fly back and forth down the corridor repeatedly. Finding the shortest path saves **10–15+ meters** of travel and huge chunks of time.

### Your Coding Tasks
1. Create a clean helper module (e.g., `users/catkin_ws/src/krpc_user/scripts/route_planner.py`) or helper function inside `user_template.py`.
2. Implement a route planner that starts from Int-Ball2's current position (or `[0.0, 0.0, 0.0]` / Dock), visits all non-goal checkpoints, and **always ends at `goal_cp`**:
   - **Starter option**: Greedy Nearest Neighbor (always fly to the closest unvisited non-goal checkpoint, then finish at `goal_cp`).
   - **Pro option**: Exact **Held-Karp Dynamic Programming (TSP)** — since `N ≤ 11`, it runs in `< 1 ms` and guarantees the mathematically shortest path!
3. Log your planned route order and total planned distance (in meters) before flying, and compare against ID-order distance!

<details>
<summary>Need a Hint? (Click to expand)</summary>

- **Nearest Neighbor** takes ~10 lines of Python: keep an `unvisited` list, start at `cur_pos`, repeatedly `min(unvisited, key=lambda cp: dist_3d(cur_pos, cp['position']))`, then append `goal_cp`.
- Once Nearest Neighbor works, upgrade to **Held-Karp DP** (see [03_MISSION_COMPLETION_GUIDE.md §3.1](./03_MISSION_COMPLETION_GUIDE.md#31-exact-optimal-route-planning-held-karp-tsp) if you want to check your math).
- **Bonus**: Rotation also takes time! Try adding a small angular cost term (`angle_rad * weight`) to the distance metric and measure if your `duration_sec` drops further.

</details>

### Test & Acceptance Criteria
```bash
LEVELS=veryhard ENABLE_DEBUG_MODE=true bash ./simulation.sh
```
- [ ] All 12 checkpoints pass + Goal passes
- [ ] `"duration_sec"` is well under `300.0` seconds
- [ ] Compare your `duration_sec` before and after route optimization!

---

## Milestone 4 — Live Pose & Stability Gating (Consistent Lv3)

### Goal
Achieve **Lv3 on every single checkpoint** (even in Kibo cabin airflow!) by verifying your own pose and velocity *before* asking the Judge to evaluate.

### What You Need to Know
- The Judge samples `/sensor_fusion/navigation` at **30 Hz for 1.0 second** and grades you on the **worst** sample out of ~30.
- Lv3 thresholds:
  - 3D position error `≤ 0.10 m`
  - Camera centering angle `≤ 10.0°` (between your `+X` body axis and vector to `marker_pose.position`)
  - Roll error `≤ 10.0°` (twist around line-of-sight vs `attitude.quaternion`)

### Your Coding Tasks
1. Uncomment and enable the `/sensor_fusion/navigation` subscriber in `__init__`. Protect your stored pose and velocity with a `threading.Lock()`.
2. Write a helper that reads the latest navigation state and computes:
   - `pos_err` (3D Euclidean distance to `cp['position']`)
   - `speed` (`||twist.linear||`)
   - `centering_deg` and `roll_deg` (using your `marker_pose['position']` and `attitude['quaternion']`)
3. After `__move_to_checkpoint` returns, wait briefly (up to e.g. `2.0 s`) until Int-Ball2 is **inside tight safety margins** (e.g., `pos_err ≤ 0.08 m`, `centering_deg ≤ 8.0°`, `roll_deg ≤ 8.0°`, `speed ≤ 0.015 m/s`).
4. If it hasn't settled inside those margins after `2.0 s`, re-send the move command once before calling `__notify_checkpoint_passed`.

<details>
<summary>Need a Hint? (Click to expand)</summary>

- Do **not** log inside `__callback_nav` (it fires at ~200 Hz and will flood your logs). Only store the latest message under `with self.__nav_lock:`.
- Need to double-check your quaternion centering/roll formula? Compare your math against `judge.py`'s `_evaluate_centering_and_roll` or [03_MISSION_COMPLETION_GUIDE.md §3.3](./03_MISSION_COMPLETION_GUIDE.md#33-exact-judge-matching-attitude-math-copy-safe-helper).

</details>

### Test & Acceptance Criteria
```bash
LEVELS=veryhard bash ./simulation.sh
```
- [ ] All 12 checkpoints achieve `"level": 3` in `result.json`
- [ ] `"goal": { "success": true }`
- [ ] Run **3 times in a row** (different random seeds) and verify 100% Lv3 consistency!

---

## Milestone 5 — Speed Optimization, Polish & Web Simulator Submission

### Goal
Maximize your **Time Bonus**, clean up your workspace, and verify your code on the official **ARM64 Web Simulator**.

### Your Optimization & Verification Tasks
1. **Profile where time is spent**: Look at timestamps in `result.json` (`events` array) and `user_program_output.log`. How many seconds are spent per checkpoint? Where are the biggest delays (transit, rotation, settling, or retries)?
2. **Choose your speed-up experiment**:
   - *Level A*: Tune your settling gate & TSP cost function (combine translation + rotation time) so you don't waste seconds waiting when already stable inside Lv3.
   - *Level B (Expert)*: Experiment with direct `/ctl/wrench` force/torque control (remember: `mass = 3.216 kg`, `0.1 s` nav delay, airflow disturbance, and never send `/ctl/wrench` while `/ctl/command` is active).
   - *Level C (Vision/Real-Hardware)*: Add `/camera_main/image_raw` + `/camera_main/camera_info` OpenCV 3.3.1 `cv2.aruco` (`DICT_4X4_50`, `0.02 m` marker size) verification.
3. **Clean up & Package**:
   - Remove stray backup files (like `user_template.py.backup`) from `users/catkin_ws/src/krpc_user/`.
   - Package your submission:
     ```bash
     cd users
     bash ./packing.sh my_submission
     ```
   - Upload `users/my_submission.tar.gz` to `https://jaxa.krpc.jp/user-auth` and verify on `Normal`, `Hard`, and `Very Hard`!

4. **Acceptance Criteria**:
 - [ ] **Optimization verified**: Record baseline and optimized timings; the optimized run is faster without reducing checkpoint or goal success.
 - [ ] **Submission packaged**: Create `my_submission.tar.gz` and verify it contains the intended files, with no stray backups.
 - [ ] **Web Simulator verified**: On ARM64, test Normal, Hard, and Very Hard; each run completes all checkpoints and the goal without crashes or unhandled errors.

---

## How to Use Your AI Coach While Practicing

Whenever you're working through a milestone, you can ask me to:
- **Review your code** (*"Review my Milestone 1 changes in `user_template.py`—don't edit it, just give me feedback."*)
- **Analyze a failed run** (*"Check `share/logs/latest/` and tell me why CP 6 failed."*)
- **Explain a math or ROS concept** (*"Explain how quaternion twist/roll around the view axis works."*)
- **Challenge you** (*"I finished Milestone 3 in 210 seconds—give me 3 ideas to get under 150 seconds."*)
