# 7th Kibo-RPC Final Sessions Guide: Mastering All Levels by Design

This guide collects all **6 mission techniques**, reviews what changed from the default `user_template.py`, and explains each of the **7 ready-to-run ROS Melodic Python files** in beginner-friendly language.

---

## 1. Review of the Default `user_template.py`

Before changing anything, remember the **Golden Rule** of 7th Kibo-RPC:
* **Only edit files inside** `users/catkin_ws/src/krpc_user/`.
* **Keep these mandatory lifecycle lines intact** in every version:
  1. `rospy.init_node('krpc_user')`
  2. `self.__subscriber_start = rospy.Subscriber('/ib2_user/start', UserLogic, self.__callback_start)`
  3. `self.__stop_processing_server = rospy.Service('/ib2_user/stop', StopProcessingUserNode, self.__stop_processing)`
  4. `rospy.set_param('/ib2_user/ready', True)`
  5. Canceling any active `/ctl/command` goal inside `__stop_processing`.

### What Was Wrong with the Default Template?
1. It only called `__resolve_first_checkpoint_target()`, which picked **1 checkpoint** (`min(..., key=...)`) and ignored the rest.
2. It called `/event/mission_finished` immediately after that single checkpoint, leaving the remaining checkpoints `"not attempted"` and the goal unsuccessful.
3. It had no route planning, no standoff/damping pause, no retry protection, and no live pose auditing.

---

## 2. The 6 Techniques Playbook

| # | Technique | File | Why It Matters |
| :- | :--- | :--- | :--- |
| **1** | **Goal-Anchored Route Planning** | `user_template_t1_route_planning.py` | Visits *all* checkpoints returned by `/mission/get_checkpoints`, minimizes distance + rotation cost, and guarantees `goalpoint_id` is visited **last**. |
| **2** | **Two-Zone Speed & Momentum Damping** | `user_template_t2_speed_damping.py` | Replaces blind "max fan speed" with a **standoff point** (`0.25 m` short) + damping pause + precision final approach + settle pause. |
| **3** | **Attitude-Coupled Transit** | `user_template_t3_attitude_transit.py` | Int-Ball2 has no motorized camera gimbal. Normalizing and sending the target quaternion inside `MOVE_TO_ABSOLUTE_TARGET` turns the robot while flying. |
| **4** | **Guarded Curve / Arc Path** | `user_template_t4_curve_arc.py` | Samples a quadratic Bézier arc when helpful, with an automatic straight-line fallback if the midpoint gets close to a Keep-Out Zone (KOZ). |
| **5** | **Fault-Tolerant Loop & Goal Hold** | `user_template_t5_fault_tolerant.py` | Tracks completed IDs, retries failed checkpoints up to `MAX_RETRIES`, never crashes the whole mission on one miss, and holds at the goal before finishing. |
| **6** | **Three-Margin Audit & Telemetry** | `user_template_t6_margin_audit.py` | Subscribes to `/sensor_fusion/navigation` and logs exact position error (m) and attitude error (deg) before reporting each checkpoint. |
| **All** | **Combined Master Node** | `user_template_combined_all.py` | Integrates T1–T6 cleanly with easy top-level toggles (`USE_ARC_PATH`, `STANDOFF_DIST_M`, `MAX_RETRIES`, etc.). |

---

## 3. Beginner-Friendly Code Walkthrough

### T1: `user_template_t1_route_planning.py`
* **Deleted/Replaced:** `__resolve_first_checkpoint_target()` (which only returned 1 checkpoint).
* **Added:** `__fetch_all_checkpoints()` reads `res.message` as JSON and returns both the full list of checkpoints and `goalpoint_id`.
* **Added:** `__plan_route_goal_last()` uses a **greedy nearest-neighbor loop** where edge cost is:
  $$\\text{cost} = \\text{distance}_{3D} + 0.25 \\times \\Delta\\theta_{\\text{quat}}$$
* **Why `is_goal` is anchored last:** Finishing at the wrong checkpoint means `"goal": {"success": false}` in `result.json`.

### T2: `user_template_t2_speed_damping.py`
* **Added:** `__move_with_damping()` splits long moves into **Zone 1** (fly to a standoff point `0.25 m` before the checkpoint), a brief `DAMP_PAUSE_SEC`, **Zone 2** (final precision move), and `SETTLE_PAUSE_SEC` (`GOAL_SETTLE_SEC` at the goal).
* **Classroom note:** There is no raw "fan speed" slider in the official high-level API. Controlling momentum with standoff + settle pauses is the safe, legal way to hit Level 3 bands consistently.

### T3: `user_template_t3_attitude_transit.py`
* **Key fix:** Always normalize quaternions with `__normalize_quat()` so $\|q\| = 1.0$. Unnormalized or zero quaternions cause `TERMINATE_INVALID_CMD` (error code 4).
* **How it saves time:** The robot rotates to face the AR marker *during* the flight instead of arriving first and rotating second.

### T4: `user_template_t4_curve_arc.py`
* **Added:** `__build_guarded_arc_waypoints()` computes points along a quadratic Bézier curve:
  $$B(t) = (1 - t)^2 P_0 + 2(1 - t)t P_1 + t^2 P_2$$
* **Safety guard:** If the midpoint $P_1$ comes within `KOZ_SAFE_RADIUS_M` of `KOZ_CENTER`, it falls back to a straight line automatically.

### T5: `user_template_t5_fault_tolerant.py`
* **Added:** `completed_ids = set()` prevents double-visiting checkpoints.
* **Added:** Bounded retry loop (`MAX_RETRIES = 2`). If a checkpoint still fails after 2 tries, the code logs a warning and moves on so the rest of the mission (and the goal!) can still succeed.
* **Added:** `GOAL_HOLD_SEC = 1.50` hold window before calling `/event/mission_finished`.

### T6: `user_template_t6_margin_audit.py`
* **Enabled:** `self.__subscriber_nav = rospy.Subscriber('/sensor_fusion/navigation', Navigation, self.__callback_nav)` (commented out in the default template).
* **Added:** `__audit_margins()` prints `pos_err` (meters) and `att_err` (degrees) right before calling `/event/checkpoint_passed`, so students can compare their logs directly against `share/logs/latest/judge_module_logs/result.json`.

### Combined: `user_template_combined_all.py`
* Combines all 6 techniques into one clean, submission-ready script.
* Students can toggle `USE_ARC_PATH = False` vs `True` or tune `STANDOFF_DIST_M`, `SETTLE_PAUSE_SEC`, and `ATTITUDE_WEIGHT`, run `bash ./simulation.sh` multiple times, and compare `result.json` averages.

---

## 4. How to Run Any File in the Simulator

1. Copy the contents of the file you want to demo into:
   `users/catkin_ws/src/krpc_user/scripts/user_template.py`
2. In VS Code, confirm the bottom-right status bar shows **LF** and **UTF-8**, then save (`Ctrl + S`).
3. Run:
   ```bash
   bash ./simulation.sh
   ```
4. Inspect your logs and official score:
   * `share/logs/latest/user_programs_logs/user_program_output.log`
   * `share/logs/latest/judge_module_logs/result.json`