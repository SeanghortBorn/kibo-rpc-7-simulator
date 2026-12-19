# 7th Kibo-RPC Final Sessions Guide: Mastering All Levels by Design

This comprehensive guide covers:
1. **Default `user_template.py` Review** (what must stay intact vs. what needed fixing).
2. **The Core 6 Techniques** (isolated files for classroom teaching & live demos).
3. **The Upgraded Modular Techniques** (feature-flagged, time-guarded, and corridor-aware improvements inside `user_template_upgraded.py`).
4. **Full Code Walkthroughs & A/B Ablation Testing** for repeatable, multi-level performance.

---

## 1. Review of the Default `user_template.py`

Before changing anything, follow the **Golden Rule** of 7th Kibo-RPC:
* **Only edit files inside** `users/catkin_ws/src/krpc_user/`.
* **Keep these mandatory lifecycle lines intact** in every version:
  1. `rospy.init_node('krpc_user')`
  2. `self.__subscriber_start = rospy.Subscriber('/ib2_user/start', UserLogic, self.__callback_start)`
  3. `self.__stop_processing_server = rospy.Service('/ib2_user/stop', StopProcessingUserNode, self.__stop_processing)`
  4. `rospy.set_param('/ib2_user/ready', True)`
  5. Canceling any active `/ctl/command` (and `/event/checkpoint_passed`) goal inside `__stop_processing`.

### What Was Wrong with the Default Template?
1. It only called `__resolve_first_checkpoint_target()`, picking **1 checkpoint** (`min(..., key=...)`) and ignoring the rest.
2. It called `/event/mission_finished` immediately after that single checkpoint, leaving the remaining checkpoints `"not attempted"` and the goal unsuccessful.
3. It had no route planning, no standoff/damping pause, no retry or time-budget protection, no finite service/action timeouts, and no live pose auditing.

---

## 2. The Core 6 Techniques (Classroom Demo Files)

Use these **6 isolated files** when teaching one concept at a time, plus `user_template_combined_all.py` to show them integrated:

| # | Technique | File | Why It Matters |
| :--- | :--- | :--- | :--- |
| **1** | **Goal-Anchored Route Planning** | `user_template_t1_route_planning.py` | Visits *all* checkpoints returned by `/mission/get_checkpoints`, minimizes distance + rotation cost, and guarantees `goalpoint_id` is visited **last**. |
| **2** | **Two-Zone Speed & Momentum Damping** | `user_template_t2_speed_damping.py` | Replaces blind "max fan speed" with a **standoff point** (`0.25 m` short) + damping pause + precision final approach + settle pause. |
| **3** | **Attitude-Coupled Transit** | `user_template_t3_attitude_transit.py` | Int-Ball2 has no motorized camera gimbal. Normalizing and sending the target quaternion inside `MOVE_TO_ABSOLUTE_TARGET` turns the robot while flying. |
| **4** | **Guarded Curve / Arc Path** | `user_template_t4_curve_arc.py` | Samples a quadratic Bézier arc when helpful, with an automatic straight-line fallback if the midpoint gets close to a Keep-Out Zone (KOZ). |
| **5** | **Fault-Tolerant Loop & Goal Hold** | `user_template_t5_fault_tolerant.py` | Tracks completed IDs, retries failed checkpoints up to `MAX_RETRIES`, never crashes the whole mission on one miss, and holds at the goal before finishing. |
| **6** | **Three-Margin Audit & Telemetry** | `user_template_t6_margin_audit.py` | Subscribes to `/sensor_fusion/navigation` and logs exact position error (m) and attitude error (deg) before reporting each checkpoint. |
| **All** | **Combined Reference Node** | `user_template_combined_all.py` | Integrates T1–T6 cleanly into one script for classroom demos. |

---

## 3. Why "All 6 On at Once" Isn't Always Best — The 5 Upgraded Techniques

Turning all 6 techniques on blindly can **backfire** in competition:
* **Compound delays:** Extra standoff legs, Bézier sub-waypoints, settle pauses, and retries all stack onto the 300-second mission clock.
* **False-positive detours:** A fixed `+y` lateral curve offset can bend a straight path *toward* a wall or obstacle.
* **Local vs. global routing:** Greedy nearest-neighbor is fast to teach, but can create a zig-zag finish into the goal.
* **Stubborn retries:** Retrying a failed checkpoint without checking remaining time can starve the goal checkpoint.

### The Upgraded Techniques (`user_template_upgraded.py`)

| Upgrade | Feature Flag / Parameter | How It Improves on the Original 6 |
| :--- | :--- | :--- |
| **U1. Exact Held–Karp DP Routing + Greedy Fallback** | `USE_EXACT_TSP = True` | Solves the globally optimal attitude-aware route across up to **10 non-goal checkpoints** with `goalpoint_id` always anchored last, and automatically falls back to greedy nearest-neighbor if $n > 10$. |
| **U2. Distance- & Angle-Gated Standoff** | `ENABLE_GATED_STANDOFF = True`<br>`STANDOFF_MIN_DIST_M = 0.55`<br>`STANDOFF_MIN_ANGLE_DEG = 35.0` | Only inserts a `0.25 m` standoff leg when the hop is **long** ($\ge 0.55\text{ m}$) or the rotation is **large** ($\ge 35.0^\circ$), eliminating wasted stops on short moves. |
| **U3. Normalized Attitude-Coupled Transit + Scaled Settle** | `SETTLE_SEC = 0.65`<br>`GOAL_HOLD_SEC = 1.25` | Normalizes every quaternion so $\Vert{}q\Vert{} = 1.0$, rotates during transit, settles `0.65 s` on intermediate checkpoints, and holds `1.25 s` at the goal before finishing. |
| **U4. Corridor-Guarded Arc Curve (Perpendicular Offset)** | `ENABLE_ARC_CURVE = False`<br>`ARC_OFFSET_M = 0.12`<br>`ARC_STEPS = 2` | OFF by default for clean A/B benchmarking. When enabled, it computes the **minimum distance from the direct line segment to `KOZ_CENTER`** and only curves (perpendicular to travel direction) if the direct corridor is blocked. |
| **U5. Remaining-Time Budget Guard & Finite Timeouts** | `MISSION_TIME_LIMIT_SEC = 300.0`<br>`GOAL_RESERVE_SEC = 28.0`<br>`SERVICE_TIMEOUT_SEC = 10.0`<br>`MOVE_TIMEOUT_SEC = 45.0` | Protects the final goal and `mission_finished` by skipping retries or remaining non-goal checkpoints when remaining time drops below `GOAL_RESERVE_SEC`, and prevents hanging forever on stalled ROS services or actions. |

---

## 4. Detailed Code Explanation (`user_template_upgraded.py`)

### A. Feature Flags & Constants (Top of `UserTemplate`)
All tunable values live at the top of the class so students can test **one change at a time** without hunting through the file:
* `USE_EXACT_TSP`: Toggle `True` (Held–Karp DP) vs. `False` (greedy baseline).
* `ENABLE_GATED_STANDOFF`: Toggle `True` vs. `False` to measure whether standoff legs improve Level 3 rates.
* `ENABLE_ARC_CURVE`: Start with `False` as your baseline; flip to `True` only when testing a layout with a known obstacle corridor.

### B. Exact Held–Karp DP (`__plan_optimal_route`)
Instead of checking all $N!$ permutations by brute force, Held–Karp dynamic programming tracks:
$$\text{dp}[\text{mask}][\text{last}] = \min \text{cost to visit subset } \text{mask} \text{ ending at checkpoint } \text{last}$$
Each edge cost combines 3D distance and shortest quaternion angle difference:
$$\text{cost}(A, B) = \Vert{}p_B - p_A\Vert{} + w_{\text{att}} \cdot 2\arccos(\vert{}q_A \cdot q_B\vert{})$$
After visiting all non-goal checkpoints (`full_mask`), it adds the transition cost to `goalpoint_id` so the **entire route** (not just the middle) ends cleanly at the goal.

### C. Segment-Clearance Check & Perpendicular Curve (`__segment_min_dist_to_point`, `__build_path_to_checkpoint`)
1. Projects `KOZ_CENTER` onto the direct line segment from `start_pos` to `standoff_pos`, clamped to $t \in [0, 1]$.
2. If the direct line is clear, it flies straight (fastest and cleanest).
3. Only if `ENABLE_ARC_CURVE = True` **and** clearance is below `KOZ_RADIUS_M + 0.15`, it offsets the Bézier control point **perpendicular** to the travel vector in the XY plane:
   $$\text{perp} = \left[-\frac{dy}{\sqrt{dx^2+dy^2}},\; \frac{dx}{\sqrt{dx^2+dy^2}},\; 0\right]$$
   and evaluates the quadratic Bézier curve:
   $$B(t) = (1 - t)^2 P_0 + 2(1 - t)t P_1 + t^2 P_2$$

### D. Remaining-Time Budget Guard (`__remaining_time_sec`, `__run_user_flow`)
* Records `self.__mission_start_time = rospy.Time.now()` right after `/event/mission_start` succeeds.
* Before visiting each non-goal checkpoint, checks if remaining time is below `GOAL_RESERVE_SEC` (`28.0 s`). If so, skips straight to the goal.
* Before attempting a **retry** (`attempt > 1`), requires `GOAL_RESERVE_SEC + 12.0` seconds remaining so one stubborn checkpoint cannot starve the mission finish.

### E. Finite Timeouts (`__notify_mission_start`, `__notify_checkpoint_passed`, `__move_to_pose`)
* Every `rospy.wait_for_service` and `wait_for_server` uses `SERVICE_TIMEOUT_SEC = 10.0`.
* Every `/ctl/command` move action checks a `MOVE_TIMEOUT_SEC = 45.0` deadline and calls `cancel_goal()` cleanly if exceeded.
* `__stop_processing` cancels both `/ctl/command` and `/event/checkpoint_passed` if active.

### F. Live Telemetry & Audit Log (`__callback_nav`, `__log_audit`)
Logs a single scannable line after every checkpoint attempt:
```text
[AUDIT] CP=3 attempt=1 passed=True pos_err=0.0412m att_err=3.85deg rem=184.2s msg="ok"
```
This lets students match their exact runtime margins and remaining clock directly against `share/logs/latest/judge_module_logs/result.json`.

---

## 5. How to Run & Benchmark With A/B Ablation

1. **Install the upgraded script** by copying `user_template_upgraded.py` to:
   ```text
   users/catkin_ws/src/krpc_user/scripts/user_template.py
   ```
   Confirm the bottom-right VS Code status bar shows **LF** and **UTF-8**, then save (`Ctrl + S`).
2. **Run a simulation** from the simulator root (no need to re-run `build.sh` for edits inside `users/`):
   ```bash
   bash ./simulation.sh
   ```
3. **Run an A/B ablation (3–5 runs per configuration)** by toggling **one flag at a time**:
   * **Config A (Baseline):** `USE_EXACT_TSP = False`, `ENABLE_GATED_STANDOFF = False`, `ENABLE_ARC_CURVE = False`
   * **Config B (+ Exact TSP):** `USE_EXACT_TSP = True`
   * **Config C (+ Gated Standoff):** `USE_EXACT_TSP = True`, `ENABLE_GATED_STANDOFF = True`
   * **Config D (+ Arc Curve):** `ENABLE_ARC_CURVE = True` (only if KOZ corridor is present)
4. **Compare outputs** after each batch:
   * `share/logs/latest/user_programs_logs/user_program_output.log` (grep for `[AUDIT]` and `[TIME GUARD]`)
   * `share/logs/latest/judge_module_logs/result.json` (compare pass count, lowest checkpoint level, `goal.success`, and `duration_sec`).
5. **Recommended Final Rule for Competition:**
   * Always keep **Exact/Greedy goal-last routing**, **normalized attitude-coupled transit**, **remaining-time guard + bounded retries + finite timeouts**, and **audit logging** ON.
   * Keep **gated standoff** and **arc curve** tuned based on your multi-run `result.json` averages.