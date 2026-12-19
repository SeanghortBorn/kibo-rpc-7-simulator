# 7th Kibo-RPC Final Sessions Guide: Mastering All Levels by Design

This comprehensive guide is built for high school and junior students preparing for the **7th Kibo Robot Programming Challenge (Kibo-RPC)** using **Int-Ball2**, **ROS Melodic**, and **`user_template.py`**.

It covers:
1. **Default `user_template.py` Review** — What must stay intact vs. what needed fixing.
2. **The Core 6 Techniques (Classroom Isolation Files)** — Step-by-step explanations of `T1`–`T6` plus `user_template_all_combined.py`.
3. **Why "All 6 On at Once" Isn't Always Best** — The trade-offs and compound-delay traps.
4. **The 7 Upgraded Techniques (`user_template_upgraded.py`)** — Step-by-step explanations, math, everyday analogies, and feature flags.
5. **Quick Comparison & Competition Rulebook Checklist** — How to test safely using A/B ablation runs.

---

## 1. Review of the Default `user_template.py`

### The Golden Rule
* **Only edit files inside:** `users/catkin_ws/src/krpc_user/`
* **Keep these mandatory lifecycle lines intact** in every version:
  1. `rospy.init_node('krpc_user')`
  2. `self.__subscriber_start = rospy.Subscriber('/ib2_user/start', UserLogic, self.__callback_start)`
  3. `self.__stop_processing_server = rospy.Service('/ib2_user/stop', StopProcessingUserNode, self.__stop_processing)`
  4. `rospy.set_param('/ib2_user/ready', True)`
  5. Active goal cancellation (`cancel_goal()`) inside `__stop_processing`.

### What Was Wrong with the Default Template?
1. It only called `__resolve_first_checkpoint_target()`, picking **1 checkpoint** (`min(..., key=...)`) and ignoring the rest.
2. It called `/event/mission_finished` immediately after that single checkpoint, leaving the remaining checkpoints `"not attempted"` and the goal unsuccessful.
3. It had no route planning, no standoff/damping pause, no retry or time-budget protection, no finite service/action timeouts, and no live pose auditing.

---

## 2. The Core 6 Techniques (Classroom Demo Files)

Use these **6 isolated files** when teaching one concept at a time, plus `user_template_all_combined.py` to show them integrated:

| # | Technique | File | Core Change from Default |
| :--- | :--- | :--- | :--- |
| **T1** | **Goal-Anchored Route Planning** | `user_template_t1_route_planning.py` | Parses all checkpoints + `goalpoint_id`, orders non-goals with attitude-aware nearest-neighbor, anchors goal **last**. |
| **T2** | **Two-Zone Speed & Momentum Damping** | `user_template_t2_speed_damping.py` | Splits longer moves into a cruise leg to a `0.25 m` standoff point + damping pause + final approach + settle pause. |
| **T3** | **Attitude-Coupled Transit** | `user_template_t3_attitude_transit.py` | Normalizes target quaternions (`[0,0,0,1]` fallback), rotates body/camera *during* flight, adds scaled settle pause. |
| **T4** | **Guarded Curve / Arc Path** | `user_template_t4_curve_arc.py` | Samples a quadratic Bézier arc when long enough; falls back to straight line if midpoint is near a Keep-Out Zone (KOZ). |
| **T5** | **Fault-Tolerant Loop & Goal Hold** | `user_template_t5_fault_recovery.py` | Tracks `visited_ids`, retries failed checkpoints up to `MAX_ATTEMPTS = 2`, never aborts whole mission on one miss, holds at goal. |
| **T6** | **Three-Margin Audit & Telemetry** | `user_template_t6_margin_audit.py` | Subscribes to `/sensor_fusion/navigation` and logs position error (m), attitude error (deg), and judge message. |
| **All** | **Combined Reference Node** | `user_template_all_combined.py` | Stacks T1–T6 into one complete reference script. |

### Detailed Explanation of T1–T6 & Combined

* **T1 — Goal-Anchored Route Planning:** Replaces single-checkpoint selection with `__parse_all_checkpoints()` and `__plan_route_goal_last()`. It computes an edge cost combining 3D Euclidean distance:
  $$d = \sqrt{(x_2 - x_1)^2 + (y_2 - y_1)^2 + (z_2 - z_1)^2}$$
  with a weighted shortest quaternion angle difference:
  $$\Delta\theta = 2 \arccos(|\mathbf{q}_1 \cdot \mathbf{q}_2|)$$
  Always appends `goalpoint_id` at the end so the mission never terminates early.
* **T2 — Two-Zone Speed & Momentum Damping:** Int-Ball2 does not expose a raw "max fan speed" knob in mission logic, and rushing straight into a checkpoint causes overshoot, drift, and marker blur. Splitting moves into a cruise leg to a standoff point ($0.25\text{ m}$ short) plus a brief pause and precision final slide keeps arrivals clean.
* **T3 — Attitude-Coupled Transit + Controlled Settle:** Int-Ball2 has no motorized pan/tilt gimbal—its camera is fixed to its body. Sending a normalized quaternion $[q_x, q_y, q_z, q_w]$ (satisfying $\|q\| = 1$) inside `MOVE_TO_ABSOLUTE_TARGET` rotates the robot *while flying*. A short settle window (`SETTLE_SEC`) after arrival lets oscillation stop before evaluation.
* **T4 — Guarded Curve / Arc Sampling:** Computes a quadratic Bézier curve:
  $$B(t) = (1-t)^2 P_0 + 2(1-t)t P_1 + t^2 P_2, \quad t \in [0, 1]$$
  Checks whether the midpoint stays clear of a configured KOZ sphere; if not, it falls back to a direct linear waypoint.
* **T5 — Fault-Tolerant Loop, Bounded Retries & Goal Hold:** Maintains a `visited_ids` set, allows at most 2 attempts per checkpoint, logs and continues if a checkpoint still fails, and holds at the goal before calling `/event/mission_finished`.
* **T6 — Three-Margin Audit & Live Telemetry:** Enables `/sensor_fusion/navigation` and logs target vs. actual position error, attitude error, and the `/event/checkpoint_passed` message string so students debug with evidence rather than guesswork.
* **Combined Master (`user_template_all_combined.py`):** Fetches and normalizes all checkpoints (T1, T3), loops over unvisited IDs with bounded retries (T5), builds standoff + guarded Bézier waypoints (T2, T4), flies with attitude-coupled moves (T2, T3), settles and logs `[AUDIT]` telemetry (T3, T5, T6), and finishes cleanly.

---

## 3. Why "All 6 On at Once" Isn't Always Best

Turning all 6 techniques on unconditionally can backfire in competition:
* **Compound delays:** Extra standoff legs, Bézier sub-waypoints, settle pauses, and retries all stack onto the **300-second (5-minute)** mission clock.
* **False-positive detours:** A fixed `+y` lateral curve offset can bend a straight approach *toward* a wall or obstacle.
* **Local vs. global routing:** Greedy nearest-neighbor is easy to teach, but can create a zig-zag finish into the goal.
* **Stubborn retries:** Retrying a failed checkpoint without checking remaining time can starve the goal checkpoint.

---

## 4. The 7 Upgraded Techniques (`user_template_upgraded.py`)

Each technique has a short 2-word name, a clear classroom analogy, and a feature flag so teams can run clean A/B tests:

### 1. Held–Karp Routing (`USE_EXACT_TSP = True`)
* **What it does:** Uses Held–Karp bitmask dynamic programming for $\le 10$ non-goal checkpoints (falling back to greedy nearest-neighbor otherwise), scores edges with distance + attitude change, and anchors `goalpoint_id` last.
* **Step by step:** (1) Split `goalpoint_id` from non-goal CPs. (2) Compute attitude-aware hop costs. (3) Find the optimal subset order via DP. (4) Append `goalpoint_id` at the end.
* **Example:** With 3 errands (CP 1, CP 3, CP 6) before home (CP 12), greedy might zig-zag `1 → 6 → 3 → 12`, while Held–Karp picks `1 → 3 → 6 → 12`.

### 2. Gated Standoff (`ENABLE_GATED_STANDOFF = True`)
* **What it does:** Inserts a `0.25 m` standoff brake point **only** when distance $\ge 0.55\text{ m}$ or rotation $\ge 35.0^\circ$.
* **Step by step:** (1) Measure hop distance & angle. (2) Skip standoff on short hops. (3) Brake at standoff, pause briefly (`STANDOFF_PAUSE_SEC`), then slide to the target.
* **Example:** Skating across a gym to a chalk circle—coast on long stretches, slow down just before the line, and stop cleanly inside.

### 3. Attitude Transit (`SETTLE_SEC = 0.65`, `GOAL_HOLD_SEC = 1.25`)
* **What it does:** Normalizes every quaternion before sending `MOVE_TO_ABSOLUTE_TARGET`, turns while flying, and scales settle/hold pauses.
* **Step by step:** (1) Normalize quaternion (`[0,0,0,1]` fallback if zero). (2) Send position + orientation together. (3) Pause briefly at normal CPs and hold longer at the goal.
* **Example:** Aiming your phone camera at a QR code *while* walking up to it, then holding still for half a second so the scan isn't blurry.

### 4. Guarded Arcs (`ENABLE_ARC_CURVE = False`)
* **What it does:** OFF by default for a clean straight-line baseline. When ON, checks minimum clearance from the direct segment to `KOZ_CENTER` and only curves **perpendicular** to the travel vector if clearance is tight.
* **Step by step:** (1) Measure segment-to-KOZ clearance. (2) Fly straight if clear. (3) Otherwise sample a quadratic Bézier arc offset perpendicular to the travel line.
* **Example:** Walking straight down a hallway unless a pillar sits near your line—then taking a gentle side arc around it.

### 5. Budgeted Retries (`MISSION_TIME_LIMIT_SEC = 300.0`, `GOAL_RESERVE_SEC = 28.0`)
* **What it does:** Tracks `visited_ids`, caps retries at `MAX_ATTEMPTS = 2`, never aborts the whole mission on one miss, and stops retrying non-goal CPs when remaining time drops below `GOAL_RESERVE_SEC`.
* **Step by step:** (1) Skip visited IDs. (2) Check remaining time before each CP or retry. (3) Cap attempts and head to the goal before time runs out.
* **Example:** On a timed 12-question exam, spend at most one quick re-check on a tough question, and with 30 seconds left jump straight to the final required question.

### 6. Margin Audit (`/sensor_fusion/navigation`)
* **What it does:** Logs live position error (m), attitude error (deg), remaining time (s), and the `checkpoint_passed` verdict after every attempt.
* **Step by step:** (1) Capture live nav pose. (2) Compare target vs. actual after reporting. (3) Print `[AUDIT]` line to match with `result.json`.
* **Example:** Checking both your GPS pin *and* photo framing so you know whether a miss was "too far" or "tilted."

### 7. Lifecycle Hardening
* **What it does:** Protects `/ib2_user/ready`, `/ib2_user/start` (double-start guard), and `/ib2_user/stop` (cancel active actions), and enforces finite timeouts on `wait_for_service`, `wait_for_server`, and move calls.
* **Step by step:** (1) Guard duplicate start callbacks. (2) Use finite timeouts on every wait. (3) Cancel active goals on stop/shutdown.
* **Example:** An elevator with a door-open timeout and a working emergency stop button—if a sensor stalls, it recovers cleanly instead of freezing forever.

---

## 5. How to Run & Benchmark (A/B Ablation Workflow)

1. Copy your chosen script into:
   ```bash
   users/catkin_ws/src/krpc_user/scripts/user_template.py
   ```
   (Confirm **LF** line endings in VS Code.)
2. Run the simulator (no need to re-run `build.sh` for edits inside `users/`):
   ```bash
   bash ./simulation.sh
   ```
3. Inspect logs and judge output:
   ```bash
   cat share/logs/latest/judge_module_logs/result.json
   grep "AUDIT" share/logs/latest/user_programs_logs/user_program_output.log
   ```
4. **A/B Ablation Rule:** Toggle **one flag at a time** (`USE_EXACT_TSP`, `ENABLE_GATED_STANDOFF`, `ENABLE_ARC_CURVE`) across 3–5 runs and compare pass counts, lowest levels, and remaining time.