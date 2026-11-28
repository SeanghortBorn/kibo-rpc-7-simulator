# 03. Mission Completion Guide (Beginner → Expert)

This guide walks you step by step from the default single-checkpoint template to a **competition-ready Kibo-RPC 7th program** that reliably clears **all checkpoints at Lv3** and completes the **Goal within the 300-second time limit** across all difficulty levels (`easy`, `normal`, `hard`, `veryhard`).

---

## 1. Mission Rules & Scoring Mechanics (Know Your Target)

Before writing a single line of mission logic, internalize the exact rules enforced by `judge.py`:

1. **Time Limit**: **300 seconds (5:00)** from `/event/mission_start` to `/event/mission_finished`. Faster completion earns a higher **Time Bonus**.
2. **Checkpoint Count**:
   - `easy`: 6 checkpoints | `normal`: 8 checkpoints | `hard`: 10 checkpoints | `veryhard`: 12 checkpoints.
   - Checkpoints are randomly selected and positioned at runtime — **never hardcode checkpoint IDs or coordinates**.
3. **1.0-Second Hold Rule**:
   - When you call `/event/checkpoint_passed(id)`, the Judge samples `/sensor_fusion/navigation` at **30 Hz for 1.0 second**.
   - **Every sample** in that 1.0 s window must stay within the Lv1 margin, and your awarded level (`Lv3`, `Lv2`, or `Lv1`) is the **worst (minimum)** across all 30 samples and all 3 criteria:

| Criterion | Lv3 (Best) | Lv2 | Lv1 | Fail |
|---|---|---|---|---|
| **3D Position Error** (`distance` to `position`) | `≤ 0.10 m` | `≤ 0.20 m` | `≤ 0.30 m` | `> 0.30 m` |
| **Camera Centering Angle** (`+X` vs vector to `marker_pose.position`) | `≤ 10.0°` | `≤ 20.0°` | `≤ 30.0°` | `> 30.0°` |
| **Roll Error** (twist around line-of-sight vs `attitude.quaternion`) | `≤ 10.0°` | `≤ 20.0°` | `≤ 30.0°` | `> 30.0°` |

4. **The Goal Rule (Most Common Beginner Mistake!)**:
   - `goalpoint_id` (ID `12`) MUST be visited **LAST**.
   - At `goalpoint_id`, you MUST:
     1. Call `/event/checkpoint_passed(goalpoint_id)` and verify `success == True`.
     2. **Stay completely still** inside its Lv3 zone and immediately call `/event/mission_finished()` (the Judge runs a second 1.0 s hold evaluation on `goalpoint_id` at `Mission Finish` and verifies that **every** checkpoint — including `goalpoint_id` — has already passed!).

---

## 2. Stage 1 (Beginner): Visit All Checkpoints & Complete the Goal

### What Changes from `user_template.py`
1. Parse **all** checkpoints AND `goalpoint_id` from `/mission/get_checkpoints`.
2. Separate the checkpoints into `regular_cps` (all CPs where `id != goalpoint_id`) and `goal_cp` (`id == goalpoint_id`).
3. Build your route as `regular_cps + [goal_cp]` so the goal is always visited **last**.
4. Wait for `/ctl/command` server before moving, loop through the route, move to each checkpoint, and call `/event/checkpoint_passed`.
5. After passing `goal_cp`, immediately call `/event/mission_finished`.

### Stage 1 Implementation Snippet

Replace `__resolve_first_checkpoint_target` and `__run_user_flow` in `user_template.py` with:

```python
    def __fetch_all_checkpoints(self):
        rospy.wait_for_service('/mission/get_checkpoints', timeout=10.0)
        res = self.__checkpoints()
        if not res.success:
            raise RuntimeError('get_checkpoints failed: %s' % res.message)

        payload = json.loads(res.message)
        raw_cps = payload.get('checkpoints', payload.get('Checkpoints', []))
        goal_id = payload.get('goalpoint_id')

        parsed = []
        for cp in raw_cps:
            cp_id = self.__get_checkpoint_id(cp)
            pos = cp.get('position')
            if cp_id is None or not (isinstance(pos, list) and len(pos) >= 3):
                continue

            quat = [0.0, 0.0, 0.0, 1.0]
            attitude = cp.get('attitude') or {}
            if isinstance(attitude.get('quaternion'), list) and len(attitude['quaternion']) >= 4:
                quat = [float(v) for v in attitude['quaternion'][:4]]

            marker_pose = cp.get('marker_pose') or {}
            marker_pos = marker_pose.get('position', pos)

            parsed.append({
                'checkpoint_id': cp_id,
                'position': [float(pos[0]), float(pos[1]), float(pos[2])],
                'quaternion': quat,
                'marker_position': [float(marker_pos[0]), float(marker_pos[1]), float(marker_pos[2])],
                'score_bands': cp.get('score_bands', []),
                'centering_bands': attitude.get('centering_bands', []),
                'roll_bands': attitude.get('roll_bands', []),
            })

        return parsed, int(goal_id) if goal_id is not None else None
```

And in `__run_user_flow`:

```python
            checkpoints, goal_id = self.__fetch_all_checkpoints()

            # Put goal checkpoint LAST
            regular_cps = [cp for cp in checkpoints if cp['checkpoint_id'] != goal_id]
            goal_cps = [cp for cp in checkpoints if cp['checkpoint_id'] == goal_id]
            route = sorted(regular_cps, key=lambda c: c['checkpoint_id']) + goal_cps

            if not self.__command.wait_for_server(rospy.Duration(10.0)):
                rospy.logerr('/ctl/command server unavailable')
                return

            for cp in route:
                if rospy.is_shutdown():
                    return
                if not self.__move_to_checkpoint(cp):
                    rospy.logwarn('Move failed for CP %d', cp['checkpoint_id'])
                    continue
                self.__notify_checkpoint_passed(cp['checkpoint_id'])
```

> [!TIP]
> **Test Stage 1 immediately** with `LEVELS=easy bash ./simulation.sh`! You will see Int-Ball2 visit all 6 checkpoints and finish at CP 12. However, on `normal`/`hard`/`veryhard`, visiting by ID order wastes a huge amount of travel distance (zigzagging back and forth across the 7-meter Kibo aisle) and may exceed 300 seconds. That brings us to **Stage 2**.

---

## 3. Stage 2 (Intermediate): Optimal Routing, Stability Gating & Retries

To consistently finish **all 12 checkpoints (`veryhard`) within 300 seconds with Lv3 on every checkpoint**, add four core engineering upgrades:

### 3.1 Exact Optimal Route Planning (Held-Karp TSP)

Kibo is a 7-meter corridor (`X ∈ [0.2, 7.0]`). Notice in `area_config.json` that markers are scattered along X (e.g., CP 1 at `X=1.45`, CP 5 at `X=5.75`, CP 6 back at `X=1.89`, CP 11 at `X=7.19`, Goal CP 12 at `X=0.0`). Visiting in ID order wastes **10–15+ meters** of unnecessary flight!

Because there are at most `N = 11` non-goal checkpoints (`2^11 = 2,048` states), **Held-Karp Dynamic Programming** finds the **mathematically guaranteed shortest path** from Int-Ball2's start position, through every non-goal checkpoint, ending at `goal_cp`, in **under 1 millisecond** in Python!

```python
import math

def dist_3d(a, b):
    return math.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2 + (a[2]-b[2])**2)

def plan_optimal_route(start_pos, regular_cps, goal_cp):
    """Exact shortest path: start_pos -> all regular_cps -> goal_cp (Held-Karp DP)."""
    n = len(regular_cps)
    if n == 0:
        return [goal_cp] if goal_cp else []

    pts = [cp['position'] for cp in regular_cps]
    dist = [[dist_3d(pts[i], pts[j]) for j in range(n)] for i in range(n)]
    start_d = [dist_3d(start_pos, pts[i]) for i in range(n)]
    goal_d = [dist_3d(pts[i], goal_cp['position']) if goal_cp else 0.0 for i in range(n)]

    # dp[(mask, last)] = (min_cost, prev_index)
    full_mask = (1 << n) - 1
    dp = {}
    for i in range(n):
        dp[(1 << i, i)] = (start_d[i], -1)

    for mask in range(1, full_mask + 1):
        for last in range(n):
            if not (mask & (1 << last)):
                continue
            state = (mask, last)
            if state not in dp:
                continue
            cur_cost = dp[state][0]
            for nxt in range(n):
                if mask & (1 << nxt):
                    continue
                nxt_mask = mask | (1 << nxt)
                nxt_cost = cur_cost + dist[last][nxt]
                nxt_state = (nxt_mask, nxt)
                if nxt_state not in dp or nxt_cost < dp[nxt_state][0]:
                    dp[nxt_state] = (nxt_cost, last)

    # Pick best ending node before goal_cp
    best_last = min(range(n), key=lambda i: dp[(full_mask, i)][0] + goal_d[i])

    # Reconstruct order
    order = []
    mask, cur = full_mask, best_last
    while cur != -1:
        order.append(regular_cps[cur])
        _, prev = dp[(mask, cur)]
        mask ^= (1 << cur)
        cur = prev
    order.reverse()

    if goal_cp:
        order.append(goal_cp)
    return order
```

> [!TIP]
> **Bonus Upgrade**: In addition to 3D Euclidean distance, rotating 180° also costs time (~3–6 s). You can make the edge cost `dist_3d(a, b) / v_avg + quat_angle_rad(qa, qb) / w_avg` (or `max(t_trans, t_rot)` since Int-Ball2 translates and rotates simultaneously) for an even faster true-time optimal route!

### 3.2 Real-Time Pose & Stability Gating (`/sensor_fusion/navigation`)

Subscribe to `/sensor_fusion/navigation` in `__init__` (using a `threading.Lock()` to store the latest pose and twist):

```python
from ib2_msgs.msg import Navigation
import threading

# In __init__ (BEFORE rospy.set_param('/ib2_user/ready', True)):
self.__nav_lock = threading.Lock()
self.__latest_nav = None
self.__subscriber_nav = rospy.Subscriber('/sensor_fusion/navigation', Navigation, self.__callback_nav, queue_size=1)
```

Before calling `/event/checkpoint_passed`, verify that Int-Ball2 is **actually inside the Lv3 thresholds AND nearly stationary** (low linear/angular speed so it won't drift out during the 1.0 s hold window):

- Position error: `dist_3d(cur_pos, cp['position']) <= 0.08` m *(leave 2 cm safety buffer inside the 0.10 m Lv3 sphere for airflow!)*
- Linear speed: `||v|| <= 0.015` m/s
- Centering angle: `<= 8.0°` *(2° buffer inside 10° Lv3)*
- Roll error: `<= 8.0°` *(2° buffer inside 10° Lv3)*

If any check fails right after `TERMINATE_SUCCESS`, wait up to `1.5 s` for the controller to finish settling; if it still isn't within Lv3, re-send the `MOVE_TO_ABSOLUTE_TARGET` command to correct it!

### 3.3 Exact Judge-Matching Attitude Math (Copy-Safe Helper)

Use the exact same quaternion/centering/roll math as `judge.py` so your local verification matches the Judge 100%:

```python
def normalize_quat(q):
    n = math.sqrt(sum(v*v for v in q))
    return [v / n for v in q] if n > 1e-9 else [0.0, 0.0, 0.0, 1.0]

def rotate_vec_by_quat(v, q):
    qx, qy, qz, qw = normalize_quat(q)
    vx, vy, vz = v
    t0 = qw*vx + qy*vz - qz*vy
    t1 = qw*vy - qx*vz + qz*vx
    t2 = qw*vz + qx*vy - qy*vx
    t3 = -qx*vx - qy*vy - qz*vz
    return [
        t0*qw - t3*qx - t1*qz + t2*qy,
        t1*qw - t3*qy + t0*qz - t2*qx,
        t2*qw - t3*qz - t0*qy + t1*qx,
    ]

def centering_and_roll_deg(cur_pos, cur_q, marker_pos, target_q):
    d = [marker_pos[i] - cur_pos[i] for i in range(3)]
    dn = math.sqrt(sum(c*c for c in d))
    view_axis = [c / dn for c in d] if dn > 1e-9 else [1.0, 0.0, 0.0]

    cam_fwd = rotate_vec_by_quat([1.0, 0.0, 0.0], cur_q)
    dot = max(-1.0, min(1.0, sum(cam_fwd[i] * view_axis[i] for i in range(3))))
    centering_deg = math.degrees(math.acos(dot))

    def twist_deg(q, axis):
        qx, qy, qz, qw = normalize_quat(q)
        if qw < 0.0:
            qx, qy, qz, qw = -qx, -qy, -qz, -qw
        return math.degrees(2.0 * math.atan2(qx*axis[0] + qy*axis[1] + qz*axis[2], qw))

    diff = (twist_deg(cur_q, view_axis) - twist_deg(target_q, view_axis) + 180.0) % 360.0 - 180.0
    return centering_deg, abs(diff)
```

### 3.4 Smart Retry, Timeouts & Stop Safety

- **Per-move timeout**: Cancel and retry if a move takes longer than `45 s`.
- **Bounded retries**: Retry a failed move or failed `checkpoint_passed` up to **2–3 times** (if `checkpoint_passed` fails with `"checkpoint already passed"`, treat as success and move on!).
- **Mission Time Budget**: Record `self.__mission_start_time = rospy.Time.now()` right after `/event/mission_start`. Always check elapsed time `(rospy.Time.now() - self.__mission_start_time).to_sec()`. If remaining time is critical (e.g., `< 25 s` left), avoid extra settling retries and prioritize finishing cleanly before `300 s`.
- **Thread-Safe Stop**: Check `self.__stop_event.is_set()` before every move and inside every wait loop. In `__stop_processing`, set `self.__stop_event.set()` and cancel both `self.__command` and `self.__checkpoint_client`.

---

## 4. Stage 3 (Expert): Maximum Speed, Custom Control & Vision

Once Stage 2 passes 100% of checkpoints at Lv3 reliably, you can push for **top leaderboard Time Bonus** and **real-hardware resilience**:

### 4.1 Overcoming `/ctl/command` Bottlenecks with `/ctl/wrench`

The built-in `ctl_only` controller (`/ctl/command`) is designed for conservative safety on the ISS: it moves slowly, accelerates gently, and takes several seconds to settle into its tight internal deadband before returning `TERMINATE_SUCCESS`.

For **expert-level speed**, you can command Int-Ball2 directly via **`/ctl/wrench`** (`geometry_msgs/WrenchStamped`, force `[N]` and torque `[N·m]` in the `body` frame):

1. **Physics-Aware PD + Feedforward Controller** (at 20–50 Hz):
   - Know the plant (`sim.yaml`): `mass = 3.216 kg`, 8 fans at `0.06 N` each → clamp commanded force components within safe fan saturation limits (typically `±0.12 N` to `±0.15 N` per axis so attitude torque isn't starved!).
   - Compute world-frame position error `e_p = p_target - p_cur`, velocity error `e_v = v_target - v_cur`.
   - Compute desired world-frame force `F_world = Kp * e_p + Kd * e_v` (with velocity clamping to a safe max cruise speed, e.g., `0.25–0.35 m/s`, and trapezoidal deceleration braking distance `d_brake = v² / (2 * a_max)`).
   - Rotate `F_world` into the **`body` frame** using `q_cur_conjugate`:
     `F_body = rotate_vec_by_quat(F_world, q_cur_conj)`.
   - Compute attitude quaternion error `q_err = q_cur_conj * q_target` (ensure `q_err.w >= 0` for shortest rotation!), extract axis-angle error vector `e_rot = 2 * [q_err.x, q_err.y, q_err.z]`, and compute body-frame torque `T_body = Kp_att * e_rot - Kd_att * omega_body`.
   - Account for **`0.1 s` navigation delay** (`sim.yaml`): use adequate damping (`Kd`) and optionally a simple velocity/position lead predictor `p_pred = p_cur + v_cur * 0.1` to prevent oscillation!
   - **Integral / Airflow Rejection Term**: Add a small clamped integral term (`Ki`) once within `0.15 m` of the checkpoint so Int-Ball2 holds dead-center against Kibo cabin airflow during the 1.0 s Judge hold window.
2. **Important Caution**: Do **not** publish `/ctl/wrench` simultaneously while a `/ctl/command` Action is active — cancel `/ctl/command` first (or use `/ctl/wrench` exclusively after cancelling/stopping).
3. **Hybrid "Best of Both Worlds" Strategy**:
   - Use `/ctl/wrench` for fast cruise transit between checkpoints, OR use `/ctl/command` with **early cancellation** (`cancel_goal()` once within `0.07 m`, `7°` centering/roll, and low speed) — or switch to `/ctl/command` only for final station-keeping if needed. *(Always verify state transitions on `/ctl/status`!)*

### 4.2 Safe Corridor & Wall Avoidance

Although `SafeArea` (`X ∈ [0.20, 7.00]`, `Y ∈ [-0.80, 0.85]`, `Z ∈ [0.00, 1.68]`) is convex and free of interior obstacles in the Kibo JPM aisle, straight lines near the Docking Station (`X < 0.25`) or corners can graze walls if Int-Ball2 overshoots (remember vehicle radius is `0.10 m`).
- Clamp any intermediate waypoints into a slightly inset safe box:
  `X ∈ [0.25, 6.90]`, `Y ∈ [-0.75, 0.80]`, `Z ∈ [0.05, 1.60]`.
- Keep overshoot small when approaching checkpoints near walls (e.g., CP 1–5 & 7 at `Y ≈ -0.51`, CP 9 at `Y ≈ +0.55`, CP 12 at `X ≈ 0.48`).

### 4.3 Visual Verification with OpenCV 3.3.1 ArUco (`/camera_main/image_raw`)

If you want to visually detect the AR markers (valuable for real-hardware / Finals readiness and verifying marker centering):
- **Dictionary**: `cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)` (marker IDs `1..12`)
- **Marker Side Length**: `0.02` m (2 cm)
- **Camera Intrinsics**: Subscribe to `/camera_main/camera_info` once to cache `K` (3×3 matrix) and `D` (distortion coefficients).
- **Camera Mounting Offset**: `[+0.14, 0.0, 0.0]` m in `body` frame.
- Convert `sensor_msgs/Image` to OpenCV BGR/grayscale with `cv_bridge.CvBridge().imgmsg_to_cv2(msg, 'mono8')`, run `cv2.aruco.detectMarkers(...)` and `cv2.aruco.estimatePoseSingleMarkers(...)`.
- **Performance Tip**: Only run ArUco detection when approaching/arriving at a checkpoint (not on every frame at full rate during transit), especially on ARM64 (Jetson TX2 / Web Simulator)!

### 4.4 C++14 Upgrade Option (`user_template_node.cpp`)

If you implement a high-rate (50–100 Hz) custom `/ctl/wrench` controller or heavy OpenCV image processing, **C++14** (`users/catkin_ws/src/krpc_user/src/user_template_node.cpp`) eliminates Python GIL overhead and runs significantly faster on the ARM64 Web Simulator. Switch to it by changing `team_user_script` in `launch/krpc_user.launch` to `user_template_node`.

---

## 5. Benchmarking & Verification Checklist

Before submitting to the Web Simulator, run this test matrix locally:

1. **Smoke test (`easy`)**: `LEVELS=easy bash ./simulation.sh` → Confirm 6/6 Lv3 + Goal `true`.
2. **Standard test (`normal`)**: `LEVELS=normal bash ./simulation.sh` → Confirm 8/8 Lv3 + Goal `true`, check `duration_sec`.
3. **Stress test (`veryhard`)**: `LEVELS=veryhard bash ./simulation.sh` → Confirm 12/12 Lv3 + Goal `true` well under `300 s` (aim for `< 200 s` to leave margin for ARM64 / airflow variance).
4. **Multiple random seeds**: Run `veryhard` at least 3–5 times (each run generates a new random `cheat_sheet.json`) to verify zero edge-case failures.
5. **ARM64 / Web Simulator Verification**: Package with `cd users && bash ./packing.sh my_submission` and test on the Web Simulator (`https://jaxa.krpc.jp/user-auth`), which runs on ARM64 closer to the real Jetson TX2 hardware.

---

**Next**: Keep [04. API, Simulation & Troubleshooting Reference](./04_API_AND_SIMULATION_REFERENCE.md) handy while developing and debugging.
