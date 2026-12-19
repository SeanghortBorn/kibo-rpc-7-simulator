#!/usr/bin/python3
# -*- coding:utf-8 -*-
# ==============================================================================
# 7th Kibo-RPC — UPGRADED MODULAR USER TEMPLATE (user_template.py)
# Combines the improved, feature-flagged techniques:
#   1. Exact Held-Karp DP route planning for <= 10 non-goal CPs (greedy fallback)
#      with goalpoint_id ALWAYS anchored last + attitude-aware edge cost.
#   2. Distance- & angle-gated standoff approach (only slows down when needed).
#   3. Normalized attitude-coupled transit + scaled settle pause + goal hold.
#   4. Corridor-guarded curve/arc sampling (OFF by default; perpendicular offset
#      so it never bends blindly along +y).
#   5. Remaining-time budget guard + bounded retries + visited_ids tracking.
#   6. Live /sensor_fusion/navigation telemetry + 3-margin audit logging.
#   7. Mandatory ROS lifecycle hooks & finite timeouts preserved.
# ==============================================================================
import json
import math
import rospy
import actionlib
from platform_msgs.msg import UserLogic
from platform_msgs.srv import StopProcessingUserNode, StopProcessingUserNodeResponse
from geometry_msgs.msg import PoseStamped
from krpc_ib2_msgs.srv import MissionStart, MissionFinished, CheckPoints
from krpc_ib2_msgs.msg import CheckpointPassedAction, CheckpointPassedGoal
from ib2_msgs.msg import CtlCommandAction, CtlCommandGoal, CtlCommandResult, CtlStatusType, Navigation


class UserTemplate:

    # ------------------------------------------------------------------
    # FEATURE FLAGS & TUNABLE PARAMETERS (easy for A/B ablation testing)
    # ------------------------------------------------------------------
    DEFAULT_GOALPOINT_ID = 12
    MISSION_TIME_LIMIT_SEC = 300.0   # 5-minute official time limit
    GOAL_RESERVE_SEC = 28.0          # Stop retrying & head to goal if remaining time < this

    USE_EXACT_TSP = True             # Held-Karp DP for <= 10 non-goal CPs, greedy otherwise
    ATTITUDE_WEIGHT = 0.20           # Cost weight for quaternion angle difference (radians)

    ENABLE_GATED_STANDOFF = True     # Only insert standoff if move is long or turn is large
    STANDOFF_MIN_DIST_M = 0.55       # Minimum move distance (m) to trigger standoff
    STANDOFF_MIN_ANGLE_DEG = 35.0    # Minimum attitude change (deg) to trigger standoff
    STANDOFF_DIST_M = 0.25           # Distance (m) short of target to damp momentum
    STANDOFF_PAUSE_SEC = 0.20        # Brief pause at standoff point

    ENABLE_ARC_CURVE = False         # Feature-flagged OFF by default; enable for A/B testing
    ARC_STEPS = 2                    # Sub-waypoints along quadratic Bezier arc
    ARC_OFFSET_M = 0.12              # Perpendicular offset magnitude (m)
    KOZ_CENTER = (1.10, -0.20, 0.10) # Example KOZ sphere center (update per scenario)
    KOZ_RADIUS_M = 0.25              # Example KOZ sphere radius (m)

    SETTLE_SEC = 0.65                # Stabilization pause before intermediate checkpoint_passed
    GOAL_HOLD_SEC = 1.25             # Extra hold at goalpoint_id before mission_finished
    MAX_ATTEMPTS = 2                 # Max retry attempts per checkpoint

    SERVICE_TIMEOUT_SEC = 10.0       # Finite timeout for wait_for_service / wait_for_server
    MOVE_TIMEOUT_SEC = 45.0          # Finite timeout per /ctl/command move action

    def __init__(self):
        rospy.init_node('krpc_user')

        # Action clients
        self.__command = actionlib.SimpleActionClient('/ctl/command', CtlCommandAction)
        self.__checkpoint_client = actionlib.SimpleActionClient('/event/checkpoint_passed', CheckpointPassedAction)

        # Service clients
        self.__mission_start = rospy.ServiceProxy('/event/mission_start', MissionStart)
        self.__mission_finished = rospy.ServiceProxy('/event/mission_finished', MissionFinished)
        self.__checkpoints = rospy.ServiceProxy('/mission/get_checkpoints', CheckPoints)

        # Mandatory lifecycle hooks (DO NOT REMOVE)
        self.__subscriber_start = rospy.Subscriber('/ib2_user/start', UserLogic, self.__callback_start)
        self.__stop_processing_server = rospy.Service('/ib2_user/stop', StopProcessingUserNode, self.__stop_processing)

        # Live navigation telemetry subscriber
        self.__subscriber_nav = rospy.Subscriber('/sensor_fusion/navigation', Navigation, self.__callback_nav)

        # Internal state
        self.__started = False
        self.__action_active = False
        self.__checkpoint_action_active = False
        self.__mission_start_time = None
        self.__goalpoint_id = self.DEFAULT_GOALPOINT_ID
        self.__visited_ids = set()

        self.__current_pose = {
            'position': [0.200, 0.000, 0.000],
            'quaternion': [0.0, 0.0, 0.0, 1.0],
        }
        self.__has_nav = False

        # Signal readiness (DO NOT REMOVE)
        rospy.set_param('/ib2_user/ready', True)

    # ------------------------------------------------------------------
    # TELEMETRY & 3D MATH HELPERS
    # ------------------------------------------------------------------
    def __callback_nav(self, data):
        p = data.pose.pose.position
        q = data.pose.pose.orientation
        self.__current_pose = {
            'position': [float(p.x), float(p.y), float(p.z)],
            'quaternion': self.__normalize_quat([q.x, q.y, q.z, q.w]),
        }
        self.__has_nav = True

    def __dist_3d(self, a, b):
        return math.sqrt((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2 + (b[2] - a[2]) ** 2)

    def __normalize_quat(self, q):
        norm = math.sqrt(sum(float(v) * float(v) for v in q))
        if norm < 1e-8:
            return [0.0, 0.0, 0.0, 1.0]
        return [float(v) / norm for v in q]

    def __quat_angle_diff_rad(self, q1, q2):
        a = self.__normalize_quat(q1)
        b = self.__normalize_quat(q2)
        dot = abs(sum(x * y for x, y in zip(a, b)))
        dot = min(1.0, max(-1.0, dot))
        return 2.0 * math.acos(dot)

    def __edge_cost(self, pose_a, pose_b):
        d = self.__dist_3d(pose_a['position'], pose_b['position'])
        ang = self.__quat_angle_diff_rad(pose_a['quaternion'], pose_b['quaternion'])
        return d + self.ATTITUDE_WEIGHT * ang

    def __remaining_time_sec(self):
        if self.__mission_start_time is None:
            return self.MISSION_TIME_LIMIT_SEC
        elapsed = (rospy.Time.now() - self.__mission_start_time).to_sec()
        return max(0.0, self.MISSION_TIME_LIMIT_SEC - elapsed)

    # ------------------------------------------------------------------
    # MANDATORY EVENT WRAPPERS (WITH FINITE TIMEOUTS)
    # ------------------------------------------------------------------
    def __notify_mission_start(self):
        try:
            rospy.wait_for_service('/event/mission_start', timeout=self.SERVICE_TIMEOUT_SEC)
            res = self.__mission_start()
            rospy.loginfo('mission_start: success=%s message=%s', res.success, res.message)
            if res.success:
                self.__mission_start_time = rospy.Time.now()
            return res.success
        except rospy.ROSException as exc:
            rospy.logerr('mission_start unavailable: %s', exc)
            return False

    def __notify_mission_finished(self):
        try:
            rospy.wait_for_service('/event/mission_finished', timeout=self.SERVICE_TIMEOUT_SEC)
            res = self.__mission_finished()
            rospy.loginfo('mission_finished: success=%s message=%s', res.success, res.message)
            return res.success
        except rospy.ROSException as exc:
            rospy.logerr('mission_finished unavailable: %s', exc)
            return False

    def __notify_checkpoint_passed(self, checkpoint_id):
        rospy.loginfo('notify checkpoint_id=%d passed', checkpoint_id)
        if not self.__checkpoint_client.wait_for_server(rospy.Duration(self.SERVICE_TIMEOUT_SEC)):
            rospy.logerr('checkpoint_passed action server unavailable')
            return False, 'server_unavailable'

        goal = CheckpointPassedGoal(checkpoint_id=checkpoint_id)
        self.__checkpoint_action_active = True
        try:
            self.__checkpoint_client.send_goal(goal)
            deadline = rospy.Time.now() + rospy.Duration(10.0)
            while not rospy.is_shutdown():
                if self.__checkpoint_client.wait_for_result(rospy.Duration(0.2)):
                    res = self.__checkpoint_client.get_result()
                    rospy.loginfo('checkpoint_passed result: success=%s msg=%s', res.success, res.message)
                    return res.success, res.message
                if rospy.Time.now() > deadline:
                    self.__checkpoint_client.cancel_goal()
                    rospy.logwarn('checkpoint_passed timed out for CP %d', checkpoint_id)
                    return False, 'timeout'
            self.__checkpoint_client.cancel_goal()
            return False, 'shutdown'
        finally:
            self.__checkpoint_action_active = False

    # ------------------------------------------------------------------
    # TECHNIQUE 1: CHECKPOINT PARSING & EXACT/GREEDY GOAL-LAST ROUTING
    # ------------------------------------------------------------------
    def __get_checkpoint_id(self, cp):
        for key in ('checkpoint_id', 'checkpointid', 'id'):
            if key in cp:
                return int(cp[key])
        return None

    def __fetch_all_checkpoints(self):
        try:
            rospy.wait_for_service('/mission/get_checkpoints', timeout=self.SERVICE_TIMEOUT_SEC)
            res = self.__checkpoints()
        except rospy.ROSException as exc:
            rospy.logerr('get_checkpoints unavailable: %s', exc)
            return []

        if not res.success:
            rospy.logwarn('get_checkpoints failed: %s', res.message)
            return []

        try:
            payload = json.loads(res.message)
            if 'goalpoint_id' in payload and payload['goalpoint_id'] is not None:
                self.__goalpoint_id = int(payload['goalpoint_id'])

            raw_cps = payload.get('checkpoints', payload.get('Checkpoints', []))
            parsed = []
            for cp in raw_cps:
                if not isinstance(cp, dict):
                    continue
                cp_id = self.__get_checkpoint_id(cp)
                pos = cp.get('position')
                if cp_id is None or not (isinstance(pos, list) and len(pos) >= 3):
                    continue

                quat = [0.0, 0.0, 0.0, 1.0]
                if isinstance(cp.get('attitude'), dict):
                    aq = cp['attitude'].get('quaternion')
                    if isinstance(aq, list) and len(aq) >= 4:
                        quat = self.__normalize_quat(aq)

                parsed.append({
                    'checkpoint_id': cp_id,
                    'position': [float(pos[0]), float(pos[1]), float(pos[2])],
                    'quaternion': quat,
                    'is_goal': (cp_id == self.__goalpoint_id),
                })
            return parsed
        except Exception as exc:
            rospy.logwarn('Failed to parse checkpoints payload: %s', exc)
            return []

    def __plan_greedy_route(self, non_goals, goals, start_pose):
        remaining = list(non_goals)
        cur_pose = start_pose
        ordered = []
        while remaining:
            best_idx = min(range(len(remaining)), key=lambda i: self.__edge_cost(cur_pose, remaining[i]))
            nxt = remaining.pop(best_idx)
            ordered.append(nxt)
            cur_pose = nxt
        ordered.extend(goals)
        return ordered

    def __plan_optimal_route(self, checkpoints, start_pose):
        non_goals = [cp for cp in checkpoints if not cp['is_goal']]
        goals = [cp for cp in checkpoints if cp['is_goal']]
        n = len(non_goals)

        if not self.USE_EXACT_TSP or n == 0 or n > 10:
            return self.__plan_greedy_route(non_goals, goals, start_pose)

        # Precompute distances
        start_to = [self.__edge_cost(start_pose, non_goals[i]) for i in range(n)]
        dist = [[self.__edge_cost(non_goals[i], non_goals[j]) for j in range(n)] for i in range(n)]
        to_goal = [
            self.__edge_cost(non_goals[i], goals[0]) if goals else 0.0
            for i in range(n)
        ]

        # Held-Karp DP: dp[mask][last] = (best_cost, prev_index)
        dp = {}
        for i in range(n):
            dp[(1 << i, i)] = (start_to[i], -1)

        for mask in range(1, 1 << n):
            for last in range(n):
                if not (mask & (1 << last)):
                    continue
                if (mask, last) not in dp:
                    continue
                cur_cost, _ = dp[(mask, last)]
                for nxt in range(n):
                    if mask & (1 << nxt):
                        continue
                    nxt_mask = mask | (1 << nxt)
                    cand_cost = cur_cost + dist[last][nxt]
                    key = (nxt_mask, nxt)
                    if key not in dp or cand_cost < dp[key][0]:
                        dp[key] = (cand_cost, last)

        full_mask = (1 << n) - 1
        best_last = min(range(n), key=lambda i: dp[(full_mask, i)][0] + to_goal[i])

        # Reconstruct route
        order_idx = []
        mask, cur = full_mask, best_last
        while cur != -1:
            order_idx.append(cur)
            _, prev = dp[(mask, cur)]
            mask &= ~(1 << cur)
            cur = prev
        order_idx.reverse()

        ordered = [non_goals[i] for i in order_idx]
        ordered.extend(goals)
        return ordered

    # ------------------------------------------------------------------
    # TECHNIQUE 2 & 4: GATED STANDOFF + CORRIDOR-GUARDED ARC PATH
    # ------------------------------------------------------------------
    def __segment_min_dist_to_point(self, a, b, p):
        ab = [b[k] - a[k] for k in range(3)]
        ab_len_sq = sum(v * v for v in ab)
        if ab_len_sq < 1e-10:
            return self.__dist_3d(a, p)
        t = sum((p[k] - a[k]) * ab[k] for k in range(3)) / ab_len_sq
        t = min(1.0, max(0.0, t))
        closest = [a[k] + t * ab[k] for k in range(3)]
        return self.__dist_3d(closest, p)

    def __build_path_to_checkpoint(self, start_pose, target_cp):
        start_pos = start_pose['position']
        target_pos = target_cp['position']
        dx = target_pos[0] - start_pos[0]
        dy = target_pos[1] - start_pos[1]
        dz = target_pos[2] - start_pos[2]
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        ang_deg = math.degrees(self.__quat_angle_diff_rad(start_pose['quaternion'], target_cp['quaternion']))

        waypoints = []
        need_standoff = (
            self.ENABLE_GATED_STANDOFF
            and dist > self.STANDOFF_DIST_M + 0.05
            and (dist >= self.STANDOFF_MIN_DIST_M or ang_deg >= self.STANDOFF_MIN_ANGLE_DEG)
        )

        if need_standoff:
            scale = (dist - self.STANDOFF_DIST_M) / dist
            standoff_pos = [
                start_pos[0] + dx * scale,
                start_pos[1] + dy * scale,
                start_pos[2] + dz * scale,
            ]

            # Corridor check before considering a curve
            direct_clearance = self.__segment_min_dist_to_point(start_pos, standoff_pos, self.KOZ_CENTER)
            use_arc = self.ENABLE_ARC_CURVE and direct_clearance < (self.KOZ_RADIUS_M + 0.15)

            if use_arc:
                # Perpendicular offset in XY plane (falls back to Z if purely vertical)
                xy_norm = math.sqrt(dx * dx + dy * dy)
                if xy_norm > 1e-4:
                    perp = [-dy / xy_norm, dx / xy_norm, 0.0]
                else:
                    perp = [1.0, 0.0, 0.0]
                ctrl = [
                    0.5 * (start_pos[k] + standoff_pos[k]) + self.ARC_OFFSET_M * perp[k]
                    for k in range(3)
                ]
                for step in range(1, self.ARC_STEPS + 1):
                    t = float(step) / float(self.ARC_STEPS)
                    pt = [
                        (1 - t) ** 2 * start_pos[k] + 2 * (1 - t) * t * ctrl[k] + (t ** 2) * standoff_pos[k]
                        for k in range(3)
                    ]
                    waypoints.append(('arc_standoff', pt))
            else:
                waypoints.append(('linear_standoff', standoff_pos))

        waypoints.append(('final_inspection', target_pos))
        return waypoints

    # ------------------------------------------------------------------
    # TECHNIQUE 3: ATTITUDE-COUPLED MOVE EXECUTION (WITH TIMEOUT)
    # ------------------------------------------------------------------
    def __move_to_pose(self, pos, quat, label):
        norm_q = self.__normalize_quat(quat)
        if not self.__command.wait_for_server(rospy.Duration(self.SERVICE_TIMEOUT_SEC)):
            rospy.logerr('/ctl/command action server unavailable')
            return False

        target = PoseStamped()
        target.pose.position.x, target.pose.position.y, target.pose.position.z = pos
        target.pose.orientation.x, target.pose.orientation.y, target.pose.orientation.z, target.pose.orientation.w = norm_q
        goal = CtlCommandGoal(target=target, type=CtlStatusType(type=CtlStatusType.MOVE_TO_ABSOLUTE_TARGET))

        self.__action_active = True
        try:
            self.__command.send_goal(goal)
            deadline = rospy.Time.now() + rospy.Duration(self.MOVE_TIMEOUT_SEC)
            while not rospy.is_shutdown():
                if self.__command.wait_for_result(rospy.Duration(0.2)):
                    res = self.__command.get_result()
                    ok = (res.type == CtlCommandResult.TERMINATE_SUCCESS)
                    if ok and not self.__has_nav:
                        self.__current_pose = {'position': list(pos), 'quaternion': list(norm_q)}
                    return ok
                if rospy.Time.now() > deadline:
                    self.__command.cancel_goal()
                    rospy.logwarn('Move timed out (%s)', label)
                    return False
            self.__command.cancel_goal()
            return False
        finally:
            self.__action_active = False

    # ------------------------------------------------------------------
    # TECHNIQUE 6: AUDIT LOGGING
    # ------------------------------------------------------------------
    def __log_audit(self, cp, attempt, passed, msg_str):
        pos_err = self.__dist_3d(cp['position'], self.__current_pose['position'])
        att_err = math.degrees(self.__quat_angle_diff_rad(cp['quaternion'], self.__current_pose['quaternion']))
        rem = self.__remaining_time_sec()
        rospy.loginfo(
            '[AUDIT] CP=%d attempt=%d passed=%s pos_err=%.4fm att_err=%.2fdeg rem=%.1fs msg="%s"',
            cp['checkpoint_id'], attempt, passed, pos_err, att_err, rem, msg_str
        )

    # ------------------------------------------------------------------
    # TECHNIQUE 5: TIME-GUARDED MISSION FLOW
    # ------------------------------------------------------------------
    def __run_user_flow(self, msg):
        try:
            if not self.__notify_mission_start():
                return

            # USER EDIT AREA
            # ***********************************************
            checkpoints = self.__fetch_all_checkpoints()
            if not checkpoints:
                rospy.logerr('No valid checkpoints returned; finishing mission.')
                self.__notify_mission_finished()
                return

            route = self.__plan_optimal_route(checkpoints, self.__current_pose)
            rospy.loginfo(
                '[UPGRADED] Route (%d CPs, goal=%d, exact_tsp=%s, arc=%s): %s',
                len(route), self.__goalpoint_id,
                self.USE_EXACT_TSP and len([c for c in route if not c['is_goal']]) <= 10,
                self.ENABLE_ARC_CURVE,
                [c['checkpoint_id'] for c in route],
            )

            for cp in route:
                if rospy.is_shutdown():
                    return
                cp_id = cp['checkpoint_id']
                if cp_id in self.__visited_ids:
                    continue

                # Remaining-time guard: skip remaining non-goal CPs to protect the goal
                if not cp['is_goal'] and self.__remaining_time_sec() < self.GOAL_RESERVE_SEC:
                    rospy.logwarn(
                        '[TIME GUARD] %.1fs left (< %.1fs). Skipping CP %d to head to goal %d.',
                        self.__remaining_time_sec(), self.GOAL_RESERVE_SEC, cp_id, self.__goalpoint_id
                    )
                    continue

                for attempt in range(1, self.MAX_ATTEMPTS + 1):
                    if not cp['is_goal'] and attempt > 1 and self.__remaining_time_sec() < (self.GOAL_RESERVE_SEC + 12.0):
                        rospy.logwarn('[TIME GUARD] Skipping retry on CP %d to preserve time.', cp_id)
                        break

                    path = self.__build_path_to_checkpoint(self.__current_pose, cp)
                    arrived = True
                    for label, pt in path:
                        if not self.__move_to_pose(pt, cp['quaternion'], '%s_CP%d' % (label, cp_id)):
                            arrived = False
                            break
                        if label != 'final_inspection':
                            rospy.sleep(self.STANDOFF_PAUSE_SEC)

                    if arrived:
                        settle = self.GOAL_HOLD_SEC if cp['is_goal'] else self.SETTLE_SEC
                        rospy.sleep(settle)
                        passed, msg_str = self.__notify_checkpoint_passed(cp_id)
                        self.__log_audit(cp, attempt, passed, msg_str)
                        if passed:
                            self.__visited_ids.add(cp_id)
                            if cp['is_goal']:
                                rospy.sleep(self.GOAL_HOLD_SEC)
                            break
                    else:
                        rospy.logwarn('[UPGRADED] Move failed CP=%d attempt=%d/%d', cp_id, attempt, self.MAX_ATTEMPTS)

            rospy.loginfo('[UPGRADED] Completed %d/%d checkpoints | %.1fs remaining',
                          len(self.__visited_ids), len(route), self.__remaining_time_sec())
            # ***********************************************

            if not rospy.is_shutdown():
                self.__notify_mission_finished()
        except Exception as exc:
            rospy.logerr('user flow failed: %s', exc)

    def __callback_start(self, msg):
        if self.__started:
            rospy.logwarn('start callback is already processed')
            return
        self.__started = True
        rospy.loginfo('start %s', msg)
        self.__run_user_flow(msg)

    def __stop_processing(self, request):
        try:
            if self.__action_active:
                self.__command.cancel_goal()
            if self.__checkpoint_action_active:
                self.__checkpoint_client.cancel_goal()
            rospy.loginfo('finish processing')
            return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.SUCCESS)
        except Exception as exc:
            rospy.logerr('stop processing failed: %s', exc)
            return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.ERROR)

    def run(self):
        rospy.spin()


if __name__ == '__main__':
    UserTemplate().run()