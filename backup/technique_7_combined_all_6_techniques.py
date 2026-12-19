#!/usr/bin/python3
# -*- coding:utf-8 -*-

# ==============================================================
# Techniques : Combine All Techniqes 1-6 all togehter
# Integrates T1–T6 cleanly into one script for classroom demos.
# ==============================================================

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
    """
    MASTER COMBINED NODE: All 6 Techniques Integrated
    Built directly on the default user_template.py.

      T1: Goal-Anchored Attitude-Aware Route Planning
      T2: Two-Zone Standoff + Momentum Damping + Settle Pause
      T3: Attitude-Coupled Transit (Normalized Quaternions in Flight)
      T4: Guarded Quadratic Bezier Arc Path (with KOZ Fallback)
      T5: Fault-Tolerant Loop, Bounded Retries & Goal Hold
      T6: Three-Margin Audit via /sensor_fusion/navigation Telemetry
    """

    # Toggles & tuning constants (easy for students to experiment with!)
    USE_ARC_PATH = True
    STANDOFF_DIST_M = 0.25
    DAMP_PAUSE_SEC = 0.35
    SETTLE_PAUSE_SEC = 0.70
    GOAL_HOLD_SEC = 1.50
    ATTITUDE_WEIGHT = 0.25
    MAX_RETRIES = 2

    DEFAULT_START_POS = [0.20, 0.00, 0.00]
    DEFAULT_START_QUAT = [0.0, 0.0, 0.0, 1.0]
    KOZ_CENTER = [1.10, -0.20, 0.10]
    KOZ_SAFE_RADIUS_M = 0.25

    def __init__(self):
        rospy.init_node('krpc_user')

        # Action clients
        self.__command = actionlib.SimpleActionClient('/ctl/command', CtlCommandAction)
        self.__checkpoint_client = actionlib.SimpleActionClient('/event/checkpoint_passed', CheckpointPassedAction)

        # Service clients
        self.__mission_start = rospy.ServiceProxy('/event/mission_start', MissionStart)
        self.__mission_finished = rospy.ServiceProxy('/event/mission_finished', MissionFinished)
        self.__checkpoints = rospy.ServiceProxy('/mission/get_checkpoints', CheckPoints)

        # Subscribers
        self.__subscriber_start = rospy.Subscriber('/ib2_user/start', UserLogic, self.__callback_start)  # DO NOT REMOVE
        self.__subscriber_nav = rospy.Subscriber('/sensor_fusion/navigation', Navigation, self.__callback_nav)

        # Service server (DO NOT REMOVE)
        self.__stop_processing_server = rospy.Service('/ib2_user/stop', StopProcessingUserNode, self.__stop_processing)

        self.__started = False
        self.__action_active = False
        self.__current_pos = None
        self.__current_quat = None
        rospy.set_param('/ib2_user/ready', True)  # DO NOT REMOVE

    def __callback_nav(self, data):
        p = data.pose.pose.position
        o = data.pose.pose.orientation
        self.__current_pos = [float(p.x), float(p.y), float(p.z)]
        self.__current_quat = [float(o.x), float(o.y), float(o.z), float(o.w)]

    def __dist_3d(self, a, b):
        return math.sqrt((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2 + (b[2] - a[2]) ** 2)

    def __normalize_quat(self, q):
        norm = math.sqrt(q[0] ** 2 + q[1] ** 2 + q[2] ** 2 + q[3] ** 2)
        if norm < 1e-8:
            return [0.0, 0.0, 0.0, 1.0]
        return [float(v) / norm for v in q]

    def __quat_angle_diff_rad(self, q1, q2):
        a = self.__normalize_quat(q1)
        b = self.__normalize_quat(q2)
        dot = min(1.0, max(-1.0, abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3])))
        return 2.0 * math.acos(dot)

    def __notify_mission_start(self):
        rospy.wait_for_service('/event/mission_start')
        res = self.__mission_start()
        rospy.loginfo('mission_start: success=%s message=%s', res.success, res.message)
        return res.success

    def __notify_mission_finished(self):
        rospy.wait_for_service('/event/mission_finished')
        res = self.__mission_finished()
        rospy.loginfo('mission_finished: success=%s message=%s', res.success, res.message)
        return res.success

    def __notify_checkpoint_passed(self, checkpoint_id):
        self.__checkpoint_client.wait_for_server()
        self.__checkpoint_client.send_goal(CheckpointPassedGoal(checkpoint_id=checkpoint_id))
        while not rospy.is_shutdown():
            if self.__checkpoint_client.wait_for_result(rospy.Duration(0.2)):
                res = self.__checkpoint_client.get_result()
                rospy.loginfo('[CHECKPOINT] CP %d -> success=%s msg=%s', checkpoint_id, res.success, res.message)
                return res.success
        if rospy.is_shutdown():
            self.__checkpoint_client.cancel_goal()
        return False

    def __get_checkpoint_id(self, checkpoint):
        for key in ('checkpoint_id', 'checkpointid', 'id'):
            if key in checkpoint:
                return int(checkpoint[key])
        return None

    def __fetch_all_checkpoints(self):
        rospy.wait_for_service('/mission/get_checkpoints')
        res = self.__checkpoints()
        if not res.success:
            return [], None
        try:
            payload = json.loads(res.message)
            goalpoint_id = payload.get('goalpoint_id')
            if goalpoint_id is not None:
                goalpoint_id = int(goalpoint_id)
            parsed = []
            for cp in payload.get('checkpoints', payload.get('Checkpoints', [])):
                cp_id = self.__get_checkpoint_id(cp)
                pos = cp.get('position', [0.0, 0.0, 0.0])
                quat = [0.0, 0.0, 0.0, 1.0]
                att = cp.get('attitude')
                if isinstance(att, dict) and isinstance(att.get('quaternion'), list) and len(att['quaternion']) >= 4:
                    quat = self.__normalize_quat([float(x) for x in att['quaternion'][:4]])
                if cp_id is not None and isinstance(pos, list) and len(pos) >= 3:
                    parsed.append({
                        'checkpoint_id': cp_id,
                        'position': [float(pos[0]), float(pos[1]), float(pos[2])],
                        'quaternion': quat,
                        'is_goal': (goalpoint_id is not None and cp_id == goalpoint_id),
                    })
            return parsed, goalpoint_id
        except Exception as e:
            rospy.logwarn('Failed to parse checkpoints: %s', e)
            return [], None

    # T1: Attitude-aware route ordering, goal anchored last
    def __plan_route(self, start_pos, start_quat, checkpoints):
        non_goals = [cp for cp in checkpoints if not cp['is_goal']]
        goals = [cp for cp in checkpoints if cp['is_goal']]
        cur_pos, cur_quat = list(start_pos), list(start_quat)
        ordered = []
        while non_goals:
            best_idx = min(
                range(len(non_goals)),
                key=lambda i: (
                    self.__dist_3d(cur_pos, non_goals[i]['position'])
                    + self.ATTITUDE_WEIGHT * self.__quat_angle_diff_rad(cur_quat, non_goals[i]['quaternion'])
                ),
            )
            nxt = non_goals.pop(best_idx)
            ordered.append(nxt)
            cur_pos, cur_quat = nxt['position'], nxt['quaternion']
        ordered.extend(goals)
        return ordered

    # T2 + T3 + T4: Guarded arc standoff + attitude-coupled transit + damping
    def __send_pose(self, position, quaternion):
        q = self.__normalize_quat(quaternion)
        target = PoseStamped()
        target.pose.position.x = position[0]
        target.pose.position.y = position[1]
        target.pose.position.z = position[2]
        target.pose.orientation.x = q[0]
        target.pose.orientation.y = q[1]
        target.pose.orientation.z = q[2]
        target.pose.orientation.w = q[3]

        goal = CtlCommandGoal(target=target, type=CtlStatusType(type=CtlStatusType.MOVE_TO_ABSOLUTE_TARGET))
        self.__action_active = True
        try:
            self.__command.send_goal(goal)
            while not rospy.is_shutdown():
                if self.__command.wait_for_result(rospy.Duration(0.2)):
                    return self.__command.get_result().type == CtlCommandResult.TERMINATE_SUCCESS
            if rospy.is_shutdown():
                self.__command.cancel_goal()
            return False
        finally:
            self.__action_active = False

    def __fly_to_checkpoint(self, start_pos, cp):
        end_pos = cp['position']
        quat = cp['quaternion']
        dist = self.__dist_3d(start_pos, end_pos)

        # Build standoff point if far enough
        if dist > self.STANDOFF_DIST_M + 0.05:
            scale = (dist - self.STANDOFF_DIST_M) / dist
            standoff = [start_pos[k] + (end_pos[k] - start_pos[k]) * scale for k in range(3)]
            if self.USE_ARC_PATH and dist > 0.70:
                mid = [
                    0.5 * (start_pos[0] + standoff[0]),
                    0.5 * (start_pos[1] + standoff[1]) + 0.12,
                    0.5 * (start_pos[2] + standoff[2]),
                ]
                if self.__dist_3d(mid, self.KOZ_CENTER) > self.KOZ_SAFE_RADIUS_M:
                    self.__send_pose(mid, quat)
            self.__send_pose(standoff, quat)
            rospy.sleep(self.DAMP_PAUSE_SEC)

        ok = self.__send_pose(end_pos, quat)
        if ok:
            rospy.sleep(self.GOAL_HOLD_SEC if cp['is_goal'] else self.SETTLE_PAUSE_SEC)
        return ok

    # T6: Margin audit
    def __audit_margins(self, cp):
        if self.__current_pos is None or self.__current_quat is None:
            return
        pos_err = self.__dist_3d(self.__current_pos, cp['position'])
        ang_deg = math.degrees(self.__quat_angle_diff_rad(self.__current_quat, cp['quaternion']))
        rospy.loginfo('[AUDIT] CP %d | pos_err=%.4fm | att_err=%.2fdeg', cp['checkpoint_id'], pos_err, ang_deg)

    def __run_user_flow(self, msg):
        try:
            if not self.__notify_mission_start():
                return

            # USER EDIT AREA
            # ***********************************************
            checkpoints, goalpoint_id = self.__fetch_all_checkpoints()
            if not checkpoints:
                rospy.logwarn('[MASTER] No checkpoints received.')
                return

            start_pos = self.__current_pos if self.__current_pos is not None else list(self.DEFAULT_START_POS)
            start_quat = self.__current_quat if self.__current_quat is not None else list(self.DEFAULT_START_QUAT)
            route = self.__plan_route(start_pos, start_quat, checkpoints)
            rospy.loginfo('[MASTER] Route (goal=%s): %s', goalpoint_id, [cp['checkpoint_id'] for cp in route])

            completed_ids = set()
            cur_pos = start_pos

            # T5: Fault-tolerant bounded retry loop
            for cp in route:
                cp_id = cp['checkpoint_id']
                if cp_id in completed_ids or rospy.is_shutdown():
                    continue
                for attempt in range(1, self.MAX_RETRIES + 1):
                    if rospy.is_shutdown():
                        break
                    rospy.loginfo('[MASTER] CP %d attempt %d/%d', cp_id, attempt, self.MAX_RETRIES)
                    if self.__fly_to_checkpoint(cur_pos, cp):
                        self.__audit_margins(cp)
                        if self.__notify_checkpoint_passed(cp_id):
                            completed_ids.add(cp_id)
                            cur_pos = list(cp['position'])
                            break
                    rospy.logwarn('[MASTER] CP %d attempt %d failed.', cp_id, attempt)

            rospy.loginfo('[MASTER] Finished: %d/%d checkpoints passed.', len(completed_ids), len(route))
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
            rospy.loginfo('finish processing')
            return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.SUCCESS)
        except Exception as exc:
            rospy.logerr('stop processing failed: %s', exc)
            return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.ERROR)

    def run(self):
        rospy.spin()


if __name__ == '__main__':
    UserTemplate().run()