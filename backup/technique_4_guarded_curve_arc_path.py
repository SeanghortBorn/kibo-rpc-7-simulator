#!/usr/bin/python3
# -*- coding:utf-8 -*-

# ==============================================================
# Techniques 4: Guarded Curve / Arc Path
# Samples a quadratic Bézier arc when helpful, with an automatic straight-line fallback if the midpoint gets close to a Keep-Out Zone (KOZ).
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
from ib2_msgs.msg import CtlCommandAction, CtlCommandGoal, CtlCommandResult, CtlStatusType


class UserTemplate:
    """
    TECHNIQUE 4: Guarded Quadratic Bezier Curve / Arc Path
    Built directly on the default user_template.py.

    What changed from default:
      - Added __build_guarded_arc_waypoints(start_pos, target_cp) which creates
        smooth curved intermediate points using a quadratic Bezier curve.
      - Includes a simple KOZ safety check: if the curve midpoint gets too close
        to a known Keep-Out Zone center, it automatically falls back to a linear path.
    """

    DEFAULT_START_POS = [0.20, 0.00, 0.00]
    ARC_STEPS = 2
    ARC_LATERAL_OFFSET_M = 0.12
    MIN_DIST_FOR_ARC_M = 0.70
    KOZ_CENTER = [1.10, -0.20, 0.10]
    KOZ_SAFE_RADIUS_M = 0.25

    def __init__(self):
        rospy.init_node('krpc_user')

        self.__command = actionlib.SimpleActionClient('/ctl/command', CtlCommandAction)
        self.__checkpoint_client = actionlib.SimpleActionClient('/event/checkpoint_passed', CheckpointPassedAction)

        self.__mission_start = rospy.ServiceProxy('/event/mission_start', MissionStart)
        self.__mission_finished = rospy.ServiceProxy('/event/mission_finished', MissionFinished)
        self.__checkpoints = rospy.ServiceProxy('/mission/get_checkpoints', CheckPoints)

        self.__subscriber_start = rospy.Subscriber('/ib2_user/start', UserLogic, self.__callback_start)
        self.__stop_processing_server = rospy.Service('/ib2_user/stop', StopProcessingUserNode, self.__stop_processing)

        self.__started = False
        self.__action_active = False
        rospy.set_param('/ib2_user/ready', True)

    def __notify_mission_start(self):
        rospy.wait_for_service('/event/mission_start')
        return self.__mission_start().success

    def __notify_mission_finished(self):
        rospy.wait_for_service('/event/mission_finished')
        return self.__mission_finished().success

    def __notify_checkpoint_passed(self, checkpoint_id):
        self.__checkpoint_client.wait_for_server()
        self.__checkpoint_client.send_goal(CheckpointPassedGoal(checkpoint_id=checkpoint_id))
        while not rospy.is_shutdown():
            if self.__checkpoint_client.wait_for_result(rospy.Duration(0.2)):
                return self.__checkpoint_client.get_result().success
        if rospy.is_shutdown():
            self.__checkpoint_client.cancel_goal()
        return False

    def __dist_3d(self, a, b):
        return math.sqrt((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2 + (b[2] - a[2]) ** 2)

    def __get_checkpoint_id(self, checkpoint):
        for key in ('checkpoint_id', 'checkpointid', 'id'):
            if key in checkpoint:
                return int(checkpoint[key])
        return None

    def __fetch_all_checkpoints(self):
        rospy.wait_for_service('/mission/get_checkpoints')
        res = self.__checkpoints()
        if not res.success:
            return []
        try:
            payload = json.loads(res.message)
            parsed = []
            for cp in payload.get('checkpoints', payload.get('Checkpoints', [])):
                cp_id = self.__get_checkpoint_id(cp)
                pos = cp.get('position', [0.0, 0.0, 0.0])
                quat = [0.0, 0.0, 0.0, 1.0]
                att = cp.get('attitude')
                if isinstance(att, dict) and isinstance(att.get('quaternion'), list) and len(att['quaternion']) >= 4:
                    quat = [float(x) for x in att['quaternion'][:4]]
                if cp_id is not None and isinstance(pos, list) and len(pos) >= 3:
                    parsed.append({
                        'checkpoint_id': cp_id,
                        'position': [float(pos[0]), float(pos[1]), float(pos[2])],
                        'quaternion': quat,
                    })
            return parsed
        except Exception:
            return []

    def __build_guarded_arc_waypoints(self, start_pos, end_pos):
        """Quadratic Bezier arc B(t) = (1-t)^2*P0 + 2(1-t)t*P1 + t^2*P2 with KOZ fallback."""
        dist = self.__dist_3d(start_pos, end_pos)
        if dist < self.MIN_DIST_FOR_ARC_M:
            return [end_pos]

        mid = [
            0.5 * (start_pos[0] + end_pos[0]),
            0.5 * (start_pos[1] + end_pos[1]) + self.ARC_LATERAL_OFFSET_M,
            0.5 * (start_pos[2] + end_pos[2]),
        ]
        use_curve = self.__dist_3d(mid, self.KOZ_CENTER) > self.KOZ_SAFE_RADIUS_M
        if not use_curve:
            rospy.logwarn('[T4] Curve midpoint near KOZ; falling back to straight path.')
            return [end_pos]

        waypoints = []
        for step in range(1, self.ARC_STEPS + 1):
            t = float(step) / self.ARC_STEPS
            pt = [
                (1 - t) ** 2 * start_pos[k] + 2 * (1 - t) * t * mid[k] + (t ** 2) * end_pos[k]
                for k in range(3)
            ]
            waypoints.append(pt)
        return waypoints

    def __send_pose(self, position, quaternion):
        target = PoseStamped()
        target.pose.position.x = position[0]
        target.pose.position.y = position[1]
        target.pose.position.z = position[2]
        target.pose.orientation.x = quaternion[0]
        target.pose.orientation.y = quaternion[1]
        target.pose.orientation.z = quaternion[2]
        target.pose.orientation.w = quaternion[3]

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

    def __run_user_flow(self, msg):
        try:
            if not self.__notify_mission_start():
                return

            # USER EDIT AREA
            # ***********************************************
            cur_pos = list(self.DEFAULT_START_POS)
            for cp in self.__fetch_all_checkpoints():
                if rospy.is_shutdown():
                    break
                waypoints = self.__build_guarded_arc_waypoints(cur_pos, cp['position'])
                rospy.loginfo('[T4] CP %d using %d waypoint(s)', cp['checkpoint_id'], len(waypoints))
                ok = True
                for wp in waypoints:
                    ok = self.__send_pose(wp, cp['quaternion'])
                    if not ok:
                        break
                if ok:
                    self.__notify_checkpoint_passed(cp['checkpoint_id'])
                    cur_pos = list(cp['position'])
            # ***********************************************

            if not rospy.is_shutdown():
                self.__notify_mission_finished()
        except Exception as exc:
            rospy.logerr('user flow failed: %s', exc)

    def __callback_start(self, msg):
        if self.__started:
            return
        self.__started = True
        self.__run_user_flow(msg)

    def __stop_processing(self, request):
        try:
            if self.__action_active:
                self.__command.cancel_goal()
            return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.SUCCESS)
        except Exception:
            return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.ERROR)

    def run(self):
        rospy.spin()


if __name__ == '__main__':
    UserTemplate().run()