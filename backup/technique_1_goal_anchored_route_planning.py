#!/usr/bin/python3
# -*- coding:utf-8 -*-

# ==============================================================
# Techniques 1: Goal-Anchored Route Planning
# Visits all checkpoints returned by /mission/get_checkpoints, minimizes distance + rotation cost, and guarantees goalpoint_id is visited last.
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
    TECHNIQUE 1: Goal-Anchored Route Planning (All Checkpoints + Goal Last)
    Built directly on the default user_template.py.

    What changed from default:
      - Added helper math: __dist_3d, __normalize_quat, __quat_angle_diff_rad
      - Replaced __resolve_first_checkpoint_target (which only picked 1 CP)
        with __fetch_all_checkpoints (parses ALL checkpoints + goalpoint_id)
      - Added __plan_route_goal_last (nearest-neighbor using distance + attitude change)
      - Updated __run_user_flow to loop through every checkpoint in the planned route
    """

    DEFAULT_START_POS = [0.20, 0.00, 0.00]
    DEFAULT_START_QUAT = [0.0, 0.0, 0.0, 1.0]
    ATTITUDE_WEIGHT = 0.25  # Cost weight (meters per radian of rotation)

    def __init__(self):
        rospy.init_node('krpc_user')

        # Action clients
        self.__command = actionlib.SimpleActionClient('/ctl/command', CtlCommandAction)
        self.__checkpoint_client = actionlib.SimpleActionClient('/event/checkpoint_passed', CheckpointPassedAction)

        # Service clients
        self.__mission_start = rospy.ServiceProxy('/event/mission_start', MissionStart)
        self.__mission_finished = rospy.ServiceProxy('/event/mission_finished', MissionFinished)
        self.__checkpoints = rospy.ServiceProxy('/mission/get_checkpoints', CheckPoints)

        # Subscriber (DO NOT REMOVE)
        self.__subscriber_start = rospy.Subscriber('/ib2_user/start', UserLogic, self.__callback_start)

        # Service server (DO NOT REMOVE)
        self.__stop_processing_server = rospy.Service('/ib2_user/stop', StopProcessingUserNode, self.__stop_processing)

        self.__started = False
        self.__action_active = False
        rospy.set_param('/ib2_user/ready', True)  # DO NOT REMOVE

    def __notify_mission_start(self):
        rospy.wait_for_service('/event/mission_start')
        res = self.__mission_start()
        rospy.loginfo('mission_start result: success=%s message=%s', res.success, res.message)
        return res.success

    def __notify_mission_finished(self):
        rospy.wait_for_service('/event/mission_finished')
        res = self.__mission_finished()
        rospy.loginfo('mission_finished result: success=%s message=%s', res.success, res.message)
        return res.success

    def __notify_checkpoint_passed(self, checkpoint_id):
        rospy.loginfo('notify checkpoint_id=%d passed', checkpoint_id)
        self.__checkpoint_client.wait_for_server()
        goal = CheckpointPassedGoal()
        goal.checkpoint_id = checkpoint_id
        self.__checkpoint_client.send_goal(goal)
        while not rospy.is_shutdown():
            if self.__checkpoint_client.wait_for_result(rospy.Duration(0.2)):
                result = self.__checkpoint_client.get_result()
                rospy.loginfo('checkpoint_passed result: %s', result)
                return result.success
        if rospy.is_shutdown():
            self.__checkpoint_client.cancel_goal()
            rospy.logwarn('checkpoint_passed action cancelled by node shutdown')
        return False

    def __get_checkpoint_id(self, checkpoint):
        for key in ('checkpoint_id', 'checkpointid', 'id'):
            if key in checkpoint:
                return int(checkpoint[key])
        return None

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
        dot = abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3])
        dot = min(1.0, max(-1.0, dot))
        return 2.0 * math.acos(dot)

    def __fetch_all_checkpoints(self):
        """Returns (checkpoints_list, goalpoint_id)."""
        rospy.wait_for_service('/mission/get_checkpoints')
        res = self.__checkpoints()
        rospy.loginfo('get_checkpoints result: success=%s', res.success)
        if not res.success:
            return [], None

        try:
            payload = json.loads(res.message)
            raw_list = payload.get('checkpoints', payload.get('Checkpoints', []))
            goalpoint_id = payload.get('goalpoint_id')
            if goalpoint_id is not None:
                goalpoint_id = int(goalpoint_id)

            parsed = []
            for cp in raw_list:
                if not isinstance(cp, dict):
                    continue
                cp_id = self.__get_checkpoint_id(cp)
                if cp_id is None:
                    continue
                position = cp.get('position', [0.0, 0.0, 0.0])
                if not (isinstance(position, list) and len(position) >= 3):
                    continue
                quaternion = [0.0, 0.0, 0.0, 1.0]
                attitude = cp.get('attitude')
                if isinstance(attitude, dict):
                    aq = attitude.get('quaternion')
                    if isinstance(aq, list) and len(aq) >= 4:
                        quaternion = self.__normalize_quat([float(aq[0]), float(aq[1]), float(aq[2]), float(aq[3])])

                parsed.append({
                    'checkpoint_id': cp_id,
                    'position': [float(position[0]), float(position[1]), float(position[2])],
                    'quaternion': quaternion,
                    'is_goal': (goalpoint_id is not None and cp_id == goalpoint_id),
                })
            return parsed, goalpoint_id
        except Exception as e:
            rospy.logwarn('Failed to parse checkpoints payload: %s', e)
            return [], None

    def __plan_route_goal_last(self, start_pos, start_quat, checkpoints):
        """Greedy nearest-neighbor using 3D distance + attitude rotation cost, goal anchored last."""
        non_goals = [cp for cp in checkpoints if not cp['is_goal']]
        goals = [cp for cp in checkpoints if cp['is_goal']]

        cur_pos = list(start_pos)
        cur_quat = list(start_quat)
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
            cur_pos = nxt['position']
            cur_quat = nxt['quaternion']

        ordered.extend(goals)
        return ordered

    def __move_to_checkpoint(self, checkpoint_target):
        position = checkpoint_target['position']
        quaternion = self.__normalize_quat(checkpoint_target['quaternion'])
        rospy.loginfo(
            'moving to checkpoint_id=%d: x=%.3f y=%.3f z=%.3f',
            checkpoint_target['checkpoint_id'], position[0], position[1], position[2]
        )

        target = PoseStamped()
        target.pose.position.x = position[0]
        target.pose.position.y = position[1]
        target.pose.position.z = position[2]
        target.pose.orientation.x = quaternion[0]
        target.pose.orientation.y = quaternion[1]
        target.pose.orientation.z = quaternion[2]
        target.pose.orientation.w = quaternion[3]

        command_type = CtlStatusType(type=CtlStatusType.MOVE_TO_ABSOLUTE_TARGET)
        goal = CtlCommandGoal(target=target, type=command_type)
        self.__action_active = True
        try:
            self.__command.send_goal(goal)
            while not rospy.is_shutdown():
                if self.__command.wait_for_result(rospy.Duration(0.2)):
                    result = self.__command.get_result()
                    return result.type == CtlCommandResult.TERMINATE_SUCCESS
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
            checkpoints, goalpoint_id = self.__fetch_all_checkpoints()
            if not checkpoints:
                rospy.logwarn('[T1] No checkpoints loaded.')
                return

            route = self.__plan_route_goal_last(self.DEFAULT_START_POS, self.DEFAULT_START_QUAT, checkpoints)
            rospy.loginfo('[T1] Planned route (goal=%s): %s', goalpoint_id, [cp['checkpoint_id'] for cp in route])

            for cp in route:
                if rospy.is_shutdown():
                    break
                if self.__move_to_checkpoint(cp):
                    self.__notify_checkpoint_passed(cp['checkpoint_id'])
                else:
                    rospy.logwarn('[T1] Move failed for CP %d', cp['checkpoint_id'])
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