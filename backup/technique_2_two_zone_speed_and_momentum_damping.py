#!/usr/bin/python3
# -*- coding:utf-8 -*-

# ==============================================================
# Techniques 2: Two-Zone Speed & Momentum Damping
# Replaces blind "max fan speed" with a standoff point (0.25 m short) + damping pause + precision final approach + settle pause.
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
    TECHNIQUE 2: Two-Zone Speed & Momentum Damping (Standoff + Settle Pause)
    Built directly on the default user_template.py.

    What changed from default:
      - Instead of flying blindly into the final checkpoint at one burst,
        we split each move into:
          (a) Approach to a STANDOFF point 0.25 m before the target
          (b) Short damping pause to bleed off momentum
          (c) Final precision move to the target + settle pause before validation
      - Note: Int-Ball2's /ctl/command does not expose a raw 'max fan speed' knob
        in mission logic; two-zone standoff moves are the safe, legal way to
        control momentum and prevent overshoot/blur.
    """

    STANDOFF_DIST_M = 0.25
    DAMP_PAUSE_SEC = 0.40
    SETTLE_PAUSE_SEC = 0.75
    GOAL_SETTLE_SEC = 1.50
    DEFAULT_START_POS = [0.20, 0.00, 0.00]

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
        res = self.__mission_start()
        return res.success

    def __notify_mission_finished(self):
        rospy.wait_for_service('/event/mission_finished')
        res = self.__mission_finished()
        return res.success

    def __notify_checkpoint_passed(self, checkpoint_id):
        self.__checkpoint_client.wait_for_server()
        goal = CheckpointPassedGoal(checkpoint_id=checkpoint_id)
        self.__checkpoint_client.send_goal(goal)
        while not rospy.is_shutdown():
            if self.__checkpoint_client.wait_for_result(rospy.Duration(0.2)):
                return self.__checkpoint_client.get_result().success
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
                    quat = [float(x) for x in att['quaternion'][:4]]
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

    def __move_with_damping(self, start_pos, cp):
        """Zone 1 (cruise to standoff) -> damp -> Zone 2 (precision approach) -> settle."""
        end_pos = cp['position']
        quat = cp['quaternion']

        dx = end_pos[0] - start_pos[0]
        dy = end_pos[1] - start_pos[1]
        dz = end_pos[2] - start_pos[2]
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)

        # Only add a standoff waypoint if we are flying farther than STANDOFF_DIST_M + 5cm
        if dist > self.STANDOFF_DIST_M + 0.05:
            scale = (dist - self.STANDOFF_DIST_M) / dist
            standoff = [start_pos[0] + dx * scale, start_pos[1] + dy * scale, start_pos[2] + dz * scale]
            rospy.loginfo('[T2] Zone 1 cruise to standoff for CP %d (dist=%.2fm)', cp['checkpoint_id'], dist)
            self.__send_pose(standoff, quat)
            rospy.sleep(self.DAMP_PAUSE_SEC)

        rospy.loginfo('[T2] Zone 2 precision approach for CP %d', cp['checkpoint_id'])
        ok = self.__send_pose(end_pos, quat)
        if ok:
            settle = self.GOAL_SETTLE_SEC if cp['is_goal'] else self.SETTLE_PAUSE_SEC
            rospy.loginfo('[T2] Settling for %.2fs before check...', settle)
            rospy.sleep(settle)
        return ok

    def __run_user_flow(self, msg):
        try:
            if not self.__notify_mission_start():
                return

            # USER EDIT AREA
            # ***********************************************
            checkpoints, _ = self.__fetch_all_checkpoints()
            cur_pos = list(self.DEFAULT_START_POS)
            for cp in checkpoints:
                if rospy.is_shutdown():
                    break
                if self.__move_with_damping(cur_pos, cp):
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