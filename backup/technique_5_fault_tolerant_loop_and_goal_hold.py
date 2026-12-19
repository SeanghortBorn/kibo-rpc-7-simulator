#!/usr/bin/python3
# -*- coding:utf-8 -*-

# ==============================================================
# Techniques 5: Fault-Tolerant Loop & Goal Hold
# Tracks completed IDs, retries failed checkpoints up to MAX_RETRIES, never crashes the whole mission on one miss, and holds at the goal before finishing.
# ==============================================================

import json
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
    TECHNIQUE 5: Fault-Tolerant Loop, Bounded Retries & Goal Hold
    Built directly on the default user_template.py.

    What changed from default:
      - Tracks completed checkpoint IDs in a set so none are duplicated.
      - Uses bounded retries (MAX_RETRIES = 2) instead of aborting the whole
        mission when one checkpoint fails.
      - Holds at the final goal checkpoint (GOAL_HOLD_SEC = 1.5) before
        calling /event/mission_finished so the goal margin is cleanly satisfied.
    """

    MAX_RETRIES = 2
    GOAL_HOLD_SEC = 1.50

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
                res = self.__checkpoint_client.get_result()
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
                    quat = [float(x) for x in att['quaternion'][:4]]
                if cp_id is not None and isinstance(pos, list) and len(pos) >= 3:
                    parsed.append({
                        'checkpoint_id': cp_id,
                        'position': [float(pos[0]), float(pos[1]), float(pos[2])],
                        'quaternion': quat,
                        'is_goal': (goalpoint_id is not None and cp_id == goalpoint_id),
                    })
            return parsed, goalpoint_id
        except Exception:
            return [], None

    def __move_to_checkpoint(self, cp):
        pos = cp['position']
        quat = cp['quaternion']
        target = PoseStamped()
        target.pose.position.x = pos[0]
        target.pose.position.y = pos[1]
        target.pose.position.z = pos[2]
        target.pose.orientation.x = quat[0]
        target.pose.orientation.y = quat[1]
        target.pose.orientation.z = quat[2]
        target.pose.orientation.w = quat[3]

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
            checkpoints, _ = self.__fetch_all_checkpoints()
            completed_ids = set()

            for cp in checkpoints:
                cp_id = cp['checkpoint_id']
                if cp_id in completed_ids or rospy.is_shutdown():
                    continue

                passed = False
                for attempt in range(1, self.MAX_RETRIES + 1):
                    if rospy.is_shutdown():
                        break
                    rospy.loginfo('[T5] CP %d attempt %d/%d', cp_id, attempt, self.MAX_RETRIES)
                    if self.__move_to_checkpoint(cp):
                        if cp['is_goal']:
                            rospy.sleep(self.GOAL_HOLD_SEC)
                        if self.__notify_checkpoint_passed(cp_id):
                            completed_ids.add(cp_id)
                            passed = True
                            break
                    rospy.logwarn('[T5] CP %d attempt %d did not pass, retrying...', cp_id, attempt)

                if not passed:
                    rospy.logwarn('[T5] Skipping CP %d after %d attempts to protect mission.', cp_id, self.MAX_RETRIES)

            rospy.loginfo('[T5] Completed %d/%d checkpoints.', len(completed_ids), len(checkpoints))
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