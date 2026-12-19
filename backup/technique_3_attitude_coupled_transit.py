#!/usr/bin/python3
# -*- coding:utf-8 -*-

# ==============================================================
# Techniques 3: Attitude-Coupled Transit
# Int-Ball2 has no motorized camera gimbal. Normalizing and sending the target quaternion inside MOVE_TO_ABSOLUTE_TARGET turns the robot while flying.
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
    TECHNIQUE 3: Attitude-Coupled Transit (Rotate Camera/Body While Flying)
    Built directly on the default user_template.py.

    Key Insight for Students:
      - Int-Ball2 has NO separate pan/tilt camera gimbal.
      - The camera is fixed to Int-Ball2's body, so "aiming the camera"
        means rotating the entire robot using a normalized quaternion [qx, qy, qz, qw].
      - By sending the target quaternion right inside the MOVE_TO_ABSOLUTE_TARGET
        command, Int-Ball2 turns while flying instead of waiting after arrival.
    """

    SETTLE_AFTER_TURN_SEC = 0.70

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

    def __normalize_quat(self, q):
        """Prevent TERMINATE_INVALID_CMD (code 4) caused by unnormalized quaternions."""
        norm = math.sqrt(q[0] ** 2 + q[1] ** 2 + q[2] ** 2 + q[3] ** 2)
        if norm < 1e-8:
            rospy.logwarn('[T3] Zero quaternion detected! Falling back to identity [0,0,0,1].')
            return [0.0, 0.0, 0.0, 1.0]
        return [float(v) / norm for v in q]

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
                    quat = self.__normalize_quat([float(x) for x in att['quaternion'][:4]])
                if cp_id is not None and isinstance(pos, list) and len(pos) >= 3:
                    parsed.append({
                        'checkpoint_id': cp_id,
                        'position': [float(pos[0]), float(pos[1]), float(pos[2])],
                        'quaternion': quat,
                    })
            return parsed
        except Exception as e:
            rospy.logwarn('Parse error: %s', e)
            return []

    def __move_with_attitude(self, cp):
        pos = cp['position']
        quat = self.__normalize_quat(cp['quaternion'])

        target = PoseStamped()
        target.pose.position.x = pos[0]
        target.pose.position.y = pos[1]
        target.pose.position.z = pos[2]
        # Sending target orientation simultaneously with position rotates body/camera in transit
        target.pose.orientation.x = quat[0]
        target.pose.orientation.y = quat[1]
        target.pose.orientation.z = quat[2]
        target.pose.orientation.w = quat[3]

        rospy.loginfo('[T3] Flying & rotating simultaneously to CP %d (q=[%.3f, %.3f, %.3f, %.3f])',
                      cp['checkpoint_id'], quat[0], quat[1], quat[2], quat[3])

        goal = CtlCommandGoal(target=target, type=CtlStatusType(type=CtlStatusType.MOVE_TO_ABSOLUTE_TARGET))
        self.__action_active = True
        try:
            self.__command.send_goal(goal)
            while not rospy.is_shutdown():
                if self.__command.wait_for_result(rospy.Duration(0.2)):
                    ok = self.__command.get_result().type == CtlCommandResult.TERMINATE_SUCCESS
                    if ok:
                        rospy.sleep(self.SETTLE_AFTER_TURN_SEC)
                    return ok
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
            for cp in self.__fetch_all_checkpoints():
                if rospy.is_shutdown():
                    break
                if self.__move_with_attitude(cp):
                    self.__notify_checkpoint_passed(cp['checkpoint_id'])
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