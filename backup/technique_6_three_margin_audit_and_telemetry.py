#!/usr/bin/python3
# -*- coding:utf-8 -*-

# ==============================================================
# Techniques 6: Three-Margin Audit & Telemetry
# Subscribes to /sensor_fusion/navigation and logs exact position error (m) and attitude error (deg) before reporting each checkpoint.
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
    TECHNIQUE 6: Three-Margin Audit & Live Navigation Telemetry
    Built directly on the default user_template.py.

    What changed from default:
      - Uncommented and enabled /sensor_fusion/navigation subscriber to read
        Int-Ball2's live position and quaternion.
      - Before calling /event/checkpoint_passed, logs target vs actual pose,
        position error (meters), and orientation error (degrees) so students
        can diagnose EXACTLY why a checkpoint earned Lv1/Lv2/Lv3 or failed.
    """

    def __init__(self):
        rospy.init_node('krpc_user')

        self.__command = actionlib.SimpleActionClient('/ctl/command', CtlCommandAction)
        self.__checkpoint_client = actionlib.SimpleActionClient('/event/checkpoint_passed', CheckpointPassedAction)

        self.__mission_start = rospy.ServiceProxy('/event/mission_start', MissionStart)
        self.__mission_finished = rospy.ServiceProxy('/event/mission_finished', MissionFinished)
        self.__checkpoints = rospy.ServiceProxy('/mission/get_checkpoints', CheckPoints)

        self.__subscriber_start = rospy.Subscriber('/ib2_user/start', UserLogic, self.__callback_start)
        self.__subscriber_nav = rospy.Subscriber('/sensor_fusion/navigation', Navigation, self.__callback_nav)
        self.__stop_processing_server = rospy.Service('/ib2_user/stop', StopProcessingUserNode, self.__stop_processing)

        self.__started = False
        self.__action_active = False
        self.__current_pos = None
        self.__current_quat = None
        rospy.set_param('/ib2_user/ready', True)

    def __callback_nav(self, data):
        p = data.pose.pose.position
        o = data.pose.pose.orientation
        self.__current_pos = [float(p.x), float(p.y), float(p.z)]
        self.__current_quat = [float(o.x), float(o.y), float(o.z), float(o.w)]

    def __dist_3d(self, a, b):
        return math.sqrt((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2 + (b[2] - a[2]) ** 2)

    def __quat_angle_diff_deg(self, q1, q2):
        def norm(q):
            n = math.sqrt(sum(v * v for v in q))
            return [v / n for v in q] if n > 1e-8 else [0.0, 0.0, 0.0, 1.0]
        a, b = norm(q1), norm(q2)
        dot = min(1.0, max(-1.0, abs(sum(x * y for x, y in zip(a, b)))))
        return math.degrees(2.0 * math.acos(dot))

    def __audit_margins(self, cp):
        if self.__current_pos is None or self.__current_quat is None:
            rospy.logwarn('[T6 AUDIT] CP %d: waiting for /sensor_fusion/navigation data', cp['checkpoint_id'])
            return
        pos_err = self.__dist_3d(self.__current_pos, cp['position'])
        ang_err = self.__quat_angle_diff_deg(self.__current_quat, cp['quaternion'])
        rospy.loginfo(
            '[T6 AUDIT] CP %d | pos_err=%.4fm | att_err=%.2fdeg | actual=[%.3f, %.3f, %.3f]',
            cp['checkpoint_id'], pos_err, ang_err,
            self.__current_pos[0], self.__current_pos[1], self.__current_pos[2]
        )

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
                rospy.loginfo('[T6 RESULT] CP %d -> %s', checkpoint_id, res.message)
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

    def __move_to_checkpoint(self, cp):
        pos, quat = cp['position'], cp['quaternion']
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
            for cp in self.__fetch_all_checkpoints():
                if rospy.is_shutdown():
                    break
                if self.__move_to_checkpoint(cp):
                    self.__audit_margins(cp)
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