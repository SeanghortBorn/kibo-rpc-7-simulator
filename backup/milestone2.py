#!/usr/bin/python3
# -*- coding:utf-8 -*-
import threading # added in milestone 2
import time # added in milestone 2
import json
import rospy
import actionlib
from platform_msgs.msg import UserLogic
from platform_msgs.srv import StopProcessingUserNode, StopProcessingUserNodeResponse
from geometry_msgs.msg import PoseStamped
from krpc_ib2_msgs.srv import MissionStart, MissionFinished, CheckPoints
from krpc_ib2_msgs.msg import CheckpointPassedAction, CheckpointPassedGoal
from ib2_msgs.msg import CtlCommandAction, CtlCommandGoal, CtlCommandResult, CtlStatusType

# Optional IF examples. Uncomment only what your program uses.
# from std_msgs.msg import Time
# from platform_msgs.msg import UserNodeStatus
# from sensor_msgs.msg import Image
# from ib2_msgs.msg import Navigation


class UserTemplate:

    def __init__(self):
        rospy.init_node('krpc_user')

        # Action client
        self.__command = actionlib.SimpleActionClient('/ctl/command', CtlCommandAction)
        self.__checkpoint_client = actionlib.SimpleActionClient('/event/checkpoint_passed', CheckpointPassedAction)

        # Service client
        self.__mission_start = rospy.ServiceProxy('/event/mission_start', MissionStart)
        self.__mission_finished = rospy.ServiceProxy('/event/mission_finished', MissionFinished)
        self.__checkpoints = rospy.ServiceProxy('/mission/get_checkpoints', CheckPoints)

        # Subscriber
        self.__subscriber_start = rospy.Subscriber('/ib2_user/start', UserLogic, self.__callback_start)  # DO NOT REMOVE THIS LINE

        # Optional subscriber examples.
        # /sensor_fusion/navigation provides the current Int-Ball2 pose, velocity and acceleration.
        # self.__subscriber_nav = rospy.Subscriber('/sensor_fusion/navigation', Navigation, self.__callback_nav)
        # /camera_main/image_raw provides the main camera image.
        # self.__subscriber_camera = rospy.Subscriber('/camera_main/image_raw', Image, self.__callback_camera_image)

        # Service server
        self.__stop_processing_server = rospy.Service('/ib2_user/stop', StopProcessingUserNode, self.__stop_processing) # DO NOT REMOVE THIS LINE

        self.__started = False
        self.__action_active = False
        self.__stop_event = threading.Event() # added in milestone 2, is a thread-safe flag: teh stop callback sets it, and the mission code check it.
        self.__mission_start_time = None # added in milestone 2, stores the time used for elspsed-time log
        rospy.set_param('/ib2_user/ready', True) # DO NOT REMOVE THIS LINE

    def __notify_mission_start(self):
        rospy.wait_for_service('/event/mission_start', timeout=10.0) # added in milestone 2, timeout=10.0 seconds, to avoid blocking forever if the service is not available
        res = self.__mission_start()
        rospy.loginfo('mission_start result: success=%s message=%s', res.success, res.message)
        return res.success

    def __notify_mission_finished(self):
        rospy.wait_for_service('/event/mission_finished', timeout=10.0) # added in milestone 2, timeout=10.0 seconds, to avoid blocking forever if the service is not available 
        res = self.__mission_finished()
        rospy.loginfo('mission_finished result: success=%s message=%s', res.success, res.message)
        return res.success

    # def __notify_checkpoint_passed(self, checkpoint_id):
    #     rospy.loginfo('notify checkpoint_id=%d passed', checkpoint_id)
    #     self.__checkpoint_client.wait_for_server()
    #     goal = CheckpointPassedGoal()
    #     goal.checkpoint_id = checkpoint_id
    #     self.__checkpoint_client.send_goal(goal)
    #     while not rospy.is_shutdown():
    #         if self.__checkpoint_client.wait_for_result(rospy.Duration(0.2)):
    #             result = self.__checkpoint_client.get_result()
    #             rospy.loginfo('checkpoint_passed result: %s', result)
    #             return result.success
    #     if rospy.is_shutdown():
    #         self.__checkpoint_client.cancel_goal()
    #         rospy.logwarn('checkpoint_passed action cancelled by node shutdown')
    #     return False

    def __notify_checkpoint_passed(self, checkpoint_id):
        if self.__stop_event.is_set() or rospy.is_shutdown():
            return False

        rospy.loginfo('notify checkpoint_id=%d passed', checkpoint_id)

        if not self.__checkpoint_client.wait_for_server(rospy.Duration(10.0)):
            rospy.logerr('checkpoint action server unavailable after 10 seconds')
            return False

        goal = CheckpointPassedGoal()
        goal.checkpoint_id = checkpoint_id
        self.__checkpoint_client.send_goal(goal)

        deadline = time.monotonic() + 15.0
        while not rospy.is_shutdown() and not self.__stop_event.is_set():
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                self.__checkpoint_client.cancel_goal()
                rospy.logerr('checkpoint %d evaluation timed out', checkpoint_id)
                return False

            if self.__checkpoint_client.wait_for_result(
                    rospy.Duration(min(0.2, remaining))):
                result = self.__checkpoint_client.get_result()
                if result is None:
                    rospy.logerr('checkpoint %d returned no result', checkpoint_id)
                    return False
                rospy.loginfo('checkpoint_passed result: %s', result)
                return result.success

        self.__checkpoint_client.cancel_goal()
        rospy.logwarn('checkpoint action cancelled because the node is stopping')
        return False
    
        '''This bounds the wait for the action server to 10 seconds and the evaluation to 15 seconds. The loop checks the stop flag, waits in short intervals, and cancels the goal if stopped or timed out. It returns False for failure so the route can retry.'''

    def __get_checkpoint_id(self, checkpoint):
        for key in ('checkpoint_id', 'checkpointid', 'id'):
            if key in checkpoint:
                return int(checkpoint[key])
        return None

    def __get_all_checkpoints(self):
        rospy.wait_for_service('/mission/get_checkpoints', timeout=10.0)
        res = self.__checkpoints()

        if not res.success:
            rospy.logerr('get_checkpoints failed: %s', res.message)
            return [], None

        payload = json.loads(res.message)
        raw_list = payload.get('checkpoints', [])
        goal_id = payload.get('goalpoint_id')

        if not isinstance(raw_list, list) or goal_id is None:
            rospy.logerr('Response is missing checkpoints or goalpoint_id')
            return [], None

        try:
            goal_id = int(goal_id)
        except (TypeError, ValueError):
            rospy.logerr('Invalid goalpoint_id: %s', goal_id)
            return [], None

        targets = []
        for cp in raw_list:
            if self.__stop_event.is_set() or rospy.is_shutdown():
                return [], None
            if not isinstance(cp, dict):
                continue

            try:
                cp_id = self.__get_checkpoint_id(cp)
            except (TypeError, ValueError):
                cp_id = None

            position = cp.get('position')
            if cp_id is None or not isinstance(position, list) or len(position) < 3:
                rospy.logwarn('Skipping checkpoint with invalid ID or position: %s', cp)
                continue

            quaternion = [0.0, 0.0, 0.0, 1.0]
            attitude = cp.get('attitude')
            if isinstance(attitude, dict):
                candidate = attitude.get('quaternion')
                if isinstance(candidate, list) and len(candidate) >= 4:
                    quaternion = candidate

            targets.append({
                'checkpoint_id': cp_id,
                'position': [float(position[0]), float(position[1]), float(position[2])],
                'quaternion': [
                    float(quaternion[0]), float(quaternion[1]),
                    float(quaternion[2]), float(quaternion[3])
                ],
            })

        if not targets:
            rospy.logerr('No usable checkpoints were returned')
            return [], None

        return targets, goal_id

    def __resolve_first_checkpoint_target(self):
        default_target = {
            'checkpoint_id': 1,
            'position': [0.0, 0.0, 0.0],
            'quaternion': [0.0, 0.0, 0.0, 1.0],
        }
        rospy.wait_for_service('/mission/get_checkpoints', timeout=10.0) # added in milestone 2, timeout=10.0 seconds, to avoid blocking forever if the service is not available
        res = self.__checkpoints()
        rospy.loginfo('get_checkpoints result: success=%s message=%s', res.success, res.message)
        if not res.success:
            return default_target

        try:
            payload = json.loads(res.message)
            checkpoints = payload.get('checkpoints', payload.get('Checkpoints', []))
            checkpoints = [cp for cp in checkpoints if isinstance(cp, dict) and self.__get_checkpoint_id(cp) is not None]
            if not checkpoints:
                rospy.logwarn('No checkpoints found in payload')
                return default_target

            checkpoint = min(checkpoints, key=self.__get_checkpoint_id)
            position = checkpoint.get('position', default_target['position'])

            if not (isinstance(position, list) and len(position) >= 3):
                rospy.logwarn('Invalid checkpoint position format')
                return default_target

            quaternion = default_target['quaternion']
            attitude = checkpoint.get('attitude')
            if isinstance(attitude, dict):
                attitude_quaternion = attitude.get('quaternion')
                if isinstance(attitude_quaternion, list) and len(attitude_quaternion) >= 4:
                    quaternion = attitude_quaternion

            return {
                'checkpoint_id': self.__get_checkpoint_id(checkpoint),
                'position': [float(position[0]), float(position[1]), float(position[2])],
                'quaternion': [float(quaternion[0]), float(quaternion[1]), float(quaternion[2]), float(quaternion[3])],
            }
        except Exception as e:
            rospy.logwarn('Failed to parse checkpoints payload: %s', e)

        return default_target

    # def __move_to_checkpoint(self, checkpoint_target):
    #     position = checkpoint_target['position']
    #     quaternion = checkpoint_target['quaternion']
    #     rospy.loginfo(
    #         'moving to checkpoint_id=%d: x=%.3f y=%.3f z=%.3f qx=%.4f qy=%.4f qz=%.4f qw=%.4f',
    #         checkpoint_target['checkpoint_id'],
    #         position[0], position[1], position[2],
    #         quaternion[0], quaternion[1], quaternion[2], quaternion[3]
    #     )

    #     target = PoseStamped()
    #     target.pose.position.x = position[0]
    #     target.pose.position.y = position[1]
    #     target.pose.position.z = position[2]
    #     target.pose.orientation.x = quaternion[0]
    #     target.pose.orientation.y = quaternion[1]
    #     target.pose.orientation.z = quaternion[2]
    #     target.pose.orientation.w = quaternion[3]

    #     command_type = CtlStatusType(type=CtlStatusType.MOVE_TO_ABSOLUTE_TARGET)
    #     goal = CtlCommandGoal(target=target, type=command_type)
    #     self.__action_active = True
    #     try:
    #         self.__command.send_goal(goal)
    #         while not rospy.is_shutdown():
    #             if self.__command.wait_for_result(rospy.Duration(0.2)):
    #                 result = self.__command.get_result()
    #                 rospy.loginfo('move command result: %s', result)
    #                 return result.type == CtlCommandResult.TERMINATE_SUCCESS
    #         if rospy.is_shutdown():
    #             self.__command.cancel_goal()
    #             rospy.logwarn('move command cancelled by node shutdown')
    #         return False
    #     finally:
    #         self.__action_active = False

    def __move_to_checkpoint(self, checkpoint_target):
        if self.__stop_event.is_set() or rospy.is_shutdown():
            return False

        if not self.__command.wait_for_server(rospy.Duration(10.0)):
            rospy.logerr('movement action server unavailable after 10 seconds')
            return False

        position = checkpoint_target['position']
        quaternion = checkpoint_target['quaternion']
        rospy.loginfo(
            'moving to checkpoint_id=%d: x=%.3f y=%.3f z=%.3f qx=%.4f qy=%.4f qz=%.4f qw=%.4f',
            checkpoint_target['checkpoint_id'],
            position[0], position[1], position[2],
            quaternion[0], quaternion[1], quaternion[2], quaternion[3]
        )

        target = PoseStamped()
        target.header.frame_id = 'iss_body'
        target.header.stamp = rospy.Time.now()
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
            deadline = time.monotonic() + 45.0

            while not rospy.is_shutdown() and not self.__stop_event.is_set():
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    self.__command.cancel_goal()
                    rospy.logerr(
                        'movement to checkpoint %d timed out after 45 seconds',
                        checkpoint_target['checkpoint_id'])
                    return False

                if self.__command.wait_for_result(
                        rospy.Duration(min(0.2, remaining))):
                    result = self.__command.get_result()
                    if result is None:
                        rospy.logerr(
                            'movement to checkpoint %d returned no result',
                            checkpoint_target['checkpoint_id'])
                        return False
                    rospy.loginfo('move command result: %s', result)
                    return result.type == CtlCommandResult.TERMINATE_SUCCESS

            self.__command.cancel_goal()
            rospy.logwarn('move command cancelled because the node is stopping')
            return False
        finally:
            self.__action_active = False

    # def __run_user_flow(self, msg):
    #     try:
    #         if not self.__notify_mission_start():
    #             return

    #         # USER EDIT AREA: define route planning and game-specific flow here.
    #         # ***********************************************
    #         checkpoint_target = self.__resolve_first_checkpoint_target()
    #         if not self.__move_to_checkpoint(checkpoint_target):
    #             return
    #         if not self.__notify_checkpoint_passed(checkpoint_target['checkpoint_id']):
    #             return
    #         # ***********************************************

    #         if not rospy.is_shutdown():
    #             self.__notify_mission_finished()
    #     except Exception as exc:
    #         rospy.logerr('user flow failed: %s', exc)

    def __run_user_flow(self, msg):
        try:
            if self.__stop_event.is_set() or rospy.is_shutdown():
                return

            if not self.__command.wait_for_server(rospy.Duration(10.0)):
                rospy.logerr('movement action server unavailable after 10 seconds')
                return

            if not self.__notify_mission_start():
                return
            self.__mission_start_time = rospy.Time.now()

            all_targets, goal_id = self.__get_all_checkpoints()
            if not all_targets or goal_id is None:
                rospy.logerr('No usable checkpoints or goal ID returned; aborting mission')
                return

            regular_targets = [
                cp for cp in all_targets if cp['checkpoint_id'] != goal_id
            ]
            goal_targets = [
                cp for cp in all_targets if cp['checkpoint_id'] == goal_id
            ]
            if len(goal_targets) != 1:
                rospy.logerr('Expected exactly one goal checkpoint, found %d',
                            len(goal_targets))
                return

            route = sorted(
                regular_targets, key=lambda cp: cp['checkpoint_id']
            ) + goal_targets
            rospy.loginfo('Planned route IDs: %s',
                        [cp['checkpoint_id'] for cp in route])

            for cp in route:
                if rospy.is_shutdown() or self.__stop_event.is_set():
                    return

                passed = False
                for attempt in range(1, 4):
                    if rospy.is_shutdown() or self.__stop_event.is_set():
                        return

                    moved = self.__move_to_checkpoint(cp)
                    if moved:
                        passed = self.__notify_checkpoint_passed(cp['checkpoint_id'])
                    else:
                        rospy.logwarn('Move to CP %d failed on attempt %d',
                                    cp['checkpoint_id'], attempt)

                    elapsed = (
                        rospy.Time.now() - self.__mission_start_time
                    ).to_sec()
                    rospy.loginfo(
                        'CP %d attempt %d/3 passed=%s elapsed=%.1fs',
                        cp['checkpoint_id'], attempt, passed, elapsed)

                    if passed:
                        break

                if not passed:
                    rospy.logerr(
                        'CP %d failed after 3 attempts; mission will not be finished',
                        cp['checkpoint_id'])
                    return

            if not rospy.is_shutdown() and not self.__stop_event.is_set():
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

    # Optional subscriber callback examples.
    # def __callback_nav(self, data):
    #     position = data.pose.pose.position
    #     orientation = data.pose.pose.orientation
    #     rospy.loginfo('current pose: x=%.3f y=%.3f z=%.3f qx=%.4f qy=%.4f qz=%.4f qw=%.4f',
    #                   position.x, position.y, position.z,
    #                   orientation.x, orientation.y, orientation.z, orientation.w)
    #
    # def __callback_camera_image(self, data):
    #     rospy.loginfo('camera image: width=%d height=%d encoding=%s',
    #                   data.width, data.height, data.encoding)

    def __stop_processing(self, request):
        # try:
        #     if self.__action_active:
        #         self.__command.cancel_goal()
        #     rospy.loginfo('finish processing')
        #     return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.SUCCESS)
        try:
            self.__stop_event.set()
            self.__command.cancel_goal()
            self.__checkpoint_client.cancel_goal()
            rospy.loginfo('finish processing')
            return StopProcessingUserNodeResponse(
                result=StopProcessingUserNodeResponse.SUCCESS)
        except Exception as exc:
            rospy.logerr('stop processing failed: %s', exc)
            return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.ERROR)

    def run(self):
        rospy.spin()


if __name__ == '__main__':
    UserTemplate().run()
