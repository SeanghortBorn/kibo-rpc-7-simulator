#!/usr/bin/python3
# -*- coding:utf-8 -*-
import math
import json
import rospy
import actionlib
from platform_msgs.msg import UserLogic
from platform_msgs.srv import StopProcessingUserNode, StopProcessingUserNodeResponse
from geometry_msgs.msg import PoseStamped
from krpc_ib2_msgs.srv import MissionStart, MissionFinished, CheckPoints
from krpc_ib2_msgs.msg import CheckpointPassedAction, CheckpointPassedGoal
from ib2_msgs.msg import CtlCommandAction, CtlCommandGoal, CtlCommandResult, CtlStatusType, Navigation


class UserTemplate:

    DEFAULT_GOALPOINT_ID = 12
    STANDOFF_DIST = 0.25 # meters before target to damp momentum and avoid overshoot
    ATTITUDE_WEIGHT = 0.15 # weight for quaternion rotation angle (radians) in route cost
    SETTLE_SEC = 0.6 # settle pause inside scoring bands before notifying pass
    GOAL_HOLD_SEC = 1.0 # hold at goal before mission_finished so roll/margin stay valid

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

        # Initial Pose state
        self.__current_pose = {
            "position": [0.0, 0.0, 0.0],
            "quaternion": [0.0, 0.0, 0.0, 1.0]
        }
        self.__goalpoint_id = self.DEFAULT_GOALPOINT_ID

        # Optional subscriber for live pose updates
        self.__subscriber_nav = rospy.Subscriber('/sensor_fusion/navigation', Navigation, self.__callback_nav)

        # Service server
        self.__stop_processing_server = rospy.Service('/ib2_user/stop', StopProcessingUserNode, self.__stop_processing) # DO NOT REMOVE THIS LINE

        self.__started = False
        self.__action_active = False
        rospy.set_param('/ib2_user/ready', True) # DO NOT REMOVE THIS LINE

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

    def __fetch_all_checkpoints(self):
        rospy.wait_for_service('/mission/get_checkpoints')
        res = self.__checkpoints()
        rospy.loginfo('get checkpoints result: success=%s message=%s', res.success, res.message)
        if not res.success:
            return []

        try:
            payload = json.loads(res.message)
        except Exception as exc:
            rospy.logwarn('Failed to parse checkpoints JSON: %s', exc)
            return []

        if 'goalpoint_id' in payload and payload['goalpoint_id'] is not None:
            self.__goalpoint_id = int(payload['goalpoint_id'])

        raw_list = payload.get('checkpoints', payload.get('Checkpoints', []))
        checkpoints = []
        for cp in raw_list:
            if not isinstance(cp, dict):
                continue
            cp_id = self.__get_checkpoint_id(cp)
            pos = cp.get('position')
            if cp_id is None or not (isinstance(pos, list) and len(pos) >= 3):
                continue

            quat = [0.0, 0.0, 0.0, 1.0]
            att = cp.get('attitude')
            if isinstance(att, dict) and isinstance(att.get('quaternion'), list) and len(att['quaternion']) >= 4:
                quat = att['quaternion']

            checkpoints.append({
                'checkpoint_id': cp_id,
                'position': [float(pos[0]), float(pos[1]), float(pos[2])],
                'quaternion': [float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])],
            })

        rospy.loginfo('loaded %d valid checkpoints (goalpoint_id=%d)', len(checkpoints), self.__goalpoint_id)
        return checkpoints

    def __edge_cost(self, pose_a, pose_b):
        pa = pose_a['position']
        pb = pose_b['position']
        dist = math.sqrt((pb[0] - pa[0])**2 + (pb[1] - pa[1])**2 + (pb[2] - pa[2])**2)

        qa = pose_a['quaternion']
        qb = pose_b['quaternion']
        dot = abs(qa[0] * qb[0] + qa[1] * qb[1] + qa[2] * qb[2] + qa[3] * qb[3])
        dot = min(1.0, max(0.0, dot))
        d_theta = 2.0 * math.acos(dot)

        return dist + self.ATTITUDE_WEIGHT * d_theta

    def __plan_optimal_route(self, checkpoints, start_pose, goal_id):
        if not checkpoints:
            return []

        non_goal = [cp for cp in checkpoints if cp['checkpoint_id'] != goal_id]
        goal_points = [cp for cp in checkpoints if cp['checkpoint_id'] == goal_id]
        n = len(non_goal)

        if n == 0:
            return goal_points

        full_mask = (1 << n) - 1
        inf = float('inf')
        dp = [[inf] * n for _ in range(1 << n)]
        parent = [[-1] * n for _ in range(1 << n)]

        for i in range(n):
            mask = 1 << i
            dp[mask][i] = self.__edge_cost(start_pose, non_goal[i])

        for mask in range(1, full_mask + 1):
            for u in range(n):
                if not (mask & (1 << u)) or dp[mask][u] == inf:
                    continue
                for v in range(n):
                    if mask & (1 << v):
                        continue
                    nxt_mask = mask | (1 << v)
                    nxt_cost = dp[mask][u] + self.__edge_cost(non_goal[u], non_goal[v])
                    if nxt_cost < dp[nxt_mask][v]:
                        dp[nxt_mask][v] = nxt_cost
                        parent[nxt_mask][v] = u

        last_idx = min(range(n), key=lambda u: dp[full_mask][u])

        order_indices = []
        cur_mask = full_mask
        cur = last_idx
        while cur != -1:
            order_indices.append(cur)
            prev = parent[cur_mask][cur]
            cur_mask ^= (1 << cur)
            cur = prev
        order_indices.reverse()

        ordered_route = [non_goal[idx] for idx in order_indices] + goal_points
        return ordered_route

    def __build_standoff_pose(self, current_pos, target_cp, standoff_dist):
        tx, ty, tz = target_cp['position']
        dx = tx - current_pos[0]
        dy = ty - current_pos[1]
        dz = tz - current_pos[2]
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)

        if dist <= standoff_dist + 1e-6:
            return None

        ratio = (dist - standoff_dist) / dist
        return {
            'checkpoint_id': target_cp['checkpoint_id'],
            'position': [
                current_pos[0] + dx * ratio,
                current_pos[1] + dy * ratio,
                current_pos[2] + dz * ratio,
            ],
            'quaternion': target_cp['quaternion'],
        }

    def __visit_checkpoint_with_recovery(self, cp):
        cp_id = cp['checkpoint_id']
        is_goal = (cp_id == self.__goalpoint_id)
        standoff = self.__build_standoff_pose(self.__current_pose['position'], cp, self.STANDOFF_DIST)
        if standoff is not None:
            rospy.loginfo('approaching standoff point before checkpoint_id=%d', cp_id)
            if not self.__move_to_checkpoint(standoff):
                rospy.logwarn('standoff move before checkpoint_id=%d did not terminate cleanly; continuing to target', cp_id)

        settle_time = max(self.SETTLE_SEC, self.GOAL_HOLD_SEC) if is_goal else self.SETTLE_SEC

        if self.__move_to_checkpoint(cp):
            rospy.sleep(settle_time)
            passed = self.__notify_checkpoint_passed(cp_id)
            if is_goal and passed:
                rospy.sleep(self.GOAL_HOLD_SEC)
            rospy.loginfo('checkpoint_id=%d passed=%s', cp_id, passed)
            return passed

        rospy.logwarn('move to checkpoint_id=%d failed; retrying once', cp_id)
        if self.__move_to_checkpoint(cp):
            rospy.sleep(settle_time)
            passed = self.__notify_checkpoint_passed(cp_id)
            if is_goal and passed:
                rospy.sleep(self.GOAL_HOLD_SEC)
            rospy.loginfo('checkpoint_id=%d retry passed=%s', cp_id, passed)
            return passed

        rospy.logwarn('skipping checkpoint_id=%d after retry failure; continuing route', cp_id)
        return False

    def __move_to_checkpoint(self, checkpoint_target):
        position = checkpoint_target['position']
        quaternion = checkpoint_target['quaternion']
        rospy.loginfo(
            'moving to checkpoint_id=%d: x=%.3f y=%.3f z=%.3f qx=%.4f qy=%.4f qz=%.4f qw=%.4f',
            checkpoint_target['checkpoint_id'],
            position[0], position[1], position[2],
            quaternion[0], quaternion[1], quaternion[2], quaternion[3]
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
                    rospy.loginfo('move command result: %s', result)
                    return result.type == CtlCommandResult.TERMINATE_SUCCESS
            if rospy.is_shutdown():
                self.__command.cancel_goal()
                rospy.logwarn('move command cancelled by node shutdown')
            return False
        finally:
            self.__action_active = False

    def __run_user_flow(self, msg):
        try:
            if not self.__notify_mission_start():
                return

            # USER EDIT AREA: define route planning and game-specific flow here.
            # ***********************************************
            checkpoints = self.__fetch_all_checkpoints()
            start_pose = {
                'position': list(self.__current_pose['position']),
                'quaternion': list(self.__current_pose['quaternion']),
            }

            route = self.__plan_optimal_route(checkpoints, start_pose, self.__goalpoint_id)
            rospy.loginfo('planned route order: %s', [cp['checkpoint_id'] for cp in route])

            completed_ids = []
            for cp in route:
                if rospy.is_shutdown():
                    break
                if self.__visit_checkpoint_with_recovery(cp):
                    completed_ids.append(cp['checkpoint_id'])

                rospy.loginfo('completed checkpoints (%d/%d): %s', len(completed_ids), len(route), completed_ids)
            # ***********************************************

            if not rospy.is_shutdown():
                rospy.sleep(0.5)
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

    def __callback_nav(self, data):
        p = data.pose.pose.position
        q = data.pose.pose.orientation
        self.__current_pose = {
            'position': [float(p.x), float(p.y), float(p.z)],
            'quaternion': [float(q.x), float(q.y), float(q.z), float(q.w)],
        }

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