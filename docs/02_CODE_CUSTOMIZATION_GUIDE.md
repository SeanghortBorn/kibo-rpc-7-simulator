# 02. Beginner's Line-by-Line Learning & Safe Customization Guide

This guide is designed for **beginners to ROS and Kibo-RPC**. It explains:
1. Exactly **which files you may and may not edit** so you never break the simulator or your Web Simulator submission.
2. Every single line and method of `users/catkin_ws/src/krpc_user/scripts/user_template.py` — **why it is there, what it does, and how to customize it safely**.
3. How the surrounding package files (`krpc_user.launch`, `CMakeLists.txt`, `package.xml`, and `user_template_node.cpp`) work.

---

## 1. Safe Customization Boundaries

Your entire development workspace lives inside:
```text
users/catkin_ws/src/krpc_user/
├── CMakeLists.txt              # Build & install rules (edit carefully only if adding files/deps)
├── package.xml                 # Package metadata & dependencies (do NOT change <name>)
├── launch/
│   └── krpc_user.launch        # Launch file (do NOT rename; edit args only if switching to C++)
├── scripts/
│   └── user_template.py        # ★ PRIMARY PYTHON FILE TO EDIT
└── src/
    └── user_template_node.cpp  # Optional C++14 template
```

### What You MUST NOT Do
1. **Do NOT edit** `users/catkin_ws/src/krpc_api_server/` or `users/catkin_ws/src/krpc_ib2_msgs/`. The Web Simulator replaces or validates against the official versions.
2. **Do NOT rename** the `krpc_user` package or `krpc_user.launch`. `boot-ib2.sh` specifically executes:
   ```bash
   roslaunch krpc_user krpc_user.launch ...
   ```
3. **Do NOT delete or disable** the three mandatory platform interfaces in your node:
   - Subscriber: `/ib2_user/start`
   - Service Server: `/ib2_user/stop`
   - ROS Parameter: `rospy.set_param('/ib2_user/ready', True)`
4. **Do NOT change** the node name from `'krpc_user'` in `rospy.init_node('krpc_user')` — `run.sh` explicitly checks `rosnode info /krpc_user` to confirm start delivery and extracts logs tagged `/krpc_user`!

---

## 2. Line-by-Line Walkthrough of `user_template.py`

Let's examine every section of `users/catkin_ws/src/krpc_user/scripts/user_template.py` from line 1 to line 219.

### 2.1 Shebang, Encoding & Imports (Lines 1–18)

```python
1: #!/usr/bin/python3
2: # -*- coding:utf-8 -*-
3: import json
4: import rospy
5: import actionlib
6: from platform_msgs.msg import UserLogic
7: from platform_msgs.srv import StopProcessingUserNode, StopProcessingUserNodeResponse
8: from geometry_msgs.msg import PoseStamped
9: from krpc_ib2_msgs.srv import MissionStart, MissionFinished, CheckPoints
10: from krpc_ib2_msgs.msg import CheckpointPassedAction, CheckpointPassedGoal
11: from ib2_msgs.msg import CtlCommandAction, CtlCommandGoal, CtlCommandResult, CtlStatusType
12:
13: # Optional IF examples. Uncomment only what your program uses.
14: # from std_msgs.msg import Time
15: # from platform_msgs.msg import UserNodeStatus
16: # from sensor_msgs.msg import Image
17: # from ib2_msgs.msg import Navigation
```

| Lines | Why It's There | How to Customize |
|---|---|---|
| `1` | **Shebang**: Tells Linux/ROS to run this script with **Python 3** (required because ROS Melodic defaults to Python 2 otherwise). Keep executable permission (`chmod +x`). | Never remove or change to `python`. |
| `3–5` | Standard Python `json` (for parsing checkpoint payloads), `rospy` (ROS Python client), and `actionlib` (for long-running ROS Actions). | Add `math`, `threading`, `numpy as np`, `cv2`, etc. as needed. |
| `6–7` | Message/service types for the mandatory `/ib2_user/start` and `/ib2_user/stop` platform lifecycle interfaces. | Keep as-is. |
| `8` | `PoseStamped`: Standard ROS message holding a 3D `position (x, y, z)` and 3D `orientation` quaternion `(x, y, z, w)`. | Keep as-is. |
| `9–10` | Kibo-RPC mission services (`MissionStart`, `MissionFinished`, `CheckPoints`) and checkpoint action (`CheckpointPassedAction`, `CheckpointPassedGoal`). | Keep as-is. |
| `11` | Int-Ball2 controller action types: `CtlCommandAction`, `CtlCommandGoal`, `CtlCommandResult`, and `CtlStatusType`. | Keep as-is. |
| `13–17` | Commented-out optional imports. | **Uncomment `Navigation`** (for live pose/velocity), **`Image` & `CameraInfo`** (for camera/ArUco), or add `WrenchStamped` (for advanced force/torque control) and `CtlStatus` (for controller state). |

---

### 2.2 Class Constructor `__init__` (Lines 20–49)

```python
20: class UserTemplate:
21:
22:     def __init__(self):
23:         rospy.init_node('krpc_user')
24:
25:         # Action client
26:         self.__command = actionlib.SimpleActionClient('/ctl/command', CtlCommandAction)
27:         self.__checkpoint_client = actionlib.SimpleActionClient('/event/checkpoint_passed', CheckpointPassedAction)
28:
29:         # Service client
30:         self.__mission_start = rospy.ServiceProxy('/event/mission_start', MissionStart)
31:         self.__mission_finished = rospy.ServiceProxy('/event/mission_finished', MissionFinished)
32:         self.__checkpoints = rospy.ServiceProxy('/mission/get_checkpoints', CheckPoints)
33:
34:         # Subscriber
35:         self.__subscriber_start = rospy.Subscriber('/ib2_user/start', UserLogic, self.__callback_start)  # DO NOT REMOVE THIS LINE
36:
37:         # Optional subscriber examples.
38:         # /sensor_fusion/navigation provides the current Int-Ball2 pose, velocity and acceleration.
39:         # self.__subscriber_nav = rospy.Subscriber('/sensor_fusion/navigation', Navigation, self.__callback_nav)
40:         # /camera_main/image_raw provides the main camera image.
41:         # self.__subscriber_camera = rospy.Subscriber('/camera_main/image_raw', Image, self.__callback_camera_image)
42:
43:         # Service server
44:         self.__stop_processing_server = rospy.Service('/ib2_user/stop', StopProcessingUserNode, self.__stop_processing) # DO NOT REMOVE THIS LINE
45:
46:         self.__started = False
47:         self.__action_active = False
48:         rospy.set_param('/ib2_user/ready', True) # DO NOT REMOVE THIS LINE
```

- **Line 23 (`rospy.init_node('krpc_user')`)**: Registers this process with the ROS Master (`http://krpc:11311`) under the name `/krpc_user`. Must be called before any other `rospy` API.
- **Lines 26–27 (Action Clients)**:
  - `self.__command`: Sends movement goals (fly to `(x, y, z, qx, qy, qz, qw)`) to Int-Ball2's flight controller (`/ctl/command`).
  - `self.__checkpoint_client`: Asks the API server/Judge to evaluate whether Int-Ball2 is holding inside a checkpoint (`/event/checkpoint_passed`).
- **Lines 30–32 (Service Clients)**:
  - `ServiceProxy` creates lightweight synchronous RPC handles for starting the mission, ending the mission, and fetching the checkpoint list.
- **Line 35 (`Subscriber('/ib2_user/start', ...)`) — MANDATORY**:
  - Listens for the simulator's "Go!" signal. When received, ROS automatically invokes `self.__callback_start(msg)`.
- **Lines 39 & 41 (Optional Subscribers)**:
  - Uncomment line 39 to receive real-time position, orientation, linear velocity, and angular velocity on `/sensor_fusion/navigation`.
  - Uncomment line 41 to receive raw camera frames on `/camera_main/image_raw`.
- **Line 44 (`Service('/ib2_user/stop', ...)`) — MANDATORY**:
  - Advertises a ROS Service that the simulator (or real hardware ground station) calls to safely halt your program.
- **Lines 46–47 (State Flags)**:
  - `self.__started`: Prevents running the mission twice if `/ib2_user/start` is received more than once.
  - `self.__action_active`: Tracks whether a `/ctl/command` movement is currently in progress so `__stop_processing` knows whether to cancel it.
- **Line 48 (`rospy.set_param('/ib2_user/ready', True)`) — MANDATORY & MUST BE LAST**:
  - Tells `run.sh` that all subscribers, services, and variables are initialized and ready to receive `/ib2_user/start`.
  - **Customization Rule**: Always initialize any new variables, locks, subscribers, or publishers **BEFORE** line 48!

---

### 2.3 Mission Event Helpers (Lines 50–77)

```python
50:     def __notify_mission_start(self):
51:         rospy.wait_for_service('/event/mission_start')
52:         res = self.__mission_start()
53:         rospy.loginfo('mission_start result: success=%s message=%s', res.success, res.message)
54:         return res.success
55:
56:     def __notify_mission_finished(self):
57:         rospy.wait_for_service('/event/mission_finished')
58:         res = self.__mission_finished()
59:         rospy.loginfo('mission_finished result: success=%s message=%s', res.success, res.message)
60:         return res.success
61:
62:     def __notify_checkpoint_passed(self, checkpoint_id):
63:         rospy.loginfo('notify checkpoint_id=%d passed', checkpoint_id)
64:         self.__checkpoint_client.wait_for_server()
65:         goal = CheckpointPassedGoal()
66:         goal.checkpoint_id = checkpoint_id
67:         self.__checkpoint_client.send_goal(goal)
68:         while not rospy.is_shutdown():
69:             if self.__checkpoint_client.wait_for_result(rospy.Duration(0.2)):
70:                 result = self.__checkpoint_client.get_result()
71:                 rospy.loginfo('checkpoint_passed result: %s', result)
72:                 return result.success
73:         if rospy.is_shutdown():
74:             self.__checkpoint_client.cancel_goal()
75:             rospy.logwarn('checkpoint_passed action cancelled by node shutdown')
76:         return False
```

- **Lines 50–60**: Wait for `/event/mission_start` or `/event/mission_finished`, invoke them, log the response, and return `res.success` (`bool`).
  - *Safe Customization*: Add a `timeout=10.0` argument to `rospy.wait_for_service(...)` and wrap in `try/except rospy.ROSException` so your node never hangs forever.
- **Lines 62–76**: Sends `CheckpointPassedGoal(checkpoint_id=checkpoint_id)` to `/event/checkpoint_passed`.
  - Why the `while not rospy.is_shutdown()` loop with `0.2` s polling? If you called `wait_for_result()` with no timeout, Ctrl+C or `rosnode kill` wouldn't interrupt it cleanly. Polling every 0.2 s lets the node detect shutdown and call `cancel_goal()`.
  - **Important**: Remember that the Judge holds this call for **1.0 second** while sampling your pose at 30 Hz. Do **not** send a new movement command until this function returns!
  - *Safe Customization*: Add a timeout (e.g., 10 seconds) and also check a `self.__stop_requested.is_set()` flag inside the `while` loop.

---

### 2.4 Checkpoint Parsing (Lines 78–127)

```python
78:     def __get_checkpoint_id(self, checkpoint):
79:         for key in ('checkpoint_id', 'checkpointid', 'id'):
80:             if key in checkpoint:
81:                 return int(checkpoint[key])
82:         return None
83:
84:     def __resolve_first_checkpoint_target(self):
...
91:         res = self.__checkpoints()
...
97:             payload = json.loads(res.message)
98:             checkpoints = payload.get('checkpoints', payload.get('Checkpoints', []))
99:             checkpoints = [cp for cp in checkpoints if isinstance(cp, dict) and self.__get_checkpoint_id(cp) is not None]
...
104:            checkpoint = min(checkpoints, key=self.__get_checkpoint_id)
```

- **Why `__get_checkpoint_id` checks three keys**: Defensive programming against casing/naming differences between `cheat_sheet.json` (`checkpointid`) and `krpc_api_node` (`checkpoint_id`).
- **Why this method is a placeholder**: Line 104 (`min(checkpoints, key=...)`) throws away every checkpoint except the lowest-ID one! It also ignores `payload.get('goalpoint_id')` and `checkpoint.get('marker_pose')`.
- **How to Customize**: Replace `__resolve_first_checkpoint_target` with a method (e.g., `__fetch_mission_checkpoints`) that returns **all** parsed checkpoints (including `position`, `quaternion`, `marker_pose`, `score_bands`, `centering_bands`, `roll_bands`) **and** `goalpoint_id`. (See [03_MISSION_COMPLETION_GUIDE.md](./03_MISSION_COMPLETION_GUIDE.md) for the complete implementation.)

---

### 2.5 Movement Execution `__move_to_checkpoint` (Lines 128–163)

```python
128:     def __move_to_checkpoint(self, checkpoint_target):
129:         position = checkpoint_target['position']
130:         quaternion = checkpoint_target['quaternion']
...
138:         target = PoseStamped()
139:         target.pose.position.x = position[0]
140:         target.pose.position.y = position[1]
141:         target.pose.position.z = position[2]
142:         target.pose.orientation.x = quaternion[0]
143:         target.pose.orientation.y = quaternion[1]
144:         target.pose.orientation.z = quaternion[2]
145:         target.pose.orientation.w = quaternion[3]
146:
147:         command_type = CtlStatusType(type=CtlStatusType.MOVE_TO_ABSOLUTE_TARGET)
148:         goal = CtlCommandGoal(target=target, type=command_type)
149:         self.__action_active = True
150:         try:
151:             self.__command.send_goal(goal)
152:             while not rospy.is_shutdown():
153:                 if self.__command.wait_for_result(rospy.Duration(0.2)):
154:                     result = self.__command.get_result()
155:                     rospy.loginfo('move command result: %s', result)
156:                     return result.type == CtlCommandResult.TERMINATE_SUCCESS
157:             if rospy.is_shutdown():
158:                 self.__command.cancel_goal()
159:                 rospy.logwarn('move command cancelled by node shutdown')
160:             return False
161:         finally:
162:             self.__action_active = False
```

- **Lines 138–145**: Populates a `PoseStamped` with the target 3D position (meters) and unit quaternion `(x, y, z, w)` in the `iss_body` frame.
- **Lines 147–148**: Wraps the target in `CtlCommandGoal` with `MOVE_TO_ABSOLUTE_TARGET` (enum value `40`).
- **Lines 149 & 161–162 (`try / finally`)**: Guarantees `self.__action_active` is reset to `False` even if an exception occurs.
- **Line 156**: Checks `result.type == CtlCommandResult.TERMINATE_SUCCESS` (value `0`). Other possible result codes:
  - `1`: `TERMINATE_ABORTED` (cancelled or failed)
  - `2`: `TERMINATE_TIME_OUT` (controller timed out)
  - `3`: `TERMINATE_INVALID_NAV` (navigation lost)
  - `4`: `TERMINATE_INVALID_CMD` (invalid target/quaternion)
- **Important Bug to Fix When Customizing**:
  - Always call `self.__command.wait_for_server(rospy.Duration(10.0))` before `send_goal(goal)`!
  - Set `target.header.frame_id = 'iss_body'` and `target.header.stamp = rospy.Time.now()` for clean ROS hygiene.
  - Add a movement timeout (e.g., 45–60 seconds) so a stuck move is cancelled and retried rather than hanging.

---

### 2.6 Main Mission Flow `__run_user_flow` (Lines 164–182)

```python
164:     def __run_user_flow(self, msg):
165:         try:
166:             if not self.__notify_mission_start():
167:                 return
168:
169:             # USER EDIT AREA: define route planning and game-specific flow here.
170:             # ***********************************************
171:             checkpoint_target = self.__resolve_first_checkpoint_target()
172:             if not self.__move_to_checkpoint(checkpoint_target):
173:                 return
174:             if not self.__notify_checkpoint_passed(checkpoint_target['checkpoint_id']):
175:                 return
176:             # ***********************************************
177:
178:             if not rospy.is_shutdown():
179:                 self.__notify_mission_finished()
180:         except Exception as exc:
181:             rospy.logerr('user flow failed: %s', exc)
```

- This is the **heart of your mission**.
- **Line 166**: Always notify `mission_start` first — the Judge ignores checkpoint evaluations before `Mission Start`.
- **Lines 169–176 (`USER EDIT AREA`)**: Replace the single-checkpoint template logic with your full mission pipeline (fetch all checkpoints → plan optimal route → visit & verify each checkpoint → pass goal checkpoint last).
- **Lines 178–179**: Always call `__notify_mission_finished()` while holding steady at the goal checkpoint (unless ROS is shutting down or `/ib2_user/stop` was requested).

---

### 2.7 Start Callback, Stop Service & Main Entrypoint (Lines 183–219)

```python
183:     def __callback_start(self, msg):
184:         if self.__started:
185:             rospy.logwarn('start callback is already processed')
186:             return
187:         self.__started = True
188:
189:         rospy.loginfo('start %s', msg)
190:         self.__run_user_flow(msg)
...
204:     def __stop_processing(self, request):
205:         try:
206:             if self.__action_active:
207:                 self.__command.cancel_goal()
208:             rospy.loginfo('finish processing')
209:             return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.SUCCESS)
210:         except Exception as exc:
211:             rospy.logerr('stop processing failed: %s', exc)
212:             return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.ERROR)
213:
214:     def run(self):
215:         rospy.spin()
216:
217:
218: if __name__ == '__main__':
219:     UserTemplate().run()
```

- **Lines 183–190**: `rospy` executes subscriber callbacks in their own thread, so blocking inside `__run_user_flow` does **not** block `/ib2_user/stop` or `/sensor_fusion/navigation` callbacks!
- **Lines 204–212**: Must return `StopProcessingUserNodeResponse` (`SUCCESS = 0` or `ERROR = 255`). If you don't return a response, the simulator's shutdown sequence hangs.
- **Line 215 (`rospy.spin()`)**: Keeps the Python process alive waiting for ROS callbacks until shutdown.

---

## 3. Understanding the Package Configuration Files

### 3.1 `launch/krpc_user.launch`
```xml
<arg name="checkpoint_source_path" default="/tmp/share/logs/latest/cheat_sheet.json" />
<arg name="team_user_script" default="user_template.py" />
...
<node name="krpc_api_node" pkg="krpc_api_server" type="krpc_api_node.py" output="screen" launch-prefix="python3">
  <param name="checkpoint_source_path" value="$(arg checkpoint_source_path)" />
</node>
<node name="krpc_user" pkg="krpc_user" type="$(arg team_user_script)" output="screen" />
```
- **Switching to C++**: Change `default="user_template.py"` to `default="user_template_node"`.
- **Platform Launch Parameters (`platform_launch` group)**: Leave `sensor_fusion`, `slam_wrapper`, `ctl_only`, and `fsm` as `true` unless you are building a custom SLAM/control stack. Only enable `camera_left`/`camera_right` if you disable `slam_wrapper`.

### 3.2 `CMakeLists.txt` & Adding Helper Python Modules
If your Python project grows beyond one file (recommended!), you can place helper modules (e.g., `route_planner.py`, `pose_math.py`) in `users/catkin_ws/src/krpc_user/scripts/`:
1. Import them directly in `user_template.py` (Python adds the script's directory to `sys.path` automatically):
   ```python
   from route_planner import plan_optimal_route
   ```
2. Make sure any additional standalone executable scripts are listed in `catkin_install_python(PROGRAMS ...)` in `CMakeLists.txt` and marked `chmod +x`.

---

## 4. Safe Customization Best Practices

1. **Protect Shared Data with `threading.Lock()`**:
   Callbacks like `__callback_nav` and `__callback_camera_image` run on background ROS threads while `__run_user_flow` runs on the start-callback thread. Always wrap reads/writes to shared pose or image variables in a `threading.Lock()`.
2. **Use `threading.Event()` for Graceful Stop**:
   Create `self.__stop_event = threading.Event()` in `__init__`. Set it in `__stop_processing`, and check `if self.__stop_event.is_set(): break` in all loops.
3. **Never Trust a Single Failure to Kill the Run**:
   Log the exact reason (`rospy.logwarn(...)`), inspect the current pose, and retry up to a fixed limit (e.g., 3 retries).
4. **Keep Logs Informative, Not Noisy**:
   Don't log inside `/sensor_fusion/navigation` (200 Hz!) on every message — that will flood disk and slow down Python. Log on state transitions, movement results, and checkpoint evaluations.

---

**Next**: Ready to complete the mission? Head to [03. Mission Completion Guide (Beginner → Expert)](./03_MISSION_COMPLETION_GUIDE.md).
