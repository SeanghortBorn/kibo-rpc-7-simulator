# **7th Kibo-RPC: Line-by-Line Walkthrough & Customization Guide for `user_template.py`**

# **1\. Line-by-Line Explanation**

# **Imports & Optional Interfaces**

* `#!/usr/bin/python3` — Tells Linux which Python interpreter to run when executing the script directly.  
* `# -*- coding:utf-8 -*-` — Declares UTF-8 character encoding so comments and text can safely use special characters.  
* `import json` — Imports Python's built-in JSON module so the code can parse JSON strings returned by ROS services (like checkpoint data).  
* `import rospy` — Imports the ROS Python client library used to initialize the node, talk to ROS topics/services/parameters, and write logs (`rospy.loginfo`, `rospy.logwarn`, `rospy.logerr`).  
* `import actionlib` — Imports ROS's action client library for long-running tasks that report status/results (such as moving the robot or confirming a checkpoint was passed).  
* `from platform_msgs.msg import UserLogic` — Imports the message type used when the platform signals that the user program should start.  
* `from platform_msgs.srv import StopProcessingUserNode, StopProcessingUserNodeResponse` — Imports the service request/response types used when the simulator asks the user node to stop.  
* `from geometry_msgs.msg import PoseStamped` — Imports the standard ROS message representing a 3D position (`x`, `y`, `z`) and orientation (`qx`, `qy`, `qz`, `qw`).  
* `from krpc_ib2_msgs.srv import MissionStart, MissionFinished, CheckPoints` — Imports Kibo-RPC service definitions to notify mission start/finish and fetch checkpoint data.  
* `from krpc_ib2_msgs.msg import CheckpointPassedAction, CheckpointPassedGoal` — Imports Kibo-RPC action types used to report that a checkpoint has been passed.  
* `from ib2_msgs.msg import CtlCommandAction, CtlCommandGoal, CtlCommandResult, CtlStatusType` — Imports Int-Ball2 movement control action types and status constants.  
* `# from std_msgs.msg import Time` through `# from ib2_msgs.msg import Navigation` — Commented-out examples for optional sensors/topics (such as navigation state or camera images) that you can uncomment when needed.

# **UserTemplate Class & init (Startup Setup)**

* `class UserTemplate:` — Defines the main class that wraps the ROS node and mission logic.  
* `def __init__(self):` — Constructor that runs once when `UserTemplate()` is created.  
* `rospy.init_node('krpc_user')` — Registers this script with ROS as a node named `krpc_user`.  
* `self.__command = actionlib.SimpleActionClient('/ctl/command', CtlCommandAction)` — Creates an action client to send movement goals to `/ctl/command`.  
* `self.__checkpoint_client = actionlib.SimpleActionClient('/event/checkpoint_passed', CheckpointPassedAction)` — Creates an action client to notify `/event/checkpoint_passed` when a checkpoint is reached.  
* `self.__mission_start = rospy.ServiceProxy('/event/mission_start', MissionStart)` — Creates a service client to tell the system the mission has started.  
* `self.__mission_finished = rospy.ServiceProxy('/event/mission_finished', MissionFinished)` — Creates a service client to tell the system the mission has ended.  
* `self.__checkpoints = rospy.ServiceProxy('/mission/get_checkpoints', CheckPoints)` — Creates a service client to request the mission's checkpoint list.  
* `self.__subscriber_start = rospy.Subscriber('/ib2_user/start', UserLogic, self.__callback_start)` — Listens on `/ib2_user/start` and calls `self.__callback_start` when the start signal arrives (do not remove).  
* `# self.__subscriber_nav = ...` and `# self.__subscriber_camera = ...` — Commented examples showing how to subscribe to `/sensor_fusion/navigation` or `/camera_main/image_raw`.  
* `self.__stop_processing_server = rospy.Service('/ib2_user/stop', StopProcessingUserNode, self.__stop_processing)` — Provides the `/ib2_user/stop` service so the simulator can request a clean stop (do not remove).  
* `self.__started = False` — Tracks whether the mission start callback has already run so it doesn't start twice.  
* `self.__action_active = False` — Tracks whether a movement action is currently running so `__stop_processing` knows if it needs to cancel it.  
* `rospy.set_param('/ib2_user/ready', True)` — Sets a ROS parameter indicating initialization is finished; `/ib2_user/start` is not published until this is `True` (do not remove).

# **`__notify_mission_start(self):`**

* `__notify_mission_start(self):`  
  * `rospy.wait_for_service('/event/mission_start')` — Waits until the mission start service is available.  
  * `res = self.__mission_start()` — Calls the service and stores the response.  
  * `rospy.loginfo(...)` and `return res.success` — Logs the result and returns `True`/`False`.  
* `__notify_mission_finished(self):`  
  * Same pattern as above, waiting for `/event/mission_finished`, calling it, logging, and returning `res.success`.  
* `__notify_checkpoint_passed(self, checkpoint_id):`  
  * `rospy.loginfo('notify checkpoint_id=%d passed', checkpoint_id)` — Logs which checkpoint ID is being reported.  
  * `self.__checkpoint_client.wait_for_server()` — Waits for the checkpoint action server.  
  * `goal = CheckpointPassedGoal()` and `goal.checkpoint_id = checkpoint_id` — Builds the action goal with the target checkpoint ID.  
  * `self.__checkpoint_client.send_goal(goal)` — Sends the goal to the server.  
  * `while not rospy.is_shutdown():` — Loops while ROS is active.  
  * `if self.__checkpoint_client.wait_for_result(rospy.Duration(0.2)):` — Checks every 0.2 seconds whether a result has arrived.  
  * `result = self.__checkpoint_client.get_result() ... return result.success` — Logs and returns whether the server accepted the checkpoint pass.  
  * `if rospy.is_shutdown(): ... self.__checkpoint_client.cancel_goal()` — Cancels the goal cleanly if ROS shuts down while waiting.  
* `__get_checkpoint_id(self, checkpoint):`  
  * Checks `'checkpoint_id'`, `'checkpointid'`, and `'id'` in the checkpoint dictionary and returns it as an `int` (or `None` if not found).  
* `__resolve_first_checkpoint_target(self):`  
  * `default_target = {...}` — Fallback target at `[0.0, 0.0, 0.0]` with identity quaternion `[0.0, 0.0, 0.0, 1.0]` used if fetching or parsing fails (for basic flow verification, not scoring).  
  * `rospy.wait_for_service('/mission/get_checkpoints')` and `res = self.__checkpoints()` — Calls the service to get checkpoint data.  
  * `if not res.success: return default_target` — Returns the fallback if the service call failed.  
  * `payload = json.loads(res.message)` — Parses the JSON text inside `res.message` into a Python dictionary.  
  * `checkpoints = payload.get('checkpoints', payload.get('Checkpoints', []))` — Extracts the checkpoints list.  
  * `checkpoints = [cp for cp in checkpoints if isinstance(cp, dict) and self.__get_checkpoint_id(cp) is not None]` — Keeps only valid dictionary entries that have an ID.  
  * `if not checkpoints: ... return default_target` — Handles empty checkpoint lists.  
  * `checkpoint = min(checkpoints, key=self.__get_checkpoint_id)` — Selects the checkpoint with the smallest ID.  
  * `position = checkpoint.get('position', default_target['position'])` — Reads `[x, y, z]` and checks that it has at least 3 elements.  
  * `attitude = checkpoint.get('attitude') ... attitude_quaternion = attitude.get('quaternion')` — Reads the 4-element target quaternion if available; otherwise uses the default.  
  * Returns a clean dictionary with `'checkpoint_id'`, `'position'`, and `'quaternion'` converted to floats.

# **Movement, Mission Flow, Callbacks, Stop & Entry Point**

* `__move_to_checkpoint(self, checkpoint_target):`  
  * Extracts position and quaternion from `checkpoint_target` and logs them.  
  * Creates a `PoseStamped()` message and fills `target.pose.position` (`x`, `y`, `z`) and `target.pose.orientation` (`x`, `y`, `z`, `w`).  
  * Creates `command_type = CtlStatusType(type=CtlStatusType.MOVE_TO_ABSOLUTE_TARGET)` and `goal = CtlCommandGoal(target=target, type=command_type)` to request moving to an absolute 3D pose.  
  * Sets `self.__action_active = True` inside a `try...finally` block so `self.__action_active` is always reset to `False` when movement ends.  
  * Sends the goal (`self.__command.send_goal(goal)`), polls with `wait_for_result(rospy.Duration(0.2))`, cancels on `rospy.is_shutdown()`, and returns `True` if `result.type == CtlCommandResult.TERMINATE_SUCCESS`.  
* `__run_user_flow(self, msg):`  
  * Calls `self.__notify_mission_start()`; exits early if it fails.  
  * Inside `# USER EDIT AREA`: resolves the first checkpoint target, moves to it, and notifies that the checkpoint was passed.  
  * Calls `self.__notify_mission_finished()` if ROS is not shutting down, wrapped in `try...except Exception` to log unexpected errors.  
* `__callback_start(self, msg):`  
  * Guards against running more than once (if `self.__started: return`), sets `self.__started = True`, logs `msg`, and starts `self.__run_user_flow(msg)`.  
* `# __callback_nav` and `# __callback_camera_image` — Commented example callbacks for processing navigation and camera messages.  
* `__stop_processing(self, request):`  
  * If `self.__action_active` is `True`, cancels `self.__command` goal, logs `'finish processing'`, and returns `StopProcessingUserNodeResponse.SUCCESS` (or `ERROR` on exception).  
* `run(self):`  
  * Calls `rospy.spin()` to keep the node alive and processing callbacks until shutdown.  
* `if __name__ == '__main__': UserTemplate().run()` — Creates a `UserTemplate` instance and starts it when the file is run as the main program.

# **2\. Where to Customize for Checkpoints & Exercises**

Keep edits inside `users/catkin_ws/src/krpc_user/` (such as `scripts/user_template.py`) and leave mandatory interfaces (/ib2\_user/start, /ib2\_user/stop, /ib2\_user/ready) and read-only system packages untouched.

1. **Mission Route & Multiple Checkpoints** — Inside `__run_user_flow` (`# USER EDIT AREA`):  
   * Currently, the template only resolves a single target via `__resolve_first_checkpoint_target()`, moves once, and notifies once.  
   * For exercises involving multiple checkpoints, custom ordering (e.g., nearest-first or custom ID order), or extra checks (such as waiting for stabilization or checking camera/navigation data before calling `__notify_checkpoint_passed`), write your loop and decision logic right between the `# USER EDIT AREA` comment markers.  
2. **Checkpoint Selection & Parsing** — In `__resolve_first_checkpoint_target` (or a new helper method):  
   * Customize how checkpoints from `payload` (`res.message`) are filtered, sorted, or selected (for example, choosing a specific `checkpoint_id` for a targeted exercise, or storing all checkpoints instead of only `min(..., key=self.__get_checkpoint_id)`).  
   * Adjust `default_target` only if you want a custom fallback during testing (note that fallback targets are for flow testing rather than scoring).  
3. **Custom Coordinates / Target Poses** — In `__move_to_checkpoint` or helper methods:  
   * You can pass custom `[x, y, z]` positions and `[qx, qy, qz, qw]` orientations into `checkpoint_target` (or build custom `PoseStamped` targets) when practicing point-to-point navigation exercises.  
4. **Sensors & Telemetry Exercises** — Uncomment Subscribers & Callbacks:  
   * Uncomment `self.__subscriber_nav` / `self.__callback_nav` (from `ib2_msgs.msg import Navigation`) to practice reading current position and orientation.  
   * Uncomment `self.__subscriber_camera` / `self.__callback_camera_image` (from `sensor_msgs.msg import Image`) to practice inspecting image dimensions/encoding or running image/marker exercises.  
5. **Custom Debug Logs** — Anywhere in Your Methods:  
   * Add `rospy.loginfo(...)` statements with a clear tag (such as `[EXERCISE 1]`) to trace variables, loop iterations, and checkpoint results in the simulation logs.

