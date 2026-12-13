# 🚀 7th Kibo-RPC: Zero-to-Hero Self-Study & Training Guide
**Target Audience:** High School & Junior Students (Beginners to Advanced)  
**Robot Platform:** JAXA Int-Ball2 (Free-flying Camera Drone aboard the ISS "Kibo" Module)  
**Mission:** *"Find the Leak!"* (Autonomous Navigation, AR Marker Reading & Route Optimization)

---

## 📖 How to Use This Guide
Welcome to the **7th Kibo Robot Programming Challenge (Kibo-RPC)**! Whether you have never used Linux or written a line of robotics code before, this guide takes you step-by-step from setting up your computer to flying **Int-Ball2** inside a 3D simulation of the International Space Station (ISS).

* **Part 1** sets up your computer, local simulator, and JAXA Web Simulator submission workflow.
* **Part 2** teaches you Python specifically for Kibo-RPC, competition rules, log debugging, and winning strategies.

---

# PART 1: Simulator Setup & JAXA Website Submission

## 1.1 Setting Up WSL2 and Ubuntu on Windows 11
The Kibo-RPC simulator runs on **Ubuntu Linux** and **ROS 1 Melodic**. If you use Windows 11, you do not need to erase Windows—you can run Ubuntu directly inside Windows using **WSL2 (Windows Subsystem for Linux 2)**.

### Step 1: Check Your Hardware
* **OS:** Windows 11 (or native Ubuntu 20.04 / 22.04 / 24.04)
* **RAM:** Minimum **8 GB** (Recommended: **16 GB** so Gazebo 3D physics runs smoothly)
* **Free Disk Space:** At least **30 GB** free (Docker images and simulation logs take ~7–10 GB)

### Step 2: Install WSL2 and Ubuntu
1. Click the Windows **Start** button, type `PowerShell`, right-click **Windows PowerShell**, and select **Run as Administrator**.
2. Type the following command and press **Enter**:
   ```powershell
   wsl --install -d Ubuntu-24.04
   ```
3. **Restart your computer** if Windows asks you to reboot (`shutdown /r /t 0`).
4. After restarting, an Ubuntu terminal window will open automatically. Create a **UNIX username** (lowercase, no spaces, e.g., `kibostudent`) and a **password** (note: characters will not show on screen while typing your password—that is normal!).

### Step 3: Verify WSL2 Version
1. Open **Windows PowerShell** again and run:
   ```powershell
   wsl --list --verbose
   ```
2. Confirm that `VERSION` next to `Ubuntu-24.04` says **`2`**.
   * *If it says `1`*, run:
     ```powershell
     wsl --set-version Ubuntu-24.04 2
     ```

> **💡 Golden Rule for Windows Users:** Always open your **Ubuntu terminal** (from the Windows Start Menu) when running Kibo-RPC commands—never use Windows Command Prompt or PowerShell for simulator scripts.

---

## 1.2 Downloading & Setting Up the Local Simulator Step-by-Step

### Step 1: Install Docker Inside Ubuntu (Non-Root Setup)
The local simulator uses **Docker** to run ROS Melodic and Gazebo 9 safely. Because the simulator spawns sibling containers ("Docker-outside-of-Docker"), you **must** configure Docker so it runs *without* typing `sudo`.

1. Open your **Ubuntu terminal** and install Docker Engine:
   ```bash
   sudo apt-get update
   sudo apt-get install -y ca-certificates curl gnupg docker.io docker-compose-v2
   ```
2. Add your Linux user to the `docker` group:
   ```bash
   sudo usermod -aG docker $USER
   newgrp docker
   ```
3. Verify Docker works without `sudo`:
   ```bash
   docker run --rm hello-world
   ```
   *(If you see "Hello from Docker!", your setup is ready! If you get a permission error, run `wsl --shutdown` in Windows PowerShell, reopen Ubuntu, and test again.)*

### Step 2: Download the Official KRPC7 Simulator Package
1. Open your web browser and go to the official JAXA Kibo-RPC Download page:  
   👉 **[https://jaxa.krpc.jp/download](https://jaxa.krpc.jp/download)**
2. Scroll down to the **Programming** section.
3. Click **KRPC7 Simulator Resources** (`krpc7th-simulator.tar.gz`) to download it to your Windows `Downloads` folder.

### Step 3: Extract Strictly Inside Your Linux Home Folder
> **⚠️ CRITICAL WARNING:** Never extract the simulator inside `/mnt/c/...` (your Windows C: drive). Windows mounts cause slow disk speed and permission errors that break ROS compilation!

1. In your **Ubuntu terminal**, create a native Linux folder and extract the archive:
   ```bash
   mkdir -p ~/krpc
   tar -xvf /mnt/c/Users/<YourWindowsUsername>/Downloads/krpc7th-simulator.tar.gz -C ~/krpc
   cd ~/krpc/krpc7th-simulator
   ls -la
   ```
   *(Replace `<YourWindowsUsername>` with your actual Windows user folder name, or copy the `.tar.gz` file into `~/krpc` first.)*
2. Confirm you see these files and folders:
   * `build.sh`, `simulation.sh`, `replay.sh`, `docker-compose.yaml`
   * `users/` and `share/`

### Step 4: Build the Local Simulator Image
1. Inside `~/krpc/krpc7th-simulator`, run:
   ```bash
   bash ./build.sh
   ```
   *(If you are using an Apple Silicon Mac / ARM64 Linux VM, run `bash ./build.sh --arm64` instead.)*
2. **Wait 10–20 minutes** while Docker builds the ROS + Gazebo environment.
   * *Troubleshooting Tip:* If Step 12/61 fails with a `404 Not Found` on `libgazebo9_9.19.0-1~bionic_${TARGETARCH}.deb`, replace `${TARGETARCH}` with `amd64` inside `docker/Dockerfile.krpc-base` and re-run `bash ./build.sh`.
3. Verify the images were created:
   ```bash
   docker images
   ```
   You should see `krpc/intball-simulator` (`latest`) and `krpc/krpc-replay` (`latest`).

### Step 5: Run Your First Test Simulation
1. Start the simulator:
   ```bash
   cd ~/krpc/krpc7th-simulator
   bash ./simulation.sh
   ```
2. Open your web browser (Chrome/Edge) and visit:  
   👉 **`http://localhost`**
3. You will see the **noVNC 3D Simulation Screen** showing Int-Ball2 inside the Kibo module!
4. To stop the simulation early, press **`Ctrl + C`** in the terminal (otherwise it stops automatically when the mission ends).

---

## 1.3 Simulator Directory Rules: What You CAN and CANNOT Customize

Before writing code, memorize the **Golden Boundary Rule** of Kibo-RPC:

| Folder / File | Editable? | What It Does |
| :--- | :--- | :--- |
| **`users/catkin_ws/src/krpc_user/`** | **✅ YES (EDIT HERE)** | **Your mission code!** Contains `scripts/user_template.py` (Python) and `src/user_template_node.cpp` (C++). |
| `users/catkin_ws/src/krpc_api_server/` | ❌ **DO NOT EDIT** | Official ROS API bridge between your code and Int-Ball2. (Read-only reference) |
| `users/catkin_ws/src/krpc_ib2_msgs/` | ❌ **DO NOT EDIT** | Official ROS message, service, and action definitions. (Read-only reference) |
| `users/packing.sh` & `users/bootstrap/` | ❌ **DO NOT EDIT** | Scripts that package your code for JAXA and boot the user container. |
| `docker/`, `rootfs/`, `rviz/` | ❌ **DO NOT EDIT** | Simulator Dockerfiles and 3D environment configurations. |
| `build.sh`, `simulation.sh`, `replay.sh` | ❌ **DO NOT EDIT** | Entry-point scripts to build, run, and replay simulations. |
| `share/logs/` | ❌ **DO NOT EDIT** | Output folder where scores, logs, and `.bag` flight recordings are saved. |

### Important Editing Rules
1. **Use VS Code inside WSL:** Open only the `users/` folder so you don't accidentally edit system files:
   ```bash
   cd ~/krpc/krpc7th-simulator/users
   code .
   ```
2. **Keep `LF` Line Endings:** Check the bottom-right corner of VS Code. It must say **`LF`** (Linux format), never `CRLF` (Windows format).
3. **No Need to Re-run `build.sh`:** Because `users/` is mounted directly into Docker, simply edit `user_template.py` and run `bash ./simulation.sh` again!

---

## 1.4 How to Compress Your Code for the JAXA Website
Even if you test locally, JAXA evaluates all teams on their cloud **Web Simulator** (which runs on ARM64 architecture matching the real Int-Ball2 hardware). Never zip files manually—always use JAXA's official `packing.sh` script!

1. Open your **Ubuntu terminal** and go to the `users/` directory:
   ```bash
   cd ~/krpc/krpc7th-simulator/users
   ```
2. Run the packaging script with a clean filename (no spaces):
   ```bash
   ./packing.sh YourSourceCode
   ```
3. This creates **`YourSourceCode.tar.gz`** inside `~/krpc/krpc7th-simulator/users/`.
   * *Tip for Windows Browsers:* Copy it to your Windows Downloads folder so you can easily pick it in Chrome:
     ```bash
     cp YourSourceCode.tar.gz /mnt/c/Users/<YourWindowsUsername>/Downloads/
     ```

---

## 1.5 How to Upload and Run Code on the JAXA Website
1. Open Google Chrome on your PC and go to the **Kibo-RPC Login Portal**:  
   👉 **[https://jaxa.krpc.jp/](https://jaxa.krpc.jp/)**
2. Log in using the **Account ID** and **Password** issued by your country/region's Point of Contact (POC).
3. On **My Page**, click **`[SIMULATION]`**.
4. Drag and drop **`YourSourceCode.tar.gz`** onto the upload area (or click to browse and select it).
5. Choose your **Simulation Level / Course** (e.g., Regular or Beginner/Practice), enter any notes if desired, and click **`[START SIMULATION]`**.
6. Wait for the status in your simulation history table to change from `Queued` / `Running` $\rightarrow$ **`Completed`**.

---
---

# PART 2: Python Coding, Rules, Logs & Winning Strategies

## 2.1 Python Programming from Beginner to Advanced for Kibo-RPC

In Kibo-RPC, your Python program communicates using **ROS (Robot Operating System)**. Think of ROS like a group chat inside the robot:
* **Topics (Publish/Subscribe):** Live radio broadcasts (e.g., Int-Ball2's current GPS/VSLAM position or live camera feed).
* **Services (Request/Response):** Quick phone calls (e.g., *"Hey Mission Control, give me the list of checkpoints!"*).
* **Actions (Goal/Feedback/Result):** Long tasks that take time and can be canceled (e.g., *"Fly to Coordinate $(X, Y, Z)$ and tell me when you arrive"*).

### Level 1: Beginner — 3D Coordinates & Math
Int-Ball2 flies in 3D space inside the Kibo module using meters $(x, y, z)$. You can calculate straight-line Euclidean distance between two points $P_1(x_1, y_1, z_1)$ and $P_2(x_2, y_2, z_2)$ using:
$$d = \sqrt{(x_2 - x_1)^2 + (y_2 - y_1)^2 + (z_2 - z_1)^2}$$

```python
import math

def calculate_distance(p1, p2):
    """Calculate 3D distance in meters between two [x, y, z] points."""
    dx = p2[0] - p1[0]
    dy = p2[1] - p1[1]
    dz = p2[2] - p1[2]
    return math.sqrt(dx**2 + dy**2 + dz**2)

dock_pos = [10.2, -4.0, 4.5]
cp1_pos = [11.0, -3.5, 4.8]
print("Distance to CP1:", round(calculate_distance(dock_pos, cp1_pos), 3), "m")
```

### Level 2: Intermediate — Object-Oriented Programming (OOP) & ROS Lifecycle
In `users/catkin_ws/src/krpc_user/scripts/user_template.py`, your entire mission lives inside a Python class (`UserTemplate`). Mastering `self` and `__init__` is essential!

#### Anatomy of `user_template.py` (Mandatory Lifecycle)
```python
#!/usr/bin/python3
# -*- coding:utf-8 -*-
import rospy
import actionlib
from geometry_msgs.msg import PoseStamped
from krpc_ib2_msgs.srv import MissionStart, MissionFinished, CheckPoints
from ib2_msgs.msg import CtlCommandAction, CtlCommandGoal

class UserTemplate:
    def __init__(self):
        # 1. Initialize the ROS Node
        rospy.init_node('krpc_user')

        # 2. Connect to Action Clients (Movement & Checkpoint Reporting)
        self.__command = actionlib.SimpleActionClient('/ctl/command', CtlCommandAction)

        # 3. Connect to Service Clients (Mission Start, Checkpoints, Finish)
        self.__mission_start = rospy.ServiceProxy('/event/mission_start', MissionStart)
        self.__checkpoints = rospy.ServiceProxy('/mission/get_checkpoints', CheckPoints)
        self.__mission_finished = rospy.ServiceProxy('/event/mission_finished', MissionFinished)

        # 4. CRITICAL: Tell the simulator your code is ready!
        # The mission will NOT start until this line runs.
        rospy.set_param('/ib2_user/ready', True)
```

### Level 3: Advanced — Quaternions, Route Planning & Vision (OpenCV / ArUco)
1. **Attitude (Orientation) with Quaternions:**  
   In space, rotation is represented by 4 numbers: `(qx, qy, qz, qw)` rather than simple angles, preventing "gimbal lock." You can convert Roll, Pitch, Yaw angles (in radians) into quaternions using `tf.transformations.quaternion_from_euler(roll, pitch, yaw)`.
2. **Route Optimization (Shortest Path):**  
   Because checkpoints can be visited in **any order**, sorting checkpoints using a **Nearest-Neighbor** or **Traveling Salesperson (TSP)** algorithm saves huge amounts of flight time!
   ```python
   def sort_checkpoints_greedy(start_pos, checkpoints):
       """Visit the closest unvisited checkpoint next."""
       unvisited = list(checkpoints)
       ordered_route = []
       current = start_pos

       while unvisited:
           nearest = min(unvisited, key=lambda cp: calculate_distance(current, cp))
           ordered_route.append(nearest)
           current = nearest
           unvisited.remove(nearest)
       return ordered_route
   ```
3. **Reading 4×4 AR Markers:**  
   Subscribe to the camera image topic (`/sensor_fusion/camera` or `sensor_msgs/Image`), convert the ROS image using `cv_bridge`, and detect the 2 cm $4 \times 4$ ArUco markers with `cv2.aruco`.

---

## 2.2 Competition Rules: DOs and DON'Ts in Kibo-RPC

### The Mission Flow (*"Find the Leak!"*)
1. **Undock** from the Int-Ball2 docking station inside Kibo.
2. **Fetch Checkpoints** dynamically generated for that run (6–12 points around racks and hatches).
3. **Navigate & Align** at each checkpoint so the camera clearly reads the **4×4 AR marker** (2 cm size) within required position and attitude tolerances.
4. **Avoid Keep-Out Zones (KOZs)** and module walls.
5. **Reach the Goal** and call `/event/mission_finished` within the **5-minute (300s)** time limit.

### Regular Course vs. Beginner Course
* **Regular Course:** Full difficulty, requires both **3D position AND camera orientation** accuracy, eligible to advance to the **ISS Final Round** aboard the real space station!
* **Beginner Course:** Simulator-only track for younger/new students (fewer checkpoints, no strict orientation requirement).

### ✅ DOs vs. ❌ DON'Ts
| ✅ DOs (Allowed & Recommended) | ❌ DON'Ts (Strictly Prohibited) |
| :--- | :--- |
| **DO** tune your flight speed and deceleration curves using official ROS commands (`/ctl/command`). | **DON'T** edit files outside `users/catkin_ws/src/krpc_user/`. |
| **DO** optimize your checkpoint visiting order (route planning). | **DON'T** fly through Keep-Out Zones (KOZs) or collide with Kibo walls. |
| **DO** test on both the local simulator and JAXA Web Simulator (ARM64). | **DON'T** install x86-only binary libraries that crash on ARM64 hardware. |
| **DO** cancel active movement goals cleanly if a stop signal arrives. | **DON'T** share your JAXA Web Simulator login ID/password publicly. |
| **DO** check your country's POC rules for local eligibility and submission deadlines. | **DON'T** tamper with judge nodes, scoring scripts, or simulator internals. |

---

## 2.3 How to View Logs, Reports, and Update Your Code

Every time you run `bash ./simulation.sh`, the simulator creates a timestamped folder inside `share/logs/` and links the newest run to **`share/logs/latest/`**.

### Step 1: Check Your Score & Official Judge Report
In your Ubuntu terminal, inspect `result.json` and `judge.log`:
```bash
cd ~/krpc/krpc7th-simulator/share/logs/latest
cat judge_module_logs/result.json
cat judge_module_logs/judge.log
```
* **`result.json`** shows your final score, clear time, clear-time multiplier ($Mag_{clear}$), and checkpoint completion status.
* **`judge.log`** tells you *why* a checkpoint failed (e.g., position error too large, attitude angle off, or KOZ violation).

### Step 2: Check Your Python `print()` & ROS Errors
If your robot didn't move or crashed mid-flight, check your program's output log:
```bash
cat user_programs_logs/user_program_output.log
```
*(During a live simulation, you can also watch logs in real time by opening a second terminal and running `~/krpc/krpc7th-simulator/users/bootstrap/tail_log.sh`.)*

### Step 3: Replay Your Flight in 3D
Want to watch your last run again without re-running your code?
```bash
cd ~/krpc/krpc7th-simulator
bash ./replay.sh
```
Open **`http://localhost`** in your browser to inspect your robot's exact trajectory in 3D!

### Step 4: The Rapid Improvement Loop
1. **Diagnose** the issue in `judge.log` or `user_program_output.log`.
2. **Edit** `users/catkin_ws/src/krpc_user/scripts/user_template.py` in VS Code.
3. **Save** (`Ctrl + S`, ensuring `LF` line endings).
4. **Re-run** `bash ./simulation.sh` and compare your new `result.json` score!

---

## 2.4 Step-by-Step Strategy to Conquer the Mission ("Zero to Hero")

Do **not** try to write the entire mission in one day! Follow this **5-Stage Engineering Ladder**:

### 🥉 Stage 1: Hello Space (Verify Lifecycle)
* **Goal:** Make sure your code boots cleanly, sets `/ib2_user/ready = True`, prints the list of checkpoints received from `/mission/get_checkpoints`, and finishes without errors.
* **Milestone:** `user_program_output.log` prints all checkpoint $(x, y, z)$ coordinates cleanly.

### 🥈 Stage 2: Single-Point Safe Flight
* **Goal:** Command Int-Ball2 to fly from the dock to **Checkpoint 1** and stop smoothly without overshooting.
* **Pro Tip:** Implement a **two-stage speed controller**:
  * **Cruise Speed** ($\approx 0.20\text{ m/s}$) when far from the target ($> 0.35\text{ m}$).
  * **Approach Speed** ($\approx 0.05\text{ m/s}$) when within $0.35\text{ m}$ of the target, followed by a brief stabilization pause (`rospy.sleep(1.0)`) so the camera doesn't blur!

### 🥇 Stage 3: Multi-Checkpoint Route & KOZ Avoidance
* **Goal:** Visit all checkpoints in an optimized order without entering any Keep-Out Zones (KOZs).
* **Pro Tip:** Before flying directly from Point A to Point B, check if the straight line intersects a KOZ box. If it does, insert a **safe intermediate waypoint** in the clear central corridor of Kibo!

### 🏆 Stage 4: Precision Attitude & AR Marker Lock
* **Goal:** Rotate Int-Ball2's camera directly toward the wall/rack holding the 2 cm $4 \times 4$ AR marker and confirm detection before reporting `/event/checkpoint_passed`.
* **Pro Tip:** Add a **retry micro-adjustment**—if the AR marker isn't detected within 2 seconds at a checkpoint, nudge position slightly backward ($5\text{–}10\text{ cm}$) to widen the camera's field of view.

### 🚀 Stage 5: Speed Tuning & Cloud Stress-Testing
* **Goal:** Maximize the **Clear-Time Multiplier** ($Mag_{clear}$, up to $2\times$ bonus) while maintaining $100\%$ checkpoint accuracy.
* **Pro Tip:** Run `./packing.sh` and submit at least **5–10 runs on the JAXA Web Simulator** before the deadline. Different random seeds generate different checkpoint layouts—a true champion program passes **every** seed reliably!