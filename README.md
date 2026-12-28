# TBD6 Dual-Arm Valve-Turning Simulation

A dual-arm robot simulation for turning a shut-off valve, built with ROS 2, Gazebo Classic, and MoveIt 2. The project includes robot and valve models, controller configuration, launch scripts, a teaching GUI, and an optional simulation-to-real command channel.

## 1. Requirements

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Classic 11
- MoveIt 2
- Python 3.10 or newer

Install the Python dependencies:

```bash
sudo apt install -y python3-numpy python3-scipy python3-yaml python3-pyqt5 python3-openpyxl
```

Install ROS and MoveIt dependencies:

```bash
sudo apt install -y \
  ros-humble-ros-gz \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-gazebo-ros2-control \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-moveit \
  ros-humble-xacro \
  ros-humble-joint-state-publisher-gui
```

## 2. Setup

1. Clone the repository:

```bash
git clone https://github.com/FahimShahriar012/dual-arm-control_-ros2_-simulink-master.git DualArm-Sim
cd DualArm-Sim
```

2. Source the ROS environment:

```bash
source /opt/ros/humble/setup.bash
```

3. Make the launch scripts executable:

```bash
chmod +x scripts/*.sh gui/run.sh
```

The simulation and GUI can be launched directly from this repository. The GUI includes the protocol code required to parse CSPACE feedback frames and preflight trajectories. Connecting to physical hardware requires separately deployed ROS direct-control services and controller firmware.

## 3. Run the Simulation

### Mode 1: MoveIt teaching

Drag the end effector in RViz, plan, and execute:

```bash
bash scripts/gz_moveit_start.sh
```

This opens three windows:

- Gazebo 3D scene
- RViz planning interface
- Terminal logs

The first startup may take about 60 seconds while models and controllers load.

### Mode 2: Slider control

Use sliders to move each joint and gripper directly:

```bash
bash scripts/gz_teach_start.sh
```

Headless mode runs physics and ROS topics without opening GUI windows:

```bash
bash scripts/gz_teach_start.sh --headless
```

### Stop the simulation

```bash
pkill -x rviz2; pkill -x gzclient; pkill -x gzserver
```

## 4. Teaching GUI

After starting the simulation, open another terminal and run:

```bash
bash gui/run.sh
```

From the repository root, run `python3 gui/install_shortcut.py` to add “TBD6 Sim-to-Real Transfer” to the desktop application menu. If the checkout directory moves, run the installer again to refresh the shortcut path.

### Main interface

**Recording**

- Start recording to sample simulated motion every 90 ms.
- Stop recording to create a sample sequence.

**State management**

- Save the current pose as a state point, optionally attaching a previously planned path.
- Connect state points in order to form a trajectory.
- Execute states sequentially, reusing the saved path for each segment.

**Trajectory library**

- Save named trajectories for later use.
- Play a trajectory forward or in reverse.

### Sim-to-real transfer workbench

The default entry opens three tabs: **Sim-to-Real**, **Curves**, and **CSPACE Direct**. The Stop control stays fixed at the bottom.

The built-in preview uses the project's URDF joint definitions and simplified meshes from `models/meshes/preview` (4,111 triangles) to draw the base, both arms, and grippers. The left arm is blue and the right arm is green; the grippers respond to finger-joint motion. The 3D preview is hidden by default so the main window can focus on controls. Enable **Show 3D Preview (Separate Window)** in Settings to open it separately. Drag with the left mouse button to rotate horizontally through 360 degrees and pitch up or down while keeping the vertical axis upright. Use the mouse wheel to zoom.

The button in the upper-left shows the current data source. In live mode, click to switch between **Live Mirror** (latest physical feedback) and **Simulation Live** (latest Gazebo state). Click **Recorded Playback** to inspect the current trajectory with the timeline, frame stepping, or playback; click again to return to live mode. This button is disabled during recording or linked execution.

- **Targets:** **Open**, **Save**, and **Save As** read or write the same `teach-*.json` session. Saved robot poses in `states` and trajectory targets in `nodes` appear in one list; the current trajectory comes from `samples`. **Save Current Pose** adds a pose target. **Mark Current Frame** adds a target to the current trajectory. **Run to Target** plays the trajectory continuously or plans a motion for a pose-only target.
- **Trajectory library:** The session file's `library` stores multiple trajectories that can be saved, loaded, played, or deleted. Separate `transfer/` trajectory files and directories are no longer used.
- **Teaching recording:** With **Simulation → Real**, Gazebo samples the motion. With **Real → Simulation**, physical feedback writes each frame into the same `samples` array. **Stop and Save** writes the session file. If the workstation relay provides gripper state, the session also records gripper opening.
- **Playback and execution:** Use the timeline to step through frames, play the whole trajectory, or play to the next target. Playback publishes each frame at its original timestamp. A feedback interval over 150 ms is marked as a gap, and playback stops before the gap. Linked execution uses the same trajectory's `nodes` and `samples`; an existing trajectory file can be used directly for point-by-point **Simulation → Real** motion.
- **Curves:** Select **Left Arm** or **Right Arm**. Each arm shows six windows, J1–J6. The plots and top controls can show angle, velocity, or estimated torque. Set the time window in milliseconds; it is restored after restart. **Open Recording** loads a direct-connection `joint_feedback.csv`; **Return to Live** resumes live feedback.
- **CSPACE Direct:** By default, this subscribes to ROS 2 `/cspace/telemetry`. If fresh ROS feedback is unavailable, it tries a read-only controller TCP side channel on port `26101`. When feedback is invalid, it uses SSH to query artifacts and processes. The Direct and Curves tabs share **Record Data**; recordings are stored in `~/.local/share/tbd6-monitor/records/`. Stopping a recording creates CSV and Excel files.

In fixed ELF mode, the TCP side channel is read-only. Motion controls on the Direct tab require the ROS direct-control service and CSP candidate firmware. Selecting **Legacy Protocol · Exclusive UDP** uses control interface `192.168.1.2` and UDP port `25250`. The legacy listener cannot run at the same time as the ROS physical-control service or the official workstation application.

Run `bash gui/run.sh --relay` to use the legacy workstation relay. Set the listen address to Swift's LAN IPv4 address; the workstation relay connects to TCP port `25251` at that address. Explicit `--swift-bind`, `--swift-port`, and `--workstation` arguments take precedence over saved settings. Keep relay downlink disabled until tracking error and duration have been measured and calibrated.

### Open the RViz mirror manually

In normal mode, the workbench publishes `/tbd6_transfer/joint_states`. The physical-to-simulation live mirror and playback also drive Gazebo's active controllers. MoveIt mode uses `/left_teach_controller/joint_trajectory`, `/right_teach_controller/joint_trajectory`, and `/gripper_controller/joint_trajectory`. Manual teaching mode uses `/arm_teach_controller/commands` and `/gripper_controller/commands`. Gazebo updates `/joint_states`, which makes the main RViz model follow automatically. The standalone mirror RViz can still be launched with these publishers:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
ros2 run robot_state_publisher robot_state_publisher --ros-args \
  -r __ns:=/tbd6_transfer -p publish_frequency:=60.0 \
  -p robot_description:="$(xacro "$PWD/models/urdf/tbd6.urdf.xacro" mesh_prefix:="$PWD/models/meshes")" \
  -r /tf:=/tbd6_transfer/tf -r /tf_static:=/tbd6_transfer/tf_static
```

In another terminal, enter the same directory and start RViz. Select live mirror or playback, then update the pose with a frame:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
rviz2 -d tbd6_moveit_config/transfer.rviz --ros-args \
  -r /tf:=/tbd6_transfer/tf -r /tf_static:=/tbd6_transfer/tf_static
```

### Offline launch and feature tests

Launch the offline workbench from the repository root to inspect saved trajectories, segment playback, and curves. Offline mode does not start ROS 2 DDS or listen on workstation ports.

```bash
bash gui/run.sh --offline
QT_QPA_PLATFORM=offscreen bash -c 'source /opt/ros/humble/setup.bash && cd gui && python3 -m unittest -v test_transfer_offline test_cspace_monitor'
```

### Synchronized motion panel

This workflow is retained for integration after calibration. Target points use sampled frame indices. The current point updates only after both arm poses pass validation. During linked execution, tracking error is calculated from the most recently sent target and physical feedback. Sustained error above the threshold stops command output and requests that the workstation software stop.

The four status checks are:

- TCP link: whether the workstation is connected
- Control enabled: the status bit reported by the workstation
- Started: whether the controller is running
- Both-arm pose: whether each simulated and physical joint angle differs by no more than 1 degree

The operation controls are **Align Simulation**, **Go to Start Position**, **Home**, **Previous Node**, **Next Node**, and **Stop**.

## 5. Environment Isolation

The simulation uses a separate ROS domain and Gazebo port to avoid conflicts with other ROS applications:

- ROS domain: `87`
- Gazebo port: `11452`

Set these before inspecting topics from another terminal:

```bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
```

## 6. Project Layout

- `gui/` — teaching interface
  - `teach_gui.py` — main window, recording, states, and trajectory library
  - `teach_session.py` — ROS interaction, planning, execution, and playback
  - `preflight.py` — synchronized motion panel, status checks, and controls
  - `sim_to_real.py` — workstation relay and feedback decoding
  - `cspace_monitor.py` — CSPACE direct connection, recording, and diagnostics
  - `cspace_protocol.py` — CSPACE status frames and trajectory preflight
  - `curve_page.py` — physical dual-arm feedback curves and recording playback
  - `realtime_push.py` — position-frame packing and push thread
  - `oplog.py` — operation log
  - `run.sh` — GUI launcher
- `scripts/` — simulation launch scripts
  - `gz_moveit_start.sh` — MoveIt teaching entry point
  - `gz_teach_start.sh` — slider-control entry point
  - `internal/` — internal tools
    - `gz_teach_model.py` — generates the scene, URDF, and controller configuration
    - `gz_teach_scene.py` — MoveIt scene synchronization and trajectory recording
    - `gz_teach_bridge.py` — forwards slider commands to controllers
    - `gravity_numpy.py` — forward kinematics and gravity torque calculations
- `tbd6_moveit_config/` — MoveIt configuration
  - `tbd6.srdf` — planning groups for left arm, right arm, both arms, and both grippers
  - `moveit_controllers.yaml` — controller mapping
  - `joint_limits.yaml` — joint limits
  - `kinematics.yaml` — kinematics solver
  - `moveit.rviz` — RViz layout
  - `tbd6_move_group.launch.py` — MoveIt move_group launch parameters
- `models/` — robot and valve models
  - `urdf/` — URDF and Xacro files
    - `tbd6.urdf.xacro` — main robot description
    - `arm_macro.xacro` — per-joint definitions
    - `valve_low.urdf` — valve
    - `valve_macro.xacro` — valve macro
    - `origin/` — expanded original URDF files
  - `meshes/` — visual and collision meshes
    - `visual/` — visual meshes
    - `collision/` — collision meshes
    - `variants/` — two valve-stand heights
  - `params/` — mass, inertia, and geometry parameters

## 7. Scene Contents

- Ground plane
- Work table
- Dual-arm robot with 12 joints and 4 gripper fingers, each with a 0–10 mm range
- Shut-off valve with a freely rotating handwheel
- Valve stand available in two heights

## 8. Operation Logs

On GUI startup, `out/gui-ops.log` is cleared and rewritten. It records:

- Every button click
- Motion start, end, and duration
- Planning and execution results
- Failure reasons

Check this file first when troubleshooting.

## 9. Notes

- First startup is slow because models take about 60 seconds to load. Do not launch it repeatedly.
- Playback timestamps are relative to each segment's start, not absolute time over the full trajectory.
- Gripper opening and closing are controlled only by the RViz gripper planning group; trajectory playback does not change gripper state.
- Sequential state execution reuses each saved path segment instead of planning it again.

## 10. Troubleshooting

**Gazebo does not open:**

- Run `pkill -x gzserver`, then start the launch script again.
- Check whether port `11452` is already in use.

**Colored arrows do not appear in RViz:**

- Make sure the MotionPlanning panel is enabled.
- Make sure a Planning Group is selected.

**Startup reports that xacro cannot be found:**

- Install `ros-humble-xacro`.

**Joints do not follow the sliders:**

- Make sure you launched `gz_teach_start.sh`, not MoveIt mode.

**Trajectory playback reports “Go to the recording start state”:**

- The current pose is too far from the trajectory's start pose.
- Use **Go to Start Position** to return to the starting pose first.
