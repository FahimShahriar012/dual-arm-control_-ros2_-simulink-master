# TBD6 双臂拧阀门仿真

ROS 2 + Gazebo Classic + MoveIt 2 搭建的双臂机器人拧截止阀仿真环境。
包含模型、控制器配置、启动脚本、示教 GUI，以及可选的虚实迁移下行通道。

## 一、环境要求

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Classic 11
- MoveIt 2
- Python 3.10 及以上

Python 依赖：

```bash
sudo apt install -y python3-numpy python3-scipy python3-yaml python3-pyqt5 python3-openpyxl
```

ROS 与 MoveIt 依赖：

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

## 二、部署

1. 克隆仓库

```bash
git clone https://github.com/FahimShahriar012/dual-arm-control_-ros2_-simulink-master.git DualArm-Sim
cd DualArm-Sim
```

2. 加载 ROS 环境

```bash
source /opt/ros/humble/setup.bash
```

3. 授予脚本执行权限

```bash
chmod +x scripts/*.sh gui/run.sh
```

仿真和 GUI 可从本仓库直接启动。GUI 自带 CSPACE 反馈帧解析和轨迹预检所需的协议代码。连接实物时，ROS 直连服务与控制器固件需另行部署。

## 三、运行模式

### 模式一：MoveIt 示教

在 RViz 里拖末端执行器、规划、执行。

```bash
bash scripts/gz_moveit_start.sh
```

启动后打开三个窗口：
- Gazebo 三维场景
- RViz 规划界面
- 终端日志

首次启动需等待约 60 秒，模型与控制器加载较慢。

### 模式二：滑块控制

用滑块直接拖每个关节和夹爪。

```bash
bash scripts/gz_teach_start.sh
```

无界面模式，只跑物理和话题，不弹窗：

```bash
bash scripts/gz_teach_start.sh --headless
```

### 关闭

```bash
pkill -x rviz2; pkill -x gzclient; pkill -x gzserver
```

## 四、示教 GUI

启动仿真后，另开一个终端：

```bash
bash gui/run.sh
```

从仓库根目录运行 `python3 gui/install_shortcut.py`，可在应用菜单中添加「TBD6 双臂虚实迁移」。移动检出目录后重新运行安装命令，更新快捷方式路径。

### 主界面功能

录制：
- 开始录制，仿真运动过程按 90 毫秒间隔采样
- 结束录制，生成采样序列

状态管理：
- 保存当前姿态为状态点，可选择附带领先规划路径
- 状态点按顺序串联成轨迹
- 顺序执行状态，逐段复用保存的路径

轨迹库：
- 保存命名轨迹，供后续调用
- 沿原轨迹正向或反向播放

### 虚实迁移工作台

默认入口显示「虚实迁移」「曲线」「CSPACE 直连」三页，底部停止控件固定。
内置预览采用项目 URDF 关节定义和简化实体网格（`models/meshes/preview`，共 4,111 个三角面）绘制底座、双臂和夹爪，左臂蓝色、右臂绿色，夹爪随手指关节开合。3D 预览默认不显示，主窗口只保留操作区域；可在设置中勾选「显示 3D 预览（独立窗口）」，勾选后新建独立窗口显示 3D 模型。
左键拖动可 360° 水平旋转并俯仰到上下方，竖轴保持朝上。滚轮缩放。
左上角按钮显示当前数据源：实时时按方向显示「实时镜像」（跟随最新实物反馈）或「仿真实时」（跟随最新 Gazebo 状态），点击切到「录制回放」；回放时拖动时间轴、逐帧或播放只查看当前轨迹，再点回到实时。录制或联动执行中该按钮禁用。

- **目标点**　「打开文件」「保存文件」「另存为」读写同一份 `teach-*.json` 示教会话。`states` 保存的机械臂姿态和 `nodes` 轨迹目标点合并为一个列表；当前轨迹来自 `samples`。点「保存当前姿态」添加姿态目标，点「标记当前帧」在当前轨迹上加目标点；点「运行到目标点」按轨迹连续播放，或对纯姿态目标执行规划运动。
- **轨迹库**　同一会话文件的 `library` 保存多条轨迹，可存入、载入、播放和删除；不再使用单独的 `transfer/` 轨迹文件和目录。
- **示教录制**　「开始录制」在 `仿真 → 实物` 下由 Gazebo 采样，在 `实物 → 仿真` 下由实物反馈逐帧写入同一份 `samples`。「结束并保存」写回会话文件。工作站中继提供夹爪状态时，会话同时记录夹爪开合。
- **回放与运行**　时间轴可逐帧、全程或播放到下一目标点；回放按原始时间戳发布每帧姿态。反馈间隔超过 150 ms 时标记异常，播放停在缺口前。联动检查仍使用同一份轨迹的 `nodes` 目标点和 `samples`，原件轨迹文件可直接用于「仿真 → 实物」逐点运动。
- **曲线**　点「左臂」或「右臂」切换，每臂同时显示 J1–J6 六个窗口。各图和顶部按钮可切换角度、速度、估算力矩。时间窗以 ms 设置，重启后恢复。点「打开记录」读取直连录制的 `joint_feedback.csv`，点「返回实时」继续看实时反馈。
- **CSPACE 直连**　默认优先订阅 ROS 2 的 `/cspace/telemetry`，没有新鲜 ROS 反馈时尝试控制器 TCP `26101` 只读旁路，反馈失效时通过 SSH 查询工件及进程。直连页和曲线页共用「录制数据」，文件保存到 `~/.local/share/tbd6-monitor/records/`。结束录制后生成 CSV 和 Excel。

固定 ELF 模式下，TCP 旁路仅供查看反馈。直连页的运动入口需要 ROS 直连服务和 CSP 候选固件。选择「旧协议 · 独占 UDP」时使用控制网口 `192.168.1.2` 和 UDP `25250`。旧协议监听与 ROS 实机服务、官方上位机互斥。

使用 `bash gui/run.sh --relay` 可切换到旧工作站中继。将监听地址设为 Swift 的局域网 IPv4，工作站中继向该地址的 TCP `25251` 建连。显式的 `--swift-bind`、`--swift-port` 和 `--workstation` 参数优先于历史设置。跟踪偏差和持续时间完成实测定标前，中继下行保持禁用。

### 手动打开 RViz 镜像

工作台在正常模式下发布 `/tbd6_transfer/joint_states`。实物→仿真实时镜像和回放同时驱动 Gazebo 当前活动控制器：MoveIt 模式走 `/left_teach_controller/joint_trajectory`、`/right_teach_controller/joint_trajectory`、`/gripper_controller/joint_trajectory`；手动示教模式走 `/arm_teach_controller/commands`、`/gripper_controller/commands`。Gazebo 更新 `/joint_states` 后主 RViz 模型自动跟随。独立镜像 RViz 仍可使用以下发布器。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
ros2 run robot_state_publisher robot_state_publisher --ros-args \
  -r __ns:=/tbd6_transfer -p publish_frequency:=60.0 \
  -p robot_description:="$(xacro "$PWD/models/urdf/tbd6.urdf.xacro" mesh_prefix:="$PWD/models/meshes")" \
  -r /tf:=/tbd6_transfer/tf -r /tf_static:=/tbd6_transfer/tf_static
```

从另一终端进入同一目录并打开 RViz。加载后选实时镜像或回放一帧更新姿态。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
rviz2 -d tbd6_moveit_config/transfer.rviz --ros-args \
  -r /tf:=/tbd6_transfer/tf -r /tf_static:=/tbd6_transfer/tf_static
```

### 离线启动及功能测试

从仓库根目录启动离线工作台，支持查看已存轨迹、分段回放和曲线。离线入口不启动 ROS 2 DDS，不监听工作站端口。

```bash
bash gui/run.sh --offline
QT_QPA_PLATFORM=offscreen bash -c 'source /opt/ros/humble/setup.bash && cd gui && python3 -m unittest -v test_transfer_offline test_cspace_monitor'
```

### 同步运动窗口

此流程保留用于后续定标后的联调。目标点以采样帧索引为准，只有两侧姿态核对通过后才更新当前点。联动中使用最近已发送目标与实物反馈计算跟踪误差，持续超差时停止下发并请求工作站软件停止。

状态检查四项：
- TCP 链接，工作站是否连入
- 已启用控制，工作站回传的状态位
- 已启动，控制器是否处于运行态
- 双臂姿态，仿真与实物各关节角差是否在 1° 内

操作区：
- 仿真对齐、到达初始位置、归零、上一个节点、下一个节点、停止

## 五、环境隔离

仿真使用独立域名与端口，避免与其它 ROS 程序冲突。

- ROS 域 87
- Gazebo 端口 11452

外部查看话题前需设置：

```bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
```

## 六、目录说明

- gui 示教界面
  - teach_gui.py 主窗口，录制、状态、轨迹库
  - teach_session.py ROS 交互层，规划、执行、回放
  - preflight.py 同步运动窗口，状态检查与操作
  - sim_to_real.py 工作站中继与反馈解码
  - cspace_monitor.py CSPACE 直连、录制和状态诊断
  - cspace_protocol.py CSPACE 状态帧与轨迹预检
  - curve_page.py 双臂实物反馈曲线与录制回放
  - realtime_push.py 位置帧打包与推送线程
  - oplog.py 操作日志
  - run.sh 启动脚本
- scripts 启动脚本
  - gz_moveit_start.sh MoveIt 示教入口
  - gz_teach_start.sh 滑块模式入口
  - internal 内部工具
    - gz_teach_model.py 生成场景、URDF、控制器配置
    - gz_teach_scene.py MoveIt 场景同步、轨迹记录
    - gz_teach_bridge.py 滑块到控制器的转发
    - gravity_numpy.py 正解与重力矩计算
- tbd6_moveit_config MoveIt 配置
  - tbd6.srdf 规划组定义，含左右臂、双臂、左右夹爪
  - moveit_controllers.yaml 控制器映射
  - joint_limits.yaml 关节限位
  - kinematics.yaml 运动学求解器
  - moveit.rviz RViz 布局
  - tbd6_move_group.launch.py move_group 启动参数
- models 模型
  - urdf URDF 与 Xacro
    - tbd6.urdf.xacro 机器人主文件
    - arm_macro.xacro 逐关节定义
    - valve_low.urdf 阀门
    - valve_macro.xacro 阀门宏
    - origin 展开后的原始 URDF
  - meshes 网格
    - visual 视觉网格
    - collision 碰撞网格
    - variants 阀门支架两种高度
  - params 质量、惯量、几何参数

## 七、场景内容

- 地面
- 工作台
- 双臂机器人，12 个关节加 4 个夹爪指，行程 0 到 10 毫米
- 截止阀，手轮可被动旋转
- 阀门支架，两种高度可选

## 八、操作日志

GUI 启动时自动清空并写入 `out/gui-ops.log`。

记录内容：
- 每个按钮点击
- 每次运动起止与耗时
- 规划与执行结果
- 失败原因

排查问题时先看这个文件。

## 九、注意事项

- 首次启动慢，模型加载约需 60 秒，不要重复启动
- 轨迹回放的时间戳是相对本段起点，不是全程绝对时间
- 夹爪开合只由 RViz 的夹爪规划组控制，回放轨迹不会改变夹爪状态
- 顺序执行状态时逐段复用保存的路径，不重新规划

## 十、故障排查

Gazebo 窗口起不来：
- 先 `pkill -x gzserver`，再重跑启动脚本
- 检查 11452 端口是否被占用

RViz 里没有彩色箭头：
- 确认 MotionPlanning 面板已勾选
- 确认 Planning Group 已选择

启动后终端报找不到 xacro：
- 补装 `ros-humble-xacro`

关节不跟随滑块：
- 确认运行的是 `gz_teach_start.sh`，不是 MoveIt 模式

轨迹回放报「Go to the recording start state」：
- 当前位置与轨迹起点偏差过大
- 用「到达初始位置」先归位
