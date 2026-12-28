"""GUI 全局宏定义与超时阈值集中配置（相当于头文件）。"""

# ---- CSPACE / ROS 反馈与断线超时阈值 ----
FEEDBACK_TIMEOUT_S = 1.0                                # 未收到 CSPACE/ROS 反馈判定超时（s）
FEEDBACK_TIMEOUT_NS = round(FEEDBACK_TIMEOUT_S * 1e9)   # 同上（ns，1_000_000_000）
FEEDBACK_TIMEOUT_LABEL = (
    f"{FEEDBACK_TIMEOUT_S:g} s"
    if FEEDBACK_TIMEOUT_S >= 1.0
    else f"{round(FEEDBACK_TIMEOUT_S * 1000)} ms"
)
FEEDBACK_FRESH_S = FEEDBACK_TIMEOUT_S                   # UI 状态刷新判定反馈新鲜阈值（s）
ROS_FALLBACK_TIMEOUT_S = FEEDBACK_TIMEOUT_S             # ROS 断连切换 TCP 只读旁路阈值（s）
ROS_ACTION_DROP_TIMEOUT_S = FEEDBACK_TIMEOUT_S          # ROS 动作服务掉线判定超时（s）
MODE_SWITCH_FEEDBACK_TIMEOUT_S = FEEDBACK_TIMEOUT_S     # 自动切模式期间反馈中断阈值（s）
MODE_SWITCH_TOTAL_TIMEOUT_S = 12.0                      # 自动切 PT / 切位置保持总超时（s）
TAIL_MERGE_WINDOW_NS = 150_000_000                      # 末帧过近合并窗口（150 ms）

# ---- 目标点与轨迹对齐阈值 ----
NEAR_WAYPOINT_DEG = 2.0                                 # 目标点标绿与邻近判定阈值（°）
FW_ALIGN_DEG = 0.18                                     # 固件 FW_START=0.2° 轨迹切片起点微调阈值（°）
STAGE_SETTLE_DELAY_MS = 150                             # 对准起点/回起点后衔接下一段切片缓冲延时（ms）
