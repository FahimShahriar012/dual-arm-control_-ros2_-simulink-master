#!/usr/bin/env python3
"""起 MoveIt2 的 move_group，接我们已有的 Gazebo + ros2_control。

前置：
  1) Gazebo 已起，且 tbd6_ctrl.urdf 已 spawn（含 ros2_control 插件）
  2) arm_trajectory_controller 与 joint_state_broadcaster 已加载
用法：
  ros2 launch <本文件>   或   python3 本文件
"""
import os
import yaml
from launch import LaunchDescription
from launch_ros.actions import Node

CFG = os.path.dirname(os.path.realpath(__file__))
URDF_PATH = os.environ.get('TBD6_MOVEIT_URDF', '/home/ty/DualArmRobot/tmp_gz/tbd6_ctrl_rviz.urdf')


def load(name):
    with open(os.path.join(CFG, name), encoding='utf-8') as f:
        return yaml.safe_load(f)


def teaching_controllers():
    names = ['left_teach_controller', 'right_teach_controller', 'gripper_controller']
    controllers = {'controller_names': names}
    for side, name in zip(('left', 'right'), names[:2]):
        controllers[name] = {'type': 'FollowJointTrajectory', 'action_ns': 'follow_joint_trajectory',
                             'default': True, 'joints': [f'{side}_j{i}' for i in range(1, 7)]}
    # 教学夹爪通过感知接触的 FollowJointTrajectory 接口执行开合。
    controllers['gripper_controller'] = {
        'type': 'FollowJointTrajectory', 'action_ns': 'grasp_trajectory',
        'default': True,
        'joints': [f'{side}_finger_{i}_slide' for side in ('left', 'right') for i in (1, 2)]}
    return {'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager',
            'moveit_simple_controller_manager': controllers}


def generate_launch_description():
    urdf = open(URDF_PATH, encoding='utf-8').read()
    srdf = open(os.path.join(CFG, 'tbd6.srdf'), encoding='utf-8').read()

    params = [
        {'robot_description': urdf},
        {'robot_description_semantic': srdf},
        {'robot_description_kinematics': load('kinematics.yaml')},
        {'robot_description_planning': load('joint_limits.yaml')},
        teaching_controllers() if os.environ.get('TBD6_MOVEIT_TEACH') else load('moveit_controllers.yaml'),
        {'planning_pipelines': {'pipeline_names': ['ompl'],
                                'default_planning_pipeline': 'ompl'}},
        {'ompl': {'planning_plugin': 'ompl_interface/OMPLPlanner',
                  'request_adapters': 'default_planner_request_adapters/AddTimeOptimalParameterization '
                                      'default_planner_request_adapters/ResolveConstraintFrames '
                                      'default_planner_request_adapters/FixWorkspaceBounds '
                                      'default_planner_request_adapters/FixStartStateBounds '
                                      # FixStartStateCollision 已移除：起点处于碰撞时
                                      # 让它自己"推"出碰撞的方向不受控，撤离阀门场景下
                                      # 可能推得更深。现在起点碰撞直接判规划失败。
                                      'default_planner_request_adapters/FixStartStatePathConstraints',
                  'start_state_max_bounds_error': 0.1}},
        {'trajectory_execution': {'allowed_execution_duration_scaling': 3.0,
                                  'allowed_goal_duration_margin': 5.0,
                                  'allowed_start_tolerance': 0.25}},
        {'use_sim_time': True},
        {'publish_planning_scene': True},
        {'publish_geometry_updates': True},
        {'publish_state_updates': True},
        {'publish_transforms_updates': True},
    ]

    return LaunchDescription([
        Node(package='moveit_ros_move_group', executable='move_group',
             output='screen', parameters=params)
    ])