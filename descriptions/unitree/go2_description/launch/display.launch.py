from launch import LaunchDescription
from launch_ros.actions import Node
import os
import xacro
# 封装终端指令相关类-------------------
# from launch.actions import ExecuteProcess
# from launch.substitutions import FindExecutable
# 参数声明与获取--------------------
# from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
# 文件包含相关--------------------
# from launch.actions import IncludeLaunchDescription
# from launch.launch_description_sources import PythonLaunchDescriptionSource
# 获取功能报下share目录路径--------------------
from ament_index_python.packages import get_package_share_directory
# 分组相关--------------------
# from launch_ros.actions import PushRosNamespace
# from launch.actions import GroupAction
# 事件相关--------------------
# from launch.event_handlers import OnProcessStart, OnProcessExit
# from launch.actions import ExecuteProcess, RegisterEventHandler, LogInfo



package_description = "go2_description"
# def process_xacro():
#     # 获取package_description的路径
#     pkg_path = os.path.join(get_package_share_directory(package_description))
#     urdf_file = os.path.join(pkg_path, 'urdf', 'robot.urdf')
#     # 使用xacro处理urdf文件
#     robot_description_config = ParameterValue(Command(['xacro ', urdf_file]))
#     return robot_description_config
def process_xacro():
    pkg_path = os.path.join(get_package_share_directory(package_description))
    xacro_file = os.path.join(pkg_path, 'xacro', 'robot.xacro')
    robot_description_config = xacro.process_file(xacro_file)
    return robot_description_config.toxml()
def generate_launch_description():

    robot_description = process_xacro()

    # robot_state_publisher 加载机器人urdf文件
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{
                "robot_description": robot_description
            }],

    )
    # joint_state_publisher 发布机器人关节状态
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
    )

    return LaunchDescription([
        robot_state_publisher,
        joint_state_publisher,
    ])