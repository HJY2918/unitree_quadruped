import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

package_description = "go2_description"


def process_xacro():
    pkg_path = os.path.join(get_package_share_directory(package_description))
    xacro_file = os.path.join(pkg_path, 'xacro', 'robot.xacro')
    # 使用 xacro.process_file 函数来解析xacro文件并生成URDF（统一机器人描述格式）
    robot_description_config = xacro.process_file(xacro_file)
    # toxml() 方法将解析后的xacro内容转换为XML格式的字符串，通常这个字符串会被传递到ROS的参数服务器中，用于启动机器人描述。
    return robot_description_config.toxml()


def generate_launch_description():
    # rviz config file for visualization
    rviz_config_file = os.path.join(get_package_share_directory(package_description), "config", "visualize_urdf.rviz")

    # 机器人描述文件
    robot_description = process_xacro()

    # 机器人控制器配置文件
    robot_controllers = PathJoinSubstitution(
        [
            FindPackageShare(package_description),
            "config",
            "robot_control.yaml",
        ]
    )


    controller_manager = Node(
        package="controller_manager",  # 包名，指定为 `controller_manager`
        executable="ros2_control_node",   # 可执行文件，`ros2_control_node` 用于运行ROS 2控制器
        parameters=[robot_controllers], # 参数，传递包含控制器配置的`robot_controllers`参数文件
        output="both", # 输出配置，输出到终端和日志文件
        # humble版本必须添加以下参数
        remappings=[
            ("~/robot_description", "/robot_description"), # 话题重映射，将本地的 ~/robot_description 话题映射到全局 /robot_description 话题
        ],
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher', # 这个节点会读取机器人URDF描述并发布TF变换，用于机器人各个部件之间的相对位姿信息。
        name='robot_state_publisher', # 定义节点名称
        parameters=[
            {
                'publish_frequency': 20.0, # 发布机器人的TF变换频率，每秒发布20次
                'use_tf_static': True,  # 用于发布静态变换
                'robot_description': robot_description, # 机器人描述，传递之前生成的URDF文件
                'ignore_timestamp': True # 忽略时间戳，不使用时间戳。这在某些仿真环境或数据流中非常有用。
            }
        ],
    )

    joint_state_publisher = Node(
        package="controller_manager",
        executable="spawner",
        # arguments传递命令行参数,这里传递了两个参数：joint_state_broadcaster 和 --controller-manager /controller_manager
        arguments=["joint_state_broadcaster",
                   "--controller-manager", "/controller_manager"],
    )

    imu_sensor_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["imu_sensor_broadcaster",
                   "--controller-manager", "/controller_manager"],
    )

    unitree_guide_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["unitree_guide_controller", "--controller-manager", "/controller_manager"],
    )
    
    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz_ocs2',
        output='screen',
        arguments=["-d", rviz_config_file]
    )

    return LaunchDescription([
        rviz2,
        robot_state_publisher,
        controller_manager,
        joint_state_publisher,
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_state_publisher,
                on_exit=[imu_sensor_broadcaster, unitree_guide_controller],
            )
        ),
    ])
