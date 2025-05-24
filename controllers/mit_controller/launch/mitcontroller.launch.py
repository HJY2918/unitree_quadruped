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


# # 定义第一个节点，使用参数
#     node1 = Node(
#         package='your_package_name',  # 包名
#         executable='your_node_executable',  # 可执行文件名
#         name='your_node_name',  # 节点名称
#         output='screen',  # 输出到屏幕
#         parameters=[{'use_sim_time': use_sim_time}]  # 设置参数
#     )

def launch_setup(context, *args, **kwargs):
    # package_description = context.launch_configurations['pkg_description']
    # 获取package_description的路径
    pkg_path = os.path.join(get_package_share_directory(package_description))

    # 获取机器人urdf描述的robot.xacro文件的路径
    xacro_file = os.path.join(pkg_path, 'xacro', 'robot.xacro')
    # 将机器人的描述文件转换为.xml格式
    robot_description = xacro.process_file(xacro_file).toxml()

    # 获取rviz配置文件的路径
    rviz_config_file = os.path.join(get_package_share_directory(package_description), "config", "visualize_urdf.rviz")

    # 创建rviz节点
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz_ocs2',
        output='screen', # 输出到屏幕
        arguments=["-d", rviz_config_file] # RVIZ的命令行参数，表示加载配置文件，等价于在终端运行：rviz2 -d <rviz_config_file>
    )

    # 创建robot_state_publisher节点
    robot_state_publisher = Node(
        package='robot_state_publisher',    # 节点所在 ROS 2 包名
        executable='robot_state_publisher', # 要执行的程序名
        name='robot_state_publisher',       # 节点名字
        parameters=[                        # 参数列表，传递给节点的配置
            {
                'publish_frequency': 20.0,                  # TF 发布频率，单位 Hz
                'use_tf_static': True,                      # 是否使用静态 TF    
                'robot_description': robot_description,     # 机器人描述，一般是 URDF XML 字符串
                'ignore_timestamp': True                    # 是否忽略消息时间戳
            }
        ],
    )

    # 获取robot_control.yaml参数文件的路径
    robot_controllers = PathJoinSubstitution(
        [
            FindPackageShare("mit_controller"),  # 包名
            "config",
            "robot_control.yaml",
        ]
    )
    # 创建controller_manager节点
    controller_manager = Node(
        package="controller_manager",       # 节点所属的ROS2包
        executable="ros2_control_node",     # 要执行的程序，可理解为控制器管理器主进程
        parameters=[robot_controllers],     # 传入的参数，一般是一个包含控制器配置的字典或yaml文件路径
        output="both",                      # 输出到屏幕和日志文件  
        remappings=[
            ("~/robot_description", "/robot_description"),  
        ],
    )
    # remappings把节点内部的 ~robot_description（节点私有命名空间下的参数）映射到全局 /robot_description，保证所有节点读取同一个机器人描述。


    # 创建joint_state_publisher节点
    joint_state_publisher = Node(
        package="controller_manager",           # 这是 ROS2 控制器管理器的包
        executable="spawner",                   # spawner 是用来加载/启动控制器的工具
        arguments=["joint_state_broadcaster",   # 要启动的控制器名字
                   "--controller-manager", "/controller_manager"],  # 指定控制器管理器节点的名称或命名空间
    )

    # 创建imu_sensor_broadcaster节点
    imu_sensor_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["imu_sensor_broadcaster",
                   "--controller-manager", "/controller_manager"],
    )

    # 创建mit_controller节点
    mit_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["mit_controller", 
                   "--controller-manager", "/controller_manager"],
    )

    # 返回节点列表
    return [
        rviz,
        robot_state_publisher,
        controller_manager,
        joint_state_publisher,
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_state_publisher,
                on_exit=[imu_sensor_broadcaster],
            )
        ),
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=imu_sensor_broadcaster,
                on_exit=[mit_controller],
            )
        ),
    ]


def generate_launch_description():
    # 声明一个名为pkg_description的启动参数，默认值为go2_description，描述为机器人描述的包
    pkg_description = DeclareLaunchArgument(
        'pkg_description',
        default_value='go2_description',
        description='package for robot description'
    )

    # 返回一个启动描述，包含pkg_description和launch_setup函数
    return LaunchDescription([
        pkg_description,
        OpaqueFunction(function=launch_setup),
    ])
