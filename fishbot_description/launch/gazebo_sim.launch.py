import launch
import launch_ros

from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # 获取功能包的share路径
    urdf_package_path = get_package_share_directory('fishbot_description')
    default_xacro_path = os.path.join(urdf_package_path,'urdf','fishbot/fishbot.urdf.xacro')   # 拼接路径
    # default_rviz_config_path = os.path.join(urdf_package_path,'config','display_robot_model.rviz')
    default_gazebo_config_path = os.path.join(urdf_package_path,'world','custom_room.world')



    # 声明一个urdf目录的参数，方便修改
    action_declare_arg_mode_path = launch.actions.DeclareLaunchArgument(
        name = 'model',default_value = str(default_xacro_path),description = '加载的模型文件路径'
        # 将 first_robot.urdf 中的内容保存在model中
    )

    # 通过文件路径，获取内容，并转换成参数值对象，以供传入 robot_state_publisher
    command_result = launch.substitutions.Command(['xacro ', launch.substitutions.LaunchConfiguration('model')])  # 读取并打印 model 中的所有内容
    robot_description_value = launch_ros.parameter_descriptions.ParameterValue(command_result,value_type = str) # 将所有内容当成str对待

    # 静态 TF 的提供
    action_robot_state_publisher = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description':robot_description_value}]
    )

    # launch中包含 gazebo 的 launch 路径
    action_launch_gazebo = launch.actions.IncludeLaunchDescription(
        # 获取 gazebo 的 launch 路径
        launch.launch_description_sources.PythonLaunchDescriptionSource(
            [get_package_share_directory('gazebo_ros'),'/launch','/gazebo.launch.py']
        ),
        # 传递参数 = world名 详细日志模式（打印报错）
        launch_arguments=[('world',default_gazebo_config_path),('verbose','true')]
    )

    # 获取 URDF 数据，通过服务请求发送给 gazebo
    action_spawn_entity = launch_ros.actions.Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic','/robot_description','-entity','fishbot']
        # 3D模型的话题  实体命名
    )

    # 自动化执行终端中的命令：加载和激活控制器
    action_load_joint_state_controller = launch.actions.ExecuteProcess(
        cmd='ros2 control load_controller fishbot_joint_state_broadcaster --set-state active'.split(" "),
        output='screen'
    )

    # action_load_effort_controller = launch.actions.ExecuteProcess(
    #     cmd='ros2 control load_controller fishbot_effort_controller --set-state active'.split(" "),
    #     output='screen'
    # )

    action_load_diff_driver_controller = launch.actions.ExecuteProcess(
        cmd='ros2 control load_controller fishbot_diff_drive_controller --set-state active'.split(" "),
        output='screen'
    )

    # action_rviz_node = launch_ros.actions.Node(
    #     package='rviz2',
    #     executable='rviz2',
    #     arguments=['-d', default_rviz_config_path]  # 启动该路径的节点
    # )

    return launch.LaunchDescription([
        action_declare_arg_mode_path,
        action_robot_state_publisher,
        action_launch_gazebo,
        action_spawn_entity,
        launch.actions.RegisterEventHandler(
            # 等待某个特定进程结束后再执行某个进程
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=action_spawn_entity,
                on_exit=[action_load_joint_state_controller],
            )
        ),
        launch.actions.RegisterEventHandler(
            # 等待某个特定进程结束后再执行某个进程
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=action_load_joint_state_controller,
                on_exit=[action_load_diff_driver_controller],
            )
        ),
        # action_rviz_node,
    ])