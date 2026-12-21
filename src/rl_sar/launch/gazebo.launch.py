import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
# from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, TextSubstitution, Command, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    rname = LaunchConfiguration("rname")
    # Optional FTNet/contact experiment hook. Leave commented for the clean
    # default deployment unless run_foot_contact_bridge.py is included.
    # enable_foot_contact_bridge = LaunchConfiguration("enable_foot_contact_bridge")
    # foot_contact_threshold = LaunchConfiguration("foot_contact_threshold")
    # foot_contact_debug = LaunchConfiguration("foot_contact_debug")

    # world:=earth|hurdle|stairs. depth_camera:=true uses urdf/go2_depth_camera.xacro: a depth camera at the
    # depth student's training mount (0.30 m ahead of and 0.10 m above the base origin, camera_pitch_deg down,
    # default 15) that publishes like the real D435i over USB 2 (240 x 136, fx = fy = 121.5, 30 Hz, 32FC1 m)
    # on /d435i_sim/camera/depth/image_raw and /d435i_sim/camera/depth/camera_info. That xacro must stay free
    # of comments, quotes and remapping rules: gazebo_ros2_control passes the whole robot description as a
    # command-line parameter, and an apostrophe or ":=" there breaks its parsing (the robot then stays limp).
    wname = LaunchConfiguration("world")
    depth_camera = LaunchConfiguration("depth_camera")
    camera_pitch_deg = LaunchConfiguration("camera_pitch_deg")
    robot_name = ParameterValue(Command(["echo -n ", rname]), value_type=str)
    ros_namespace = ParameterValue(Command(["echo -n ", "/", rname, "_gazebo"]), value_type=str)
    gazebo_model_name_value = Command(["echo -n ", rname, "_gazebo"])
    gazebo_model_name = ParameterValue(gazebo_model_name_value, value_type=str)

    plain_xacro = [
        Command(["echo -n ", Command(["ros2 pkg prefix ", rname, "_description"])]),
        "/share/", rname, "_description/xacro/robot.xacro",
    ]
    camera_xacro = os.path.join(get_package_share_directory("rl_sar"), "urdf", "go2_depth_camera.xacro")
    robot_description = ParameterValue(
        Command([
            "xacro ",
            PythonExpression(["'", camera_xacro, "' if '", depth_camera, "' == 'true' else '"] + plain_xacro + ["'"]),
            " camera_pitch_deg:=", camera_pitch_deg,
        ]),
        value_type=str
    )

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("gazebo_ros"), "launch", "gazebo.launch.py")
        ),
        launch_arguments={
            # "verbose": "true",
            # "pause": "true",  # Not Available
            "world": [os.path.join(get_package_share_directory("rl_sar"), "worlds", ""), wname, ".world"],
        }.items(),
    )

    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-topic", "/robot_description",
            "-entity", gazebo_model_name_value,
            "-z", "1.0",
        ],
        output="screen",
    )

    joint_state_broadcaster_node = Node(
        package="controller_manager",
        executable='spawner.py' if os.environ.get('ROS_DISTRO', '') == 'foxy' else 'spawner',
        arguments=["joint_state_broadcaster"],
        output="screen",
    )

    robot_joint_controller_node = Node(
        package="controller_manager",
        executable='spawner.py' if os.environ.get('ROS_DISTRO', '') == 'foxy' else 'spawner',
        arguments=["robot_joint_controller"],
        output="screen",
    )

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        parameters=[{
            'deadzone': 0.1,
            'autorepeat_rate': 0.0,
        }],
    )

    param_node = Node(
        package="demo_nodes_cpp",
        executable="parameter_blackboard",
        name="param_node",
        parameters=[{
            "robot_name": robot_name,
            "gazebo_model_name": gazebo_model_name,
        }],
    )

    # foot_contact_bridge_node = Node(
    #     package="rl_sar",
    #     executable="run_foot_contact_bridge.py",
    #     name="foot_contact_bridge",
    #     output="screen",
    #     condition=IfCondition(enable_foot_contact_bridge),
    #     arguments=[
    #         "--threshold", foot_contact_threshold,
    #         "--debug", foot_contact_debug,
    #     ],
    # )

    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="earth", description="Gazebo world: earth, hurdle or stairs"),
        DeclareLaunchArgument("depth_camera", default_value="false",
                              description="true: add the depth student's camera (publishes /d435i/depth/*)"),
        DeclareLaunchArgument("camera_pitch_deg", default_value="15.0",
                              description="Depth camera pitch below the base x axis (with depth_camera:=true)"),
        DeclareLaunchArgument(
            "rname",
            description="Robot name; this workspace supports go2",
            default_value=TextSubstitution(text=""),
        ),
        # DeclareLaunchArgument(
        #     "enable_foot_contact_bridge",
        #     description="Start the Gazebo contact-force to /rl_sar/foot_contacts bridge for FTNet policies.",
        #     default_value=TextSubstitution(text="false"),
        # ),
        # DeclareLaunchArgument(
        #     "foot_contact_threshold",
        #     description="Contact force threshold in Newtons for the FTNet foot contact bridge.",
        #     default_value=TextSubstitution(text="1.0"),
        # ),
        # DeclareLaunchArgument(
        #     "foot_contact_debug",
        #     description="Print FTNet foot contact bridge force/contact values once per second.",
        #     default_value=TextSubstitution(text="false"),
        # ),
        robot_state_publisher_node,
        gazebo,
        spawn_entity,
        joint_state_broadcaster_node,
        # robot_joint_controller_node,  # Spawn in rl_sim.cpp
        joy_node,
        param_node,
        # foot_contact_bridge_node,
    ])
