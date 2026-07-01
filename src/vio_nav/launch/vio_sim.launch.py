from launch import LaunchDescription
from launch.actions import TimerAction, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node


def generate_launch_description():
    # This launch file intentionally does NOT start Gazebo or spawn the
    # vehicle -- `make px4_sitl gz_x500_flow` (run in its own terminal)
    # already does that via px4-rc.gzsim. Start PX4 SITL and MicroXRCEAgent
    # *before* running this launch file.
    use_rviz = LaunchConfiguration('use_rviz')

    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='false',
                               description='Launch a bare RViz2 instance'),

        # gps_kill_node connects to udp:127.0.0.1:14540 -- give PX4 SITL's
        # mavlink instance a moment to be listening (it starts a few
        # seconds after "Gazebo world is ready" during SITL boot).
        TimerAction(period=3.0, actions=[
            Node(package='vio_nav', executable='gps_kill_node',
                 output='screen'),
        ]),

        TimerAction(period=3.0, actions=[
            Node(package='rviz2', executable='rviz2', output='screen',
                 condition=IfCondition(use_rviz)),
        ]),
    ])
