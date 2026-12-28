from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare('p03_robot_model'), '/launch/sim.launch.py']),
        launch_arguments={'world': 'house.world'}.items())
    return LaunchDescription([
        sim,
        Node(package='p06_ekf_localisation', executable='ekf_node', output='screen',
             parameters=[{'use_sim_time': True}]),
        Node(package='rviz2', executable='rviz2', parameters=[{'use_sim_time': True}],
             arguments=['-d', [FindPackageShare('p06_ekf_localisation'), '/rviz/demo.rviz']]),
    ])
