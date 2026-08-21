import os
import launch 
import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource

import os
import launch 
import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    fishbot_description_path = os.path.join(get_package_share_directory("fishbot_description"),"launch","gazebo_sim.launch.py")
    fishbot_navigation2_path = os.path.join(get_package_share_directory("fishbot_navigation2"),"launch","navigation2.launch.py")
    commander_config = os.path.join(get_package_share_directory("fishbot_nav2_bringup"),"config","commander.yaml")
    

    launch_gazebo_sim = launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                fishbot_description_path
            ),
        )

    launch_nav2_bringup = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            fishbot_navigation2_path
        ),
    )

    launch_commander = launch_ros.actions.Node(
        package= "fishbot_commander",
        executable= "commander",
        output = "screen",
        parameters=[commander_config],
    )

    delayed_nav2 = launch.actions.TimerAction(
        period=5.0,
        actions=[
            launch_nav2_bringup,

        ]
    )

    delayed_com = launch.actions.TimerAction(
            period=3.0,
            actions=[
                launch_commander
            ]
        )



    return launch.LaunchDescription([
            launch_gazebo_sim,
            delayed_nav2,
            #delayed_com,
        ])
