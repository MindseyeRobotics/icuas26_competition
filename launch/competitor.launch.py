from launch import LaunchDescription, LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch.conditions import IfCondition
import os

def generate_launch_description():
    launch_description = []
    # Declare the launch arguments
    role_name = LaunchConfiguration("role_name")
    launch_description.append(
        DeclareLaunchArgument(
            "role_name",
            default_value="1",
            description="CrazyFly to fly",
            
            
        )
    )
    

    use_debug = LaunchConfiguration("use_debug")
    launch_description.append(
        DeclareLaunchArgument(
            "use_debug",
            default_value="False",
            description="Whether to activate the debug node",
        )
    )
    
    for i in range(1, int(os.environ.get('NUM_ROBOTS', '4')) + 1):
        launch_description.append(
            Node(
                package="icuas26_competition",
                executable="competitor.py",
                name="competitor_node",
                namespace="competitors",
                parameters=[
                    {
                        
                        "role_name": i,
                        
                    },
                ]
            )
        )

    return LaunchDescription(launch_description)
